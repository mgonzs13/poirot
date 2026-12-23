// Copyright 2026 Miguel Ángel González Santamarta
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <vector>

#if __has_include("rclcpp/version.h")
#include "rclcpp/version.h"
#if RCLCPP_VERSION_GTE(32, 0, 0)
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif

#include "poirot_msgs/msg/cpu_info.hpp"
#include "poirot_msgs/msg/function_call.hpp"
#include "poirot_msgs/msg/function_stats.hpp"
#include "poirot_msgs/msg/profiling_data.hpp"
#include "rclcpp/context.hpp"

#include "poirot/poirot.hpp"
#include "poirot/utils/system_info_reader.hpp"

using namespace poirot;

namespace {
std::mutex &registered_shutdown_context_mutex() {
  static std::mutex mutex;
  return mutex;
}

std::weak_ptr<rclcpp::Context> &registered_shutdown_context() {
  static std::weak_ptr<rclcpp::Context> context;
  return context;
}
} // namespace

Poirot::Poirot()
    : co2_manager_(
#if __has_include("rclcpp/version.h")
#if RCLCPP_VERSION_GTE(32, 0, 0)
          ament_index_cpp::get_package_share_path("poirot").string() +
          "/iso_country_codes.csv"
#else
          ament_index_cpp::get_package_share_directory("poirot") +
          "/iso_country_codes.csv"
#endif
#else
          ament_index_cpp::get_package_share_directory("poirot") +
          "/iso_country_codes.csv"
#endif
          ),
      rapl_monitor_(), gpu_monitor_(), thread_metrics_() {

  // Create node options
  rclcpp::NodeOptions node_options;
  node_options.use_global_arguments(false);

  // Create POIROT node with unique name
  this->poirot_node_ = rclcpp::Node::make_shared(
      "poirot_" + utils::StringUtils::generate_uuid() + "_node", node_options);

  // Destroy the singleton's node and publisher during ROS shutdown, before
  // the context is finalized. Leaking the singleton until process exit leaves
  // an entry in rclcpp's static node bookkeeping, whose teardown crashes after
  // the context is finalized (e.g. Iron's type description service cleanup).
  auto context = this->poirot_node_->get_node_base_interface()->get_context();
  auto &registered_context = registered_shutdown_context();
  {
    std::lock_guard<std::mutex> lock(registered_shutdown_context_mutex());
    auto previous_context = registered_context.lock();
    if (!previous_context || previous_context != context) {
      context->on_shutdown([]() { Poirot::reset_instance(); });
      registered_context = context;
    }
  }

  // Create profiling data publisher with optional QoS overrides.
  const char *qos_depth_env = std::getenv("POIROT_QOS_DEPTH");
  const char *qos_reliable_env = std::getenv("POIROT_QOS_RELIABLE");
  rclcpp::QoS qos(
      qos_depth_env != nullptr ? std::max(1, std::atoi(qos_depth_env)) : 100);
  const bool qos_reliable =
      qos_reliable_env == nullptr || std::string(qos_reliable_env) != "0";
  if (qos_reliable) {
    qos.reliable();
  } else {
    qos.best_effort();
  }
  this->profiling_data_publisher_ =
      this->poirot_node_->create_publisher<poirot_msgs::msg::ProfilingData>(
          "poirot/data", qos);
  const char *rt_safe = std::getenv("POIROT_RT_SAFE");
  this->rt_safe_publish_ = rt_safe != nullptr && std::atoi(rt_safe) != 0;
  const char *async_publish = std::getenv("POIROT_PUBLISH_ASYNC");
  if (async_publish != nullptr && std::atoi(async_publish) != 0) {
    this->async_publish_ = true;
    const char *queue_env = std::getenv("POIROT_PUBLISH_QUEUE");
    if (queue_env != nullptr && std::atoi(queue_env) > 0) {
      this->publish_queue_max_ = static_cast<size_t>(std::atoi(queue_env));
    }
    this->publish_running_ = true;
    this->publish_thread_ = std::thread(&Poirot::publish_loop, this);
  }
  this->auto_configure();
  this->read_process_data();

  // Optional background GPU sampler. The synchronous NVML path costs
  // milliseconds per call; sampling in the background moves that cost off the
  // call boundary. It is opt-in so that per-call GPU energy keeps its full
  // resolution by default.
  const char *gpu_sampler_hz = std::getenv("POIROT_GPU_SAMPLER_HZ");
  if (this->gpu_monitor_.is_available() && gpu_sampler_hz != nullptr) {
    const int hz = std::atoi(gpu_sampler_hz);
    if (hz > 0) {
      this->gpu_sampler_period_ms_ = std::max(10, 1000 / hz);
      this->gpu_sampler_running_.store(true);
      this->gpu_sampler_thread_ = std::thread(&Poirot::gpu_sampler_loop, this);
    }
  }

  // Timing-only mode keeps wall and CPU time but skips the resource and
  // energy reads. It is opt-in; the default keeps full per-call resolution.
  const char *timing_only = std::getenv("POIROT_TIMING_ONLY");
  if (timing_only != nullptr && std::atoi(timing_only) != 0) {
    this->timing_only_ = true;
    this->energy_disabled_ = true;
  }

  const char *disable_energy = std::getenv("POIROT_DISABLE_ENERGY");
  if (disable_energy != nullptr && std::atoi(disable_energy) != 0) {
    this->energy_disabled_ = true;
  }
}

Poirot::~Poirot() {
  this->stop_publish();
  this->gpu_sampler_running_.store(false);
  if (this->gpu_sampler_thread_.joinable()) {
    this->gpu_sampler_thread_.join();
  }
}

Poirot::GpuSample Poirot::get_gpu_sample() {
  // The cache is only used when the background sampler is active. Without
  // the sampler, each boundary must take a fresh synchronous snapshot.
  if (this->gpu_sampler_period_ms_ > 0) {
    std::lock_guard<std::mutex> lock(this->gpu_sample_mutex_);
    if (this->gpu_sample_valid_) {
      return this->gpu_sample_;
    }
  }

  GpuSample sample;
  {
    std::lock_guard<std::mutex> read_lock(this->gpu_read_mutex_);
    sample.metrics = this->gpu_monitor_.read_process_metrics();
    sample.energy_uj = this->gpu_monitor_.read_process_energy_uj();
    sample.utilization_us = this->gpu_monitor_.read_process_utilization_us();
  }
  {
    std::lock_guard<std::mutex> lock(this->gpu_sample_mutex_);
    this->gpu_sample_ = sample;
    this->gpu_sample_valid_ = true;
  }
  return sample;
}

void Poirot::gpu_sampler_loop() {
  while (this->gpu_sampler_running_.load()) {
    GpuSample sample;
    {
      std::lock_guard<std::mutex> read_lock(this->gpu_read_mutex_);
      sample.metrics = this->gpu_monitor_.read_process_metrics();
      sample.energy_uj = this->gpu_monitor_.read_process_energy_uj();
      sample.utilization_us = this->gpu_monitor_.read_process_utilization_us();
    }
    {
      std::lock_guard<std::mutex> lock(this->gpu_sample_mutex_);
      this->gpu_sample_ = sample;
      this->gpu_sample_valid_ = true;
    }
    std::this_thread::sleep_for(
        std::chrono::milliseconds(this->gpu_sampler_period_ms_));
  }
}

void Poirot::auto_configure() {
  // Detect system information
  this->detect_system_info();
}

void Poirot::detect_system_info() {
  // Use SystemInfoReader to read system information
  utils::SystemInfoReader system_reader;

  // CPU info
  auto cpu_info = system_reader.read_cpu_info();
  this->system_info_.cpu_info.model = cpu_info.model;
  this->system_info_.cpu_info.cores = cpu_info.cores;

  // Memory info
  auto mem_info = system_reader.read_memory_info();
  this->system_info_.cpu_info.mem_total_kb = mem_info.total_kb;

  // OS info
  auto os_info = system_reader.read_os_info();
  this->system_info_.os_name = os_info.name;
  this->system_info_.os_version = os_info.version;
  this->system_info_.hostname = os_info.hostname;

  // GPU detection and configuration
  if (this->gpu_monitor_.is_available()) {
    const auto &gpu_info = this->gpu_monitor_.get_gpu_info();
    this->system_info_.gpu_info.model = gpu_info.model;
    this->system_info_.gpu_info.vendor = gpu_info.vendor;
    this->system_info_.gpu_info.index = gpu_info.index;
    this->system_info_.gpu_info.mem_total_kb = gpu_info.mem_total_kb;
    this->system_info_.gpu_info.tdp_watts = gpu_info.tdp_watts;

    if (gpu_info.tdp_type == utils::GpuTdpType::NVIDIA_TDP_TYPE) {
      this->system_info_.gpu_info.tdp_watts_type =
          poirot_msgs::msg::GpuInfo::NVIDIA_TDP_TYPE;
    } else if (gpu_info.tdp_type == utils::GpuTdpType::AMD_TDP_TYPE) {
      this->system_info_.gpu_info.tdp_watts_type =
          poirot_msgs::msg::GpuInfo::AMD_TDP_TYPE;
    } else {
      this->system_info_.gpu_info.tdp_watts_type =
          poirot_msgs::msg::GpuInfo::NO_TDP_TYPE;
    }

    this->system_info_.gpu_info.available = true;
    this->system_info_.gpu_info.power_monitoring = gpu_info.power_monitoring;
  } else {
    this->system_info_.gpu_info.available = false;
    this->system_info_.gpu_info.power_monitoring = false;
  }

  // CO2 factor from timezone
  auto co2_info = this->co2_manager_.get_co2_info();
  this->system_info_.co2_info.country_code = co2_info.country_code;
  this->system_info_.co2_info.date = co2_info.date;
  this->system_info_.co2_info.co2_factor_loaded = co2_info.co2_factor_loaded;
  this->system_info_.co2_info.co2_factor_kg_per_kwh =
      co2_info.co2_factor_kg_per_kwh;
}

void Poirot::read_process_data() {
  const int pid = this->thread_metrics_.get_pid();
  const int threads = this->thread_metrics_.read_num_threads();
  std::lock_guard<std::mutex> lock(this->process_info_mutex_);
  this->process_info_.pid = pid;
  this->process_info_.threads = static_cast<uint16_t>(threads);
}

void Poirot::start_profiling(const std::string &function_name,
                             const std::string &file, int line,
                             bool include_children) {
  // The thread count changes rarely; refresh it every 100 calls instead of
  // opening /proc/self/status twice per call.
  if (this->process_data_counter_.fetch_add(1, std::memory_order_relaxed) %
          100 ==
      0) {
    this->read_process_data();
  }

  // Build context. The expensive start-side snapshots are taken before the
  // measured window opens, so the profiler's own start-up cost is not charged
  // to the profiled call. The window starts after all of them, immediately
  // before the call body can run.
  ThreadProfilingContext ctx;
  ctx.function_name = function_name;
  ctx.file = file;
  ctx.line = line;
  ctx.include_children = include_children;
  if (include_children &&
      getrusage(RUSAGE_CHILDREN, &ctx.start_children_usage) != 0) {
    // On failure, disable child accounting instead of mis-attributing.
    ctx.include_children = false;
  }

  ctx.sample_slow_metrics = !this->timing_only_;

  // Capture GPU energy start if GPU is available. This is the most expensive
  // part of the start-side work and must stay outside the measured window.
  if (!this->timing_only_ && this->gpu_monitor_.is_available()) {
    auto gpu = this->get_gpu_sample();
    ctx.start_gpu_energy_uj = gpu.energy_uj;
    ctx.start_gpu_utilization_us = gpu.utilization_us;
    ctx.start_gpu_mem_kb = gpu.metrics.mem_used_kb;

  } else {
    ctx.start_gpu_utilization_us = 0.0;
    ctx.start_gpu_mem_kb = 0;
    ctx.start_gpu_energy_uj = 0.0;
  }

  if (ctx.sample_slow_metrics) {
    auto status = this->thread_metrics_.read_thread_status();
    ctx.start_mem_kb = status.mem_kb;
    ctx.start_context_switches = status.ctx_switches;
    ctx.start_cpu_time_us = status.cpu_time_us;
    ctx.start_cpu_context = this->thread_metrics_.read_cpu_context();

    auto io_bytes = this->thread_metrics_.read_io_bytes();
    ctx.start_io_read_bytes = io_bytes.read_bytes;
    ctx.start_io_write_bytes = io_bytes.write_bytes;
  } else {
    ctx.start_mem_kb = 0;
    ctx.start_context_switches = 0;
    ctx.start_io_read_bytes = 0;
    ctx.start_io_write_bytes = 0;
    ctx.start_cpu_time_us = this->thread_metrics_.read_cpu_time_us();
  }

  ctx.start_cpu_snapshot = this->energy_disabled_
                               ? utils::EnergySnapshot()
                               : this->rapl_monitor_.read_snapshot();
  ctx.start_process_cpu_time_us =
      this->thread_metrics_.read_process_cpu_time_us();
  ctx.start_time = std::chrono::steady_clock::now();

  {
    std::lock_guard<std::mutex> lock(this->contexts_mutex_);
    auto thread_id = std::this_thread::get_id();
    ctx.thread_id = thread_id;
    this->thread_contexts_[thread_id].push_back(std::move(ctx));
    this->open_windows_.insert(thread_id);
  }
}

void Poirot::stop_profiling() {
  // Capture all end-of-function metrics first, before any admin overhead.
  auto end_time = std::chrono::steady_clock::now();
  int64_t end_process_cpu_time_us =
      this->thread_metrics_.read_process_cpu_time_us();
  // Child usage and slow-metric sampling are read from the top context.
  bool include_children = false;
  bool sample_slow_metrics = true;
  {
    std::lock_guard<std::mutex> lock(this->contexts_mutex_);
    auto it = this->thread_contexts_.find(std::this_thread::get_id());
    if (it != this->thread_contexts_.end() && !it->second.empty()) {
      include_children = it->second.back().include_children;
      sample_slow_metrics = it->second.back().sample_slow_metrics;
    }
  }

  int64_t end_mem_kb = 0;
  int64_t end_context_switches = 0;
  int64_t end_io_read_bytes = 0;
  int64_t end_io_write_bytes = 0;
  int64_t end_cpu_time_us = 0;
  utils::CpuContext end_cpu_context;
  if (sample_slow_metrics) {
    auto end_status = this->thread_metrics_.read_thread_status();
    end_mem_kb = end_status.mem_kb;
    end_context_switches = end_status.ctx_switches;
    end_cpu_time_us = end_status.cpu_time_us;
    end_cpu_context = this->thread_metrics_.read_cpu_context();

    auto end_io_bytes = this->thread_metrics_.read_io_bytes();
    end_io_read_bytes = end_io_bytes.read_bytes;
    end_io_write_bytes = end_io_bytes.write_bytes;
  } else {
    // Timing-only calls still need the CPU clock, but not the resource reads.
    end_cpu_time_us = this->thread_metrics_.read_cpu_time_us();
  }

  utils::EnergySnapshot end_cpu_snapshot =
      this->energy_disabled_ ? utils::EnergySnapshot()
                             : this->rapl_monitor_.read_snapshot();

  struct rusage end_children_usage {};
  if (include_children) {
    getrusage(RUSAGE_CHILDREN, &end_children_usage);
  }

  // Read GPU metrics if available
  double end_gpu_utilization_us = 0.0;
  int64_t end_gpu_mem_kb = 0;
  double end_gpu_energy_uj = 0.0;
  if (!this->timing_only_ && this->gpu_monitor_.is_available()) {
    auto gpu = this->get_gpu_sample();
    end_gpu_energy_uj = gpu.energy_uj;
    end_gpu_utilization_us = gpu.utilization_us;
    end_gpu_mem_kb = gpu.metrics.mem_used_kb;
  }

  // Pop context from this thread's stack and compute its attributed CPU
  // energy. Attribution happens outside the context lock:
  // calculate_call_energy_uj briefly takes the RAPL mutex, which other
  // threads can hold while doing snapshot I/O.
  ThreadProfilingContext ctx;
  double thread_cpu_delta_us = 0.0;
  bool has_parent = false;
  bool has_overlap = false;
  {
    std::lock_guard<std::mutex> lock(this->contexts_mutex_);
    auto thread_id = std::this_thread::get_id();
    auto &stack = this->thread_contexts_[thread_id];
    if (stack.empty()) {
      return;
    }
    has_parent = stack.size() > 1;
    has_overlap = false;
    for (const auto &other : this->open_windows_) {
      if (other != thread_id) {
        has_overlap = true;
        break;
      }
    }
    ctx = std::move(stack.back());
    stack.pop_back();
    if (stack.empty()) {
      this->thread_contexts_.erase(thread_id);
      this->open_windows_.erase(thread_id);
    }
    thread_cpu_delta_us =
        static_cast<double>(end_cpu_time_us - ctx.start_cpu_time_us);
  }

  double child_cpu_delta_us = 0.0;
  if (ctx.include_children) {
    child_cpu_delta_us =
        this->rusage_cpu_delta_us(ctx.start_children_usage, end_children_usage);
  }
  double combined_cpu_delta_us = thread_cpu_delta_us + child_cpu_delta_us;

  double cpu_energy_uj = this->rapl_monitor_.calculate_call_energy_uj(
      ctx.start_cpu_snapshot, end_cpu_snapshot, combined_cpu_delta_us);
  const double combined_dynamic_energy_uj =
      this->rapl_monitor_.last_dynamic_energy_uj();

  double child_energy_uj = 0.0;
  if (ctx.include_children) {
    child_energy_uj = this->rapl_monitor_.calculate_call_energy_uj(
        ctx.start_cpu_snapshot, end_cpu_snapshot, child_cpu_delta_us);
  }

  // Calculate deltas
  double wall_time_delta_us =
      static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(
                              end_time - ctx.start_time)
                              .count());
  double process_cpu_delta_us = static_cast<double>(
      end_process_cpu_time_us - ctx.start_process_cpu_time_us);
  double system_cpu_delta_us =
      wall_time_delta_us *
      static_cast<double>(this->system_info_.cpu_info.cores);

  double cpu_total_energy_delta_uj =
      utils::RaplMonitor::package_energy_delta_uj(ctx.start_cpu_snapshot,
                                                  end_cpu_snapshot);
  const double cpu_selected_energy_delta_uj =
      (ctx.start_cpu_snapshot.valid && end_cpu_snapshot.valid)
          ? end_cpu_snapshot.energy_uj - ctx.start_cpu_snapshot.energy_uj
          : 0.0;
  double gpu_energy_delta_uj = end_gpu_energy_uj - ctx.start_gpu_energy_uj;
  const int64_t gpu_window_us =
      this->gpu_monitor_.is_available()
          ? static_cast<int64_t>(this->gpu_monitor_.last_interval_us())
          : 0;

  // CPU energy was attributed after the context pop, using the combined
  // thread + child CPU basis when include_children is enabled.
  const double child_cpu_energy_uj = ctx.direct_child_cpu_energy_uj;
  double thread_cpu_energy_uj =
      Poirot::reconcile_nested_energy(cpu_energy_uj, child_cpu_energy_uj);
  double cpu_energy_exclusive_uj = thread_cpu_energy_uj - child_cpu_energy_uj;

  if (has_parent) {
    std::lock_guard<std::mutex> lock(this->contexts_mutex_);
    auto it = this->thread_contexts_.find(std::this_thread::get_id());
    if (it != this->thread_contexts_.end() && !it->second.empty()) {
      it->second.back().direct_child_cpu_energy_uj += thread_cpu_energy_uj;
    }
  }

  // Calculate total energy (CPU + GPU)
  double total_energy_uj = thread_cpu_energy_uj + gpu_energy_delta_uj;

  // Prepare FunctionCall message
  poirot_msgs::msg::FunctionCall call;
  call.timestamp = this->poirot_node_->now();
  call.data.wall_time_us = static_cast<int64_t>(wall_time_delta_us);
  call.data.cpu_time_us = static_cast<int64_t>(combined_cpu_delta_us);
  call.data.process_cpu_time_us = static_cast<int64_t>(process_cpu_delta_us);
  call.data.system_cpu_time_us = static_cast<int64_t>(system_cpu_delta_us);
  call.data.mem_kb =
      ctx.sample_slow_metrics ? end_mem_kb - ctx.start_mem_kb : 0;
  call.data.io_read_bytes =
      ctx.sample_slow_metrics ? end_io_read_bytes - ctx.start_io_read_bytes : 0;
  call.data.io_write_bytes = ctx.sample_slow_metrics
                                 ? end_io_write_bytes - ctx.start_io_write_bytes
                                 : 0;
  call.data.ctx_switches =
      ctx.sample_slow_metrics
          ? end_context_switches - ctx.start_context_switches
          : 0;
  call.data.cpu_energy_uj = thread_cpu_energy_uj;
  call.data.child_cpu_time_us = static_cast<int64_t>(child_cpu_delta_us);
  call.data.child_energy_uj = child_energy_uj;
  call.data.cpu_total_energy_uj = cpu_total_energy_delta_uj;
  call.data.cpu_selected_energy_uj = cpu_selected_energy_delta_uj;

  const double cpu_freq_mhz = utils::RaplMonitor::mean_freq_mhz(
      ctx.start_cpu_context.freq_mhz, end_cpu_context.freq_mhz);
  const int cpu_id = end_cpu_context.cpu_id >= 0 ? end_cpu_context.cpu_id
                                                 : ctx.start_cpu_context.cpu_id;
  const double delta_busy_us =
      (ctx.start_cpu_snapshot.valid && end_cpu_snapshot.valid)
          ? end_cpu_snapshot.busy_us - ctx.start_cpu_snapshot.busy_us
          : 0.0;
  const std::string cpu_energy_domain = utils::RaplMonitor::snapshot_domain(
      ctx.start_cpu_snapshot, end_cpu_snapshot);
  call.data.cpu_id = cpu_id;
  call.data.cpu_freq_mhz = cpu_freq_mhz;
  call.data.cpu_cycles =
      utils::RaplMonitor::cpu_cycles(combined_cpu_delta_us, cpu_freq_mhz);
  call.data.cpu_energy_exclusive_uj = cpu_energy_exclusive_uj;
  call.data.energy_quality_flags = utils::RaplMonitor::quality_flags(
      combined_cpu_delta_us, delta_busy_us, has_parent,
      ctx.start_cpu_context.cpu_id, end_cpu_context.cpu_id, cpu_energy_domain,
      end_cpu_snapshot.package_count,
      this->rapl_monitor_.idle_rate_uj_per_us() > 0.0, has_overlap,
      process_cpu_delta_us);
  call.data.cpu_energy_domain = cpu_energy_domain;

  // GPU data: utilization is the time-averaged attributed share over the
  // call, clamped to a percentage ([0, 100]).
  call.data.gpu_utilization_percent =
      wall_time_delta_us > 0.0
          ? std::clamp((end_gpu_utilization_us - ctx.start_gpu_utilization_us) /
                           wall_time_delta_us * 100.0,
                       0.0, 100.0)
          : 0.0;
  call.data.gpu_mem_kb = end_gpu_mem_kb - ctx.start_gpu_mem_kb;
  call.data.gpu_energy_uj = gpu_energy_delta_uj;
  call.data.gpu_window_us = gpu_window_us;
  uint8_t high_flags = utils::RaplMonitor::gpu_window_flags(
      wall_time_delta_us, static_cast<double>(gpu_window_us));
  if (!end_cpu_snapshot.package_valid) {
    high_flags |= 2;
  }
  if (end_cpu_snapshot.core_type == 1) {
    high_flags |= 8;
  }
  if (end_cpu_snapshot.smt_enabled) {
    high_flags |= 16;
  }
  if (!utils::RaplMonitor::energy_resolution_ok(combined_dynamic_energy_uj)) {
    high_flags |= 32;
  }
  if (this->rapl_monitor_.energy_scope() == "package") {
    high_flags |= 64;
  }
  call.data.energy_quality_flags_high = high_flags;

  call.data.total_energy_uj = total_energy_uj;

  // Calculate CO2 in micrograms based on total energy
  constexpr double UJ_TO_KWH = 1.0 / 1e6 / 3600.0 / 1000.0;
  constexpr double KG_TO_UG = 1e9;
  double energy_kwh = call.data.total_energy_uj * UJ_TO_KWH;
  call.data.co2_ug =
      energy_kwh * this->system_info_.co2_info.co2_factor_kg_per_kwh * KG_TO_UG;

  int32_t call_count = 0;
  {
    std::lock_guard<std::mutex> lock(this->call_counts_mutex_);
    call_count = ++this->call_counts_[ctx.function_name];
  }

  poirot_msgs::msg::FunctionStats stats;
  stats.name = ctx.function_name;
  stats.file = ctx.file;
  stats.line = ctx.line;
  stats.call_count = call_count;
  stats.call = std::move(call);

  if (this->verbose_.load()) {
    fprintf(
        stderr,
        "[PROFILE] %s | Wall: %ldus | CPU: %ldus | Child CPU: %ldus | "
        "Mem: %ldKB | IO R/W: %ld/%ldB | CtxSw: %ld | CPU Energy: %.4fuJ | "
        "Child Energy: %.4fuJ | GPU Energy: %.4fuJ | Total Energy: %.4fuJ | "
        "CO2: %.4fug\n",
        ctx.function_name.c_str(),
        static_cast<long>(stats.call.data.wall_time_us),
        static_cast<long>(stats.call.data.cpu_time_us),
        static_cast<long>(stats.call.data.child_cpu_time_us),
        static_cast<long>(stats.call.data.mem_kb),
        static_cast<long>(stats.call.data.io_read_bytes),
        static_cast<long>(stats.call.data.io_write_bytes),
        static_cast<long>(stats.call.data.ctx_switches),
        stats.call.data.cpu_energy_uj, stats.call.data.child_energy_uj,
        stats.call.data.gpu_energy_uj, stats.call.data.total_energy_uj,
        stats.call.data.co2_ug);
  }

  this->publish_stats(std::move(stats));
}

double Poirot::rusage_cpu_delta_us(const struct rusage &before,
                                   const struct rusage &after) {
  auto to_us = [](const struct timeval &tv) {
    return static_cast<double>(tv.tv_sec) * 1e6 +
           static_cast<double>(tv.tv_usec);
  };

  double delta = (to_us(after.ru_utime) - to_us(before.ru_utime)) +
                 (to_us(after.ru_stime) - to_us(before.ru_stime));
  return std::max(0.0, delta);
}

double Poirot::reconcile_nested_energy(double parent_energy_uj,
                                       double child_energy_uj) {
  return std::max(parent_energy_uj, child_energy_uj);
}

void Poirot::set_verbose(bool verbose) {
  get_instance().verbose_.store(verbose);
}

void Poirot::print_system_info() {
  const Poirot &instance = get_instance();
  fprintf(
      stderr,
      "\n================================================================\n");
  fprintf(stderr, "              SYSTEM INFORMATION\n");
  fprintf(stderr,
          "================================================================\n");
  fprintf(stderr, "OS:       %s\n", instance.system_info_.os_name.c_str());
  fprintf(stderr, "OS Version: %s\n", instance.system_info_.os_version.c_str());
  fprintf(stderr, "Hostname: %s\n", instance.system_info_.hostname.c_str());
  fprintf(stderr, "CPU:      %s\n",
          instance.system_info_.cpu_info.model.c_str());
  fprintf(stderr, "Cores:    %d\n", instance.system_info_.cpu_info.cores);
  fprintf(stderr, "Memory:   %ld MB\n",
          instance.system_info_.cpu_info.mem_total_kb / 1024);
  fprintf(stderr,
          "----------------------------------------------------------------\n");
  fprintf(stderr, "GPU:      %s\n",
          instance.system_info_.gpu_info.available
              ? instance.system_info_.gpu_info.model.c_str()
              : "Not available");

  if (instance.system_info_.gpu_info.available) {
    fprintf(stderr, "GPU Vendor: %s\n",
            instance.system_info_.gpu_info.vendor.c_str());
    fprintf(stderr, "GPU Memory: %ld MB\n",
            instance.system_info_.gpu_info.mem_total_kb / 1024);
    fprintf(stderr, "GPU TDP:  %.4f W\n",
            instance.system_info_.gpu_info.tdp_watts);
    fprintf(stderr, "GPU Power Mon: %s\n",
            instance.system_info_.gpu_info.power_monitoring ? "Yes" : "No");
  }

  fprintf(stderr,
          "----------------------------------------------------------------\n");
  fprintf(stderr, "Country:  %s\n",
          instance.system_info_.co2_info.country_code.c_str());
  fprintf(stderr, "CO2 Factor Loaded: %s\n",
          instance.system_info_.co2_info.co2_factor_loaded ? "Yes" : "No");
  fprintf(stderr, "CO2: %.4f kg/kWh\n",
          instance.system_info_.co2_info.co2_factor_kg_per_kwh);
  fprintf(stderr,
          "================================================================\n");
}

void Poirot::publish_loop() {
  while (true) {
    poirot_msgs::msg::ProfilingData msg;
    {
      std::unique_lock<std::mutex> lock(this->publish_mutex_);
      this->publish_cv_.wait(lock, [this]() {
        return !this->publish_running_ || !this->publish_queue_.empty();
      });
      if (!this->publish_running_ && this->publish_queue_.empty()) {
        return;
      }
      msg = std::move(this->publish_queue_.front());
      this->publish_queue_.pop_front();
    }
    if (this->profiling_data_publisher_) {
      this->profiling_data_publisher_->publish(msg);
    }
  }
}

void Poirot::stop_publish() {
  {
    std::lock_guard<std::mutex> lock(this->publish_mutex_);
    this->publish_running_ = false;
  }
  this->publish_cv_.notify_all();
  if (this->publish_thread_.joinable()) {
    this->publish_thread_.join();
  }
}

void Poirot::publish_stats(poirot_msgs::msg::FunctionStats stats) {
  poirot_msgs::msg::ProfilingData msg;
  msg.schema_version = poirot_msgs::msg::ProfilingData::SCHEMA_VERSION;
  msg.system_info = this->system_info_;
  {
    std::lock_guard<std::mutex> lock(this->process_info_mutex_);
    msg.process_info = this->process_info_;
  }
  msg.function = std::move(stats);
  msg.timestamp = msg.function.call.timestamp;
  msg.dropped_messages = this->dropped_messages_.load();

  if (this->async_publish_) {
    if (this->rt_safe_publish_) {
      std::unique_lock<std::mutex> lock(this->publish_mutex_, std::try_to_lock);
      if (!lock.owns_lock() ||
          this->publish_queue_.size() >= this->publish_queue_max_) {
        this->dropped_messages_.fetch_add(1);
        return;
      }
      this->publish_queue_.push_back(std::move(msg));
      lock.unlock();
    } else {
      std::lock_guard<std::mutex> lock(this->publish_mutex_);
      if (this->publish_queue_.size() >= this->publish_queue_max_) {
        this->dropped_messages_.fetch_add(1);
        return;
      }
      this->publish_queue_.push_back(std::move(msg));
    }
    this->publish_cv_.notify_one();
    return;
  }
  this->profiling_data_publisher_->publish(msg);
}

std::string ScopedPoirot::extract_function_name(const char *pretty_function) {
  std::string func(pretty_function);
  size_t paren_pos = func.find('(');
  if (paren_pos != std::string::npos) {
    func = func.substr(0, paren_pos);
  }

  size_t space_pos = func.rfind(' ');
  if (space_pos != std::string::npos) {
    func = func.substr(space_pos + 1);
  }

  size_t lambda_pos = func.find("<lambda");
  if (lambda_pos != std::string::npos) {
    std::string scope = func.substr(0, lambda_pos);
    while (!scope.empty() && (scope.back() == ':' || scope.back() == ' ')) {
      scope.pop_back();
    }
    func = scope.empty() ? "lambda" : scope + "::lambda";
  }

  return func.empty() ? "unknown" : func;
}

ScopedPoirot::ScopedPoirot(Poirot &profiler, const char *func, const char *file,
                           int line, bool include_children)
    : profiler_(profiler) {
  profiler_.start_profiling(extract_function_name(func), file, line,
                            include_children);
}

ScopedPoirot::~ScopedPoirot() { profiler_.stop_profiling(); }

namespace {
std::mutex &instance_mutex() {
  static std::mutex mutex;
  return mutex;
}

Poirot *&instance_storage() {
  static Poirot *profiler = nullptr;
  return profiler;
}

pid_t &instance_pid() {
  static pid_t pid = 0;
  return pid;
}
} // namespace

Poirot &Poirot::get_instance() {
  std::lock_guard<std::mutex> lock(instance_mutex());
  auto &profiler = instance_storage();
  const pid_t pid = getpid();
  if (profiler == nullptr || instance_pid() != pid) {
    delete profiler;
    profiler = new Poirot();
    instance_pid() = pid;
  }
  return *profiler;
}

uint64_t Poirot::dropped_messages() const {
  return this->dropped_messages_.load();
}

void Poirot::reset_instance() {
  std::lock_guard<std::mutex> lock(instance_mutex());
  delete instance_storage();
  instance_storage() = nullptr;
  instance_pid() = 0;
}
