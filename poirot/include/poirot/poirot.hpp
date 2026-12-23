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

#ifndef POIROT__POIROT_HPP_
#define POIROT__POIROT_HPP_

#include <sys/resource.h>
#include <sys/sysinfo.h>
#include <sys/utsname.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <shared_mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "poirot/utils/co2_manager.hpp"
#include "poirot/utils/gpu_monitor.hpp"
#include "poirot/utils/rapl_monitor.hpp"
#include "poirot/utils/string_utils.hpp"
#include "poirot/utils/sysfs_reader.hpp"
#include "poirot/utils/thread_metrics.hpp"

#include "poirot_msgs/msg/function_stats.hpp"
#include "poirot_msgs/msg/process_info.hpp"
#include "poirot_msgs/msg/profiling_data.hpp"
#include "poirot_msgs/msg/system_info.hpp"

namespace poirot {

// ============================================================================
// Thread-Local Profiling Context
// ============================================================================
/**
 * @brief Context structure to hold per-thread profiling data.
 * This structure maintains the starting metrics for a thread when
 * profiling begins, allowing accurate measurement of resource usage
 * during the profiling session.
 */
struct ThreadProfilingContext {
  std::string function_name;
  std::string file;
  int32_t line;
  std::chrono::steady_clock::time_point start_time;
  int64_t start_cpu_time_us = 0;
  int64_t start_process_cpu_time_us = 0;
  double start_gpu_utilization_us = 0.0;
  int64_t start_mem_kb = 0;
  int64_t start_gpu_mem_kb = 0;
  int64_t start_io_read_bytes = 0;
  int64_t start_io_write_bytes = 0;
  int64_t start_context_switches = 0;
  utils::EnergySnapshot start_cpu_snapshot;
  utils::CpuContext start_cpu_context;
  double start_gpu_energy_uj = 0.0;
  bool include_children = false;
  bool sample_slow_metrics = true;
  struct rusage start_children_usage {};
  double direct_child_cpu_energy_uj = 0.0;
  std::thread::id thread_id;
};

// ============================================================================
// Main Profiler Class
// ============================================================================
/**
 * @class Poirot
 * @brief Main class for the Poirot profiler.
 * This class provides methods to start and stop profiling, retrieve statistics,
 * and manage system and process information. It is designed to be thread-safe
 * and efficient for use in multi-threaded applications.
 */
class Poirot {
public:
  /**
   * @brief Constructor for the Poirot profiler.
   * Initializes system detection and ROS 2 publisher.
   */
  Poirot();

  /**
   * @brief Destructor for the Poirot profiler.
   */
  ~Poirot();

  /**
   * @brief Start profiling a function.
   * @param function_name Name of the function being profiled.
   * @param file Source file name.
   * @param line Line number in the source file.
   * @param include_children When true, the CPU time and attributed energy of
   * any child process reaped during the call are folded into the call's values
   * (see PROFILE_FUNCTION_WITH_CHILDREN). Uses getrusage(RUSAGE_CHILDREN),
   * which is process-wide: overlapping profiled windows may mis-attribute
   * child usage.
   */
  void start_profiling(const std::string &function_name,
                       const std::string &file, int line,
                       bool include_children = false);

  /**
   * @brief Stop profiling the current function.
   */
  void stop_profiling();

  /**
   * @brief Get the singleton instance of the Poirot profiler.
   * @return Reference to the singleton Poirot instance.
   */
  static Poirot &get_instance();

  /**
   * @brief Drop the singleton so the next get_instance() creates a fresh one.
   */
  static void reset_instance();

  /**
   * @brief Return the number of messages dropped by the async publisher.
   */
  uint64_t dropped_messages() const;

  /**
   * @brief Set verbosity level for logging.
   * @param verbose True to enable verbose logging, false to disable.
   */
  static void set_verbose(bool verbose);

  /**
   * @brief CPU delta (user + system) between two RUSAGE_CHILDREN snapshots.
   * @param before Snapshot taken at profiling start.
   * @param after Snapshot taken at profiling stop.
   * @return Delta in microseconds, clamped at zero.
   */
  static double rusage_cpu_delta_us(const struct rusage &before,
                                    const struct rusage &after);

  /**
   * @brief Reconcile a nested call's inclusive energy with its children.
   *
   * A container cannot consume less energy than the calls nested inside it.
   * When the fallback estimate for the container is below the sum of its
   * direct children, the container is raised to the child sum so the
   * exclusive energies remain additive.
   *
   * @param parent_energy_uj Inclusive energy attributed to the parent.
   * @param child_energy_uj Sum of the direct children's inclusive energy.
   * @return max(parent_energy_uj, child_energy_uj).
   */
  static double reconcile_nested_energy(double parent_energy_uj,
                                        double child_energy_uj);

  /**
   * @brief Print system information to the console.
   */
  static void print_system_info();

private:
  /**
   * @brief Auto-configure the profiler by detecting system info and loading CO2
   * factors.
   */
  void auto_configure();

  /**
   * @brief Detect system information such as CPU, RAM, and OS details.
   */
  void detect_system_info();

  /**
   * @brief Read process-level data such as memory and I/O.
   */
  void read_process_data();

  /**
   * @brief Publish one profiling record.
   * @param stats Statistics for the completed call.
   */
  void publish_stats(poirot_msgs::msg::FunctionStats stats);

  /**
   * @brief Return the latest GPU snapshot, sampling synchronously if needed.
   */
  struct GpuSample {
    utils::ProcessGpuMetrics metrics;
    double energy_uj = 0.0;
    double utilization_us = 0.0;
  };

  GpuSample get_gpu_sample();

  /**
   * @brief Background GPU sampling loop.
   */
  void gpu_sampler_loop();

  /// @brief System information
  poirot_msgs::msg::SystemInfo system_info_;
  /// @brief Process information
  poirot_msgs::msg::ProcessInfo process_info_;
  /// @brief Protects process_info_ while the thread count is refreshed.
  mutable std::mutex process_info_mutex_;

  /// @brief Verbosity flag
  std::atomic<bool> verbose_{false};

  /// @brief Per-function call counters.
  mutable std::mutex call_counts_mutex_;
  std::map<std::string, int32_t> call_counts_;

  /// @brief Thread-local contexts storage
  mutable std::mutex contexts_mutex_;
  /// @brief Threads with an open profiled window.
  std::set<std::thread::id> open_windows_;
  /// @brief Map of thread IDs to their profiling context stacks
  std::map<std::thread::id, std::vector<ThreadProfilingContext>>
      thread_contexts_;

  // ============================================================================
  // Utility Class Instances
  // ============================================================================
  /// @brief CO2 factor manager
  utils::Co2Manager co2_manager_;
  /// @brief Energy monitor for CPU energy via RAPL
  utils::RaplMonitor rapl_monitor_;
  /// @brief GPU monitor for GPU metrics and energy
  utils::GpuMonitor gpu_monitor_;
  /// @brief Thread metrics tracker
  utils::ThreadMetrics thread_metrics_;

  /// @brief Process-data refresh counter (thread count is not read per call)
  std::atomic<int> process_data_counter_{0};

  /// @brief Serializes the expensive GPU reads between the sampler and the
  /// fallback path; never held by the call-boundary cache lookup.
  mutable std::mutex gpu_read_mutex_;

  /// @brief Cached GPU snapshot and background sampler
  mutable std::mutex gpu_sample_mutex_;
  GpuSample gpu_sample_;
  bool gpu_sample_valid_ = false;
  std::thread gpu_sampler_thread_;
  std::atomic<bool> gpu_sampler_running_{false};
  bool async_publish_ = false;
  bool rt_safe_publish_ = false;
  size_t publish_queue_max_ = 1000;
  std::deque<poirot_msgs::msg::ProfilingData> publish_queue_;
  std::mutex publish_mutex_;
  std::condition_variable publish_cv_;
  std::thread publish_thread_;
  bool publish_running_ = false;
  std::atomic<uint64_t> dropped_messages_{0};

  void publish_loop();
  void stop_publish();
  int gpu_sampler_period_ms_ = 0;

  /// @brief Timing-only mode.
  bool timing_only_ = false;
  bool energy_disabled_ = false;

  // ============================================================================
  // ROS 2 Integration
  // ============================================================================
  /// @brief ROS 2 Node for publishing
  rclcpp::Node::SharedPtr poirot_node_;
  /// @brief ROS 2 Publisher for profiling data
  rclcpp::Publisher<poirot_msgs::msg::ProfilingData>::SharedPtr
      profiling_data_publisher_;
};

// ============================================================================
// RAII Wrapper and Macros
// ============================================================================
/**
 * @class ScopedPoirot
 * @brief RAII class to automatically profile a function's execution.
 * This class starts profiling upon construction and stops profiling
 * upon destruction, ensuring that profiling is correctly managed even
 * in the presence of exceptions or early returns.
 */
class ScopedPoirot {
public:
  /**
   * @brief Constructor that starts profiling.
   * @param profiler Reference to the Poirot profiler instance.
   * @param func Pretty function name.
   * @param file Source file name.
   * @param line Line number in the source file.
   * @param include_children When true, fold reaped child-process CPU time and
   * attributed energy into this call.
   */
  ScopedPoirot(Poirot &profiler, const char *func, const char *file, int line,
               bool include_children = false);

  /**
   * @brief Destructor that stops profiling.
   */
  ~ScopedPoirot();

  /**
   * @brief Deleted copy and move constructors and assignment operators.
   */
  ScopedPoirot(const ScopedPoirot &) = delete;

  /**
   * @brief Deleted copy and move constructors and assignment operators.
   */
  ScopedPoirot &operator=(const ScopedPoirot &) = delete;

  /**
   * @brief Deleted copy and move constructors and assignment operators.
   */
  ScopedPoirot(ScopedPoirot &&) = delete;

  /**
   * @brief Deleted copy and move constructors and assignment operators.
   */
  ScopedPoirot &operator=(ScopedPoirot &&) = delete;

private:
  /// @brief Reference to the Poirot profiler instance.
  Poirot &profiler_;
  /// @brief Extract function name from pretty function signature.
  static std::string extract_function_name(const char *pretty_function);
};

// Convenience macros
#define PROFILE_FUNCTION()                                                     \
  poirot::ScopedPoirot _profiler_guard_(                                       \
      poirot::Poirot::get_instance(), __PRETTY_FUNCTION__, __FILE__, __LINE__)

#define PROFILE_FUNCTION_WITH_CHILDREN()                                       \
  poirot::ScopedPoirot _profiler_guard_(poirot::Poirot::get_instance(),        \
                                        __PRETTY_FUNCTION__, __FILE__,         \
                                        __LINE__, true)

} // namespace poirot

#endif // POIROT__POIROT_HPP_
