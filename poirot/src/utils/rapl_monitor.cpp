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

#include <fcntl.h>
#include <sched.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <utility>
#include <vector>

#include "poirot/utils/rapl_monitor.hpp"
#include "poirot/utils/sysfs_reader.hpp"

namespace poirot {
namespace utils {

namespace fs = std::filesystem;

RaplMonitor::RaplMonitor(std::string rapl_root, std::string cpu_root,
                         std::string energy_scope)
    : rapl_root_(std::move(rapl_root)), cpu_root_(std::move(cpu_root)) {
  const char *scope_env = std::getenv("POIROT_ENERGY_SCOPE");
  const std::string scope =
      !energy_scope.empty() ? energy_scope
                            : (scope_env != nullptr ? scope_env : "package");
  this->energy_scope_ = scope == "thread" ? "thread" : "package";
  const char *idle_env = std::getenv("POIROT_IDLE_MIN_FRACTION");
  if (idle_env != nullptr && idle_env[0] != '\0') {
    char *end = nullptr;
    const double value = std::strtod(idle_env, &end);
    if (end != idle_env && value >= 0.0 && value <= 1.0) {
      this->idle_window_.min_idle_fraction = value;
    }
  }
  this->cpu_count_ = static_cast<int>(sysconf(_SC_NPROCESSORS_ONLN));
  if (this->cpu_count_ < 1) {
    this->cpu_count_ = 1;
  }
  for (int cpu = 0; cpu < this->cpu_count_; ++cpu) {
    std::ifstream freq_file(this->cpu_root_ + "/cpu" + std::to_string(cpu) +
                            "/cpufreq/cpuinfo_max_freq");
    long freq = 0;
    if (freq_file.is_open() && (freq_file >> freq) && freq > 0) {
      this->host_max_freq_khz_ = std::max(this->host_max_freq_khz_, freq);
    }
  }
  this->domain_paths_ = this->discover_domains();
  this->selected_domain_ = this->select_domain(this->domain_paths_);
  this->stat_fd_ = this->open_stat_file();
}

RaplMonitor::~RaplMonitor() {
  if (this->stat_fd_ >= 0) {
    close(this->stat_fd_);
  }
}

std::string RaplMonitor::select_domain(
    const std::map<std::string, std::vector<std::string>> &domains) {
  for (const char *name : {"core", "package"}) {
    auto it = domains.find(name);
    if (it != domains.end() && !it->second.empty()) {
      return name;
    }
  }
  return "";
}

double RaplMonitor::dynamic_energy_uj(double delta_energy_uj,
                                      double delta_wall_us,
                                      double idle_rate_uj_per_us) {
  const double idle_energy_uj =
      idle_rate_uj_per_us * std::max(0.0, delta_wall_us);
  return std::max(0.0, delta_energy_uj - idle_energy_uj);
}

double RaplMonitor::package_energy_delta_uj(const EnergySnapshot &start,
                                            const EnergySnapshot &end) {
  if (!start.valid || !end.valid) {
    return 0.0;
  }
  return end.package_energy_uj - start.package_energy_uj;
}

double RaplMonitor::mean_freq_mhz(double start_freq_mhz,
                                  double end_freq_mhz) {
  double total = 0.0;
  int count = 0;
  if (start_freq_mhz > 0.0) {
    total += start_freq_mhz;
    ++count;
  }
  if (end_freq_mhz > 0.0) {
    total += end_freq_mhz;
    ++count;
  }
  return count > 0 ? total / count : 0.0;
}

std::string RaplMonitor::snapshot_domain(const EnergySnapshot &start,
                                         const EnergySnapshot &end) {
  if (end.valid && !end.domain.empty()) {
    return end.domain;
  }
  if (start.valid && !start.domain.empty()) {
    return start.domain;
  }
  return "";
}

uint8_t RaplMonitor::quality_flags(double thread_cpu_delta_us,
                                   double delta_busy_us, bool has_parent,
                                   int start_cpu_id, int end_cpu_id,
                                   const std::string &domain,
                                   int package_count, bool idle_calibrated,
                                   bool overlap,
                                   double process_cpu_delta_us) {
  uint8_t flags = QUALITY_OK;
  if (thread_cpu_delta_us < MIN_INTERVAL_US ||
      delta_busy_us < MIN_INTERVAL_US) {
    flags |= QUALITY_SHORT_INTERVAL;
  }
  if (has_parent) {
    flags |= QUALITY_NESTED;
  }
  if (start_cpu_id < 0 || end_cpu_id < 0 || start_cpu_id != end_cpu_id) {
    flags |= QUALITY_FREQ_CHANGED;
  }
  if (domain != "core") {
    flags |= QUALITY_DOMAIN_FALLBACK;
  }
  if (package_count > 1) {
    flags |= QUALITY_MULTI_SOCKET;
  }
  if (!idle_calibrated) {
    flags |= QUALITY_IDLE_NOT_CALIBRATED;
  }
  if (overlap) {
    flags |= QUALITY_OVERLAP;
  }
  if (thread_cpu_delta_us > 0.0 &&
      process_cpu_delta_us > 1.5 * thread_cpu_delta_us) {
    flags |= QUALITY_MULTI_PROCESS;
  }
  return flags;
}

uint8_t RaplMonitor::gpu_window_flags(double wall_time_us,
                                     double gpu_window_us) {
  return gpu_window_us > wall_time_us && wall_time_us > 0.0 ? 1 : 0;
}

bool RaplMonitor::energy_resolution_ok(double dynamic_energy_uj) {
  return dynamic_energy_uj >= MIN_ENERGY_DELTA_UJ;
}

double RaplMonitor::last_dynamic_energy_uj() const {
  std::lock_guard<std::mutex> lock(this->rapl_mutex_);
  return this->last_dynamic_energy_uj_;
}

double RaplMonitor::cpu_cycles(double cpu_time_us, double freq_mhz) {
  if (cpu_time_us <= 0.0 || freq_mhz <= 0.0) {
    return 0.0;
  }
  return cpu_time_us * freq_mhz;
}

void IdleWindow::update(int64_t now_us, double energy_uj, double busy_us,
                        int64_t window_us, int cpu_count,
                        double min_idle_fraction, double process_cpu_us) {
  if (!this->initialized) {
    this->initialized = true;
    this->start_time_us = now_us;
    this->start_energy_uj = energy_uj;
    this->start_busy_us = busy_us;
    this->start_process_cpu_us = process_cpu_us;
    return;
  }

  if (now_us - this->start_time_us < window_us) {
    return;
  }

  const int64_t wall_us = now_us - this->start_time_us;
  const double delta_energy_uj = energy_uj - this->start_energy_uj;
  const double delta_process_cpu_us = process_cpu_us - this->start_process_cpu_us;
  (void)busy_us;
  (void)cpu_count;
  const double busy_fraction =
      wall_us > 0 ? delta_process_cpu_us / static_cast<double>(wall_us) : 1.0;
  if (delta_energy_uj > 0.0 && busy_fraction <= min_idle_fraction) {
    this->rate_uj_per_us =
        delta_energy_uj / static_cast<double>(wall_us);
  }

  this->start_time_us = now_us;
  this->start_energy_uj = energy_uj;
  this->start_busy_us = busy_us;
  this->start_process_cpu_us = process_cpu_us;
}

std::map<std::string, std::vector<std::string>>
RaplMonitor::discover_domains() {
  std::map<std::string, std::vector<std::string>> domains;
  std::error_code error;

  if (!fs::is_directory(this->rapl_root_, error) || error) {
    return domains;
  }

  std::vector<std::string> entries;
  for (fs::directory_iterator it(this->rapl_root_, error), end;
       !error && it != end; it.increment(error)) {
    entries.push_back(it->path().string());
  }
  if (error) {
    return domains;
  }
  std::sort(entries.begin(), entries.end());

  std::vector<std::pair<std::string, std::string>> packages;
  for (const auto &domain_path : entries) {
    const std::string name_path = domain_path + "/name";
    if (!fs::exists(name_path, error) || error) {
      error.clear();
      continue;
    }
    std::string domain_name = SysfsReader::read_string(name_path);
    std::transform(domain_name.begin(), domain_name.end(), domain_name.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    if (domain_name.find("package") != std::string::npos) {
      packages.emplace_back(fs::path(domain_path).filename().string(),
                            domain_path);
    }
  }

  auto add = [this, &domains, &error](const std::string &key,
                                      const std::string &domain_path) {
    const std::string name_path = domain_path + "/name";
    const std::string energy_path = domain_path + "/energy_uj";
    if (!fs::exists(name_path, error) || error ||
        !fs::exists(energy_path, error) || error) {
      error.clear();
      return;
    }
    double max_uj = 0.0;
    const std::string max_path = domain_path + "/max_energy_range_uj";
    if (fs::exists(max_path, error) && !error) {
      max_uj = SysfsReader::read_double(max_path);
    }
    error.clear();
    const int fd = open(energy_path.c_str(), O_RDONLY);
    if (fd < 0) {
      return;
    }
    auto counter = std::make_unique<DomainCounter>();
    counter->fd = fd;
    counter->max_uj = max_uj;
    domains[key].push_back(domain_path);
    this->counters_[key].push_back(std::move(counter));
  };

  for (const auto &[package_entry, package_path] : packages) {
    add("package", package_path);
    std::string package_name =
        SysfsReader::read_string(package_path + "/name");
    std::string digits;
    for (char c : package_name) {
      if (std::isdigit(static_cast<unsigned char>(c))) {
        digits.push_back(c);
      }
    }
    this->package_ids_.push_back(digits.empty()
                                     ? static_cast<int>(this->package_ids_.size())
                                     : std::stoi(digits));

    std::vector<std::string> candidates;
    for (fs::directory_iterator it(package_path, error), end;
         !error && it != end; it.increment(error)) {
      candidates.push_back(it->path().string());
    }
    error.clear();
    for (const auto &entry : entries) {
      const std::string base = fs::path(entry).filename().string();
      if (base.rfind(package_entry + ":", 0) == 0) {
        candidates.push_back(entry);
      }
    }

    for (const auto &sub_path : candidates) {
      const std::string name_path = sub_path + "/name";
      if (!fs::exists(name_path, error) || error) {
        error.clear();
        continue;
      }
      std::string sub_name = SysfsReader::read_string(name_path);
      std::transform(sub_name.begin(), sub_name.end(), sub_name.begin(),
                     [](unsigned char c) { return std::tolower(c); });
      if (sub_name == "core") {
        add("core", sub_path);
      } else if (sub_name == "uncore") {
        add("uncore", sub_path);
      }
    }
  }

  return domains;
}

double DomainCounter::read(int descriptor) {
  if (descriptor < 0) {
    return -1.0;
  }

  char buffer[64] = {0};
  const ssize_t bytes = pread(descriptor, buffer, sizeof(buffer) - 1, 0);
  if (bytes <= 0) {
    return -1.0;
  }

  char *end = nullptr;
  const double current = std::strtod(buffer, &end);
  if (end == buffer || current < 0.0) {
    return -1.0;
  }

  if (!this->initialized) {
    this->initialized = true;
    this->last_uj = current;
    return this->accumulated_uj;
  }

  if (this->initialized) {
    if (current < this->last_uj) {
      if (this->max_uj > 0.0) {
        this->accumulated_uj += this->max_uj - this->last_uj + current;
      }
    } else {
      this->accumulated_uj += current - this->last_uj;
    }
  }

  this->last_uj = current;
  return this->accumulated_uj;
}

int RaplMonitor::open_stat_file() const { return open("/proc/stat", O_RDONLY); }

std::tuple<int, int, bool> RaplMonitor::topology_for_cpu(int cpu_id) {
  const int64_t now_us =
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count();
  auto cached = this->topology_cache_.find(cpu_id);
  if (cached != this->topology_cache_.end() &&
      now_us - std::get<3>(cached->second) < 5000000) {
    return std::make_tuple(std::get<0>(cached->second),
                           std::get<1>(cached->second),
                           std::get<2>(cached->second));
  }
  const int socket_id = this->socket_for_cpu(cpu_id);
  int core_type = -1;
  bool smt = false;
  if (cpu_id >= 0) {
    std::ifstream core_type_file(this->cpu_root_ + "/cpu" +
                                 std::to_string(cpu_id) +
                                 "/topology/core_type");
    if (core_type_file.is_open()) {
      core_type_file >> core_type;
    } else if (this->host_max_freq_khz_ > 0) {
      std::ifstream freq_file(this->cpu_root_ + "/cpu" +
                              std::to_string(cpu_id) +
                              "/cpufreq/cpuinfo_max_freq");
      long freq = 0;
      if (freq_file.is_open() && (freq_file >> freq) && freq > 0) {
        core_type =
            freq < static_cast<long>(0.85 * this->host_max_freq_khz_) ? 1 : 2;
      }
    }
    std::ifstream siblings_file(this->cpu_root_ + "/cpu" +
                                std::to_string(cpu_id) +
                                "/topology/thread_siblings_list");
    if (siblings_file.is_open()) {
      std::string siblings;
      std::getline(siblings_file, siblings);
      smt = siblings.find(',') != std::string::npos ||
            siblings.find('-') != std::string::npos;
    }
  }
  const auto value = std::make_tuple(socket_id, core_type, smt, now_us);
  this->topology_cache_[cpu_id] = value;
  return std::make_tuple(socket_id, core_type, smt);
}

int RaplMonitor::socket_for_cpu(int cpu_id) const {
  if (cpu_id < 0) {
    return -1;
  }
  const std::string path = this->cpu_root_ + "/cpu" +
                           std::to_string(cpu_id) +
                           "/topology/physical_package_id";
  std::ifstream input(path);
  if (!input.is_open()) {
    return -1;
  }
  int package_id = -1;
  if (!(input >> package_id)) {
    return -1;
  }
  for (size_t index = 0; index < this->package_ids_.size(); ++index) {
    if (this->package_ids_[index] == package_id) {
      return static_cast<int>(index);
    }
  }
  return -1;
}

double RaplMonitor::read_domain_for_socket_uj_locked(const std::string &domain,
                                                     int socket_id) {
  auto it = this->counters_.find(domain);
  if (it == this->counters_.end() || socket_id < 0 ||
      socket_id >= static_cast<int>(it->second.size()) ||
      !it->second[socket_id]) {
    return -1.0;
  }
  auto &counter = it->second[socket_id];
  return counter->read(counter->fd);
}

double RaplMonitor::read_domain_uj_locked(const std::string &domain) {
  auto it = this->counters_.find(domain);
  if (it == this->counters_.end() || it->second.empty()) {
    return -1.0;
  }
  double total = 0.0;
  bool any = false;
  for (const auto &counter : it->second) {
    if (!counter) {
      continue;
    }
    const double value = counter->read(counter->fd);
    if (value >= 0.0) {
      total += value;
      any = true;
    }
  }
  return any ? total : -1.0;
}

double RaplMonitor::read_energy_uj() {
  std::lock_guard<std::mutex> lock(this->rapl_mutex_);
  return this->read_domain_uj_locked("package");
}

double RaplMonitor::read_package_energy_uj() {
  std::lock_guard<std::mutex> lock(this->rapl_mutex_);
  return this->read_domain_uj_locked("package");
}

double RaplMonitor::read_selected_energy_uj() {
  std::lock_guard<std::mutex> lock(this->rapl_mutex_);
  return this->read_domain_uj_locked(this->selected_domain_);
}

const std::string &RaplMonitor::energy_scope() const {
  return this->energy_scope_;
}

double RaplMonitor::idle_rate_uj_per_us() const {
  std::lock_guard<std::mutex> lock(this->rapl_mutex_);
  return this->idle_window_.rate_uj_per_us;
}

std::pair<double, double> RaplMonitor::read_busy_us_locked(int cpu_id) {
  const int64_t now_us =
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count();
  auto cached = this->busy_cache_.find(cpu_id);
  if (cached != this->busy_cache_.end() &&
      now_us - std::get<0>(cached->second) < BUSY_CACHE_US) {
    return {std::get<1>(cached->second), std::get<2>(cached->second)};
  }
  if (this->stat_fd_ < 0) {
    this->stat_fd_ = this->open_stat_file();
  }
  if (this->stat_fd_ < 0) {
    return {0.0, 0.0};
  }

  char buffer[8192] = {0};
  const ssize_t bytes = pread(this->stat_fd_, buffer, sizeof(buffer) - 1, 0);
  if (bytes <= 0) {
    return {0.0, 0.0};
  }

  const long clk_tck = sysconf(_SC_CLK_TCK);
  std::istringstream stream(buffer);
  std::string line;
  const std::string target =
      cpu_id >= 0 ? "cpu" + std::to_string(cpu_id) + " " : "cpu ";
  double cpu_busy = 0.0;
  while (std::getline(stream, line)) {
    if (line.rfind(target, 0) == 0) {
      cpu_busy = this->parse_proc_stat_line_busy_us(line, clk_tck);
      break;
    }
  }
  std::istringstream package_stream(buffer);
  std::string package_line;
  std::getline(package_stream, package_line);
  const double package_busy =
      this->parse_proc_stat_busy_us(package_line, clk_tck);
  this->busy_cache_[cpu_id] = {now_us, cpu_busy, package_busy};
  return {cpu_busy, package_busy};
}

namespace {
double read_process_cpu_us_now() {
  struct timespec ts;
  if (clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts) == 0) {
    return static_cast<double>(ts.tv_sec) * 1e6 +
           static_cast<double>(ts.tv_nsec) / 1e3;
  }
  return 0.0;
}
} // namespace

EnergySnapshot RaplMonitor::read_snapshot() {
  std::lock_guard<std::mutex> lock(this->rapl_mutex_);

  const int cpu_id = sched_getcpu();
  const auto topology = this->topology_for_cpu(cpu_id);
  const int socket_id = std::get<0>(topology);
  const int core_type = std::get<1>(topology);
  const bool smt_enabled = std::get<2>(topology);
  const double socket_energy_uj = this->read_domain_for_socket_uj_locked(
      this->selected_domain_, socket_id);
  const bool single_package = this->domain_paths_["package"].size() == 1;
  const double energy_uj =
      single_package && socket_energy_uj >= 0.0
          ? socket_energy_uj
          : this->read_domain_uj_locked(this->selected_domain_);
  const int64_t package_now_us =
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count();
  double package_uj =
      single_package && this->selected_domain_ == "package" &&
              socket_energy_uj >= 0.0
          ? socket_energy_uj
          : this->read_domain_uj_locked("package");
  if (package_uj < 0.0) {
    package_uj = energy_uj;
  }
  const int64_t now_us =
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count();

  EnergySnapshot snapshot;
  snapshot.energy_uj = std::max(0.0, energy_uj);
  snapshot.package_energy_uj = std::max(0.0, package_uj);
  const auto busy = this->read_busy_us_locked(cpu_id);
  snapshot.busy_us = busy.first;
  snapshot.package_busy_us = busy.second;
  snapshot.socket_energy_uj = std::max(0.0, socket_energy_uj);
  snapshot.socket_valid = socket_energy_uj >= 0.0;
  snapshot.time_us = now_us;
  snapshot.valid = energy_uj >= 0.0;
  snapshot.domain = this->selected_domain_;
  snapshot.package_count =
      static_cast<int>(this->domain_paths_["package"].size());
  snapshot.package_valid = snapshot.package_count > 0 && package_uj >= 0.0;
  snapshot.process_cpu_us = read_process_cpu_us_now();
  snapshot.cpu_id = cpu_id;
  snapshot.socket_id = socket_id;
  snapshot.core_type = core_type;
  snapshot.smt_enabled = smt_enabled;

  const double attribution_energy_uj =
      snapshot.socket_valid ? snapshot.socket_energy_uj : snapshot.energy_uj;
  const double attribution_busy_us =
      this->energy_scope_ == "package" ? snapshot.package_busy_us
                                       : snapshot.busy_us;
  if (snapshot.valid) {
    this->idle_window_.update(
        now_us, attribution_energy_uj, snapshot.busy_us, RATE_WINDOW_US,
        this->cpu_count_, this->idle_window_.min_idle_fraction,
        snapshot.process_cpu_us);
    this->rate_window_.update(now_us, attribution_energy_uj, snapshot.busy_us,
                              RATE_WINDOW_US,
                              this->idle_window_.rate_uj_per_us,
                              MIN_ENERGY_DELTA_UJ);
  }

  return snapshot;
}

double RaplMonitor::calculate_call_energy_uj(const EnergySnapshot &start,
                                             const EnergySnapshot &end,
                                             double thread_cpu_delta_us) {
  if (!start.valid || !end.valid) {
    return 0.0;
  }

  const double delta_energy_uj = end.energy_uj - start.energy_uj;
  const double delta_busy_us =
      this->energy_scope_ == "package"
          ? end.package_busy_us - start.package_busy_us
          : end.busy_us - start.busy_us;
  const int64_t delta_wall_us = std::max<int64_t>(0, end.time_us - start.time_us);

  std::lock_guard<std::mutex> lock(this->rapl_mutex_);
  const double dynamic_energy_uj = RaplMonitor::dynamic_energy_uj(
      delta_energy_uj, static_cast<double>(delta_wall_us),
      this->idle_window_.rate_uj_per_us);
  this->last_dynamic_energy_uj_ = dynamic_energy_uj;
  return this->attribute_energy(dynamic_energy_uj, delta_busy_us,
                                thread_cpu_delta_us,
                                this->rate_window_.rate_uj_per_busy_us);
}

void RateWindow::update(int64_t now_us, double energy_uj, double busy_us,
                        int64_t window_us, double idle_rate_uj_per_us,
                        double min_energy_uj, int64_t max_window_us) {
  if (!this->initialized) {
    this->initialized = true;
    this->start_time_us = now_us;
    this->start_energy_uj = energy_uj;
    this->start_busy_us = busy_us;
    return;
  }

  if (now_us - this->start_time_us < window_us) {
    return;
  }

  const int64_t delta_wall_us = now_us - this->start_time_us;
  const double delta_energy_uj =
      energy_uj - this->start_energy_uj -
      idle_rate_uj_per_us * static_cast<double>(delta_wall_us);
  const double delta_busy_us = busy_us - this->start_busy_us;
  if (delta_energy_uj < min_energy_uj &&
      now_us - this->start_time_us < max_window_us) {
    return;
  }
  if (delta_energy_uj > 0.0 && delta_busy_us > 0.0) {
    this->rate_uj_per_busy_us = delta_energy_uj / delta_busy_us;
  }

  this->start_time_us = now_us;
  this->start_energy_uj = energy_uj;
  this->start_busy_us = busy_us;
}

double RaplMonitor::parse_proc_stat_busy_us(const std::string &line,
                                            long clk_tck) {
  std::istringstream iss(line);
  std::string label;
  if (!(iss >> label) || label != "cpu") {
    return 0.0;
  }
  return RaplMonitor::parse_proc_stat_line_busy_us(line, clk_tck);
}

double RaplMonitor::parse_proc_stat_line_busy_us(const std::string &line,
                                                 long clk_tck) {
  std::istringstream iss(line);
  std::string label;
  if (!(iss >> label) || label.rfind("cpu", 0) != 0) {
    return 0.0;
  }

  // Fields: user nice system idle iowait irq softirq steal ...
  constexpr int STAT_FIELDS = 8;
  double values[STAT_FIELDS] = {0.0};
  for (int i = 0; i < STAT_FIELDS; ++i) {
    if (!(iss >> values[i])) {
      return 0.0;
    }
  }

  if (clk_tck <= 0) {
    clk_tck = 100;
  }

  double busy_jiffies =
      values[0] + values[1] + values[2] + values[5] + values[6] + values[7];
  return busy_jiffies * 1e6 / static_cast<double>(clk_tck);
}

double RaplMonitor::attribute_energy(double delta_energy_uj,
                                     double delta_busy_us,
                                     double thread_cpu_delta_us,
                                     double rate_uj_per_busy_us) {
  if (thread_cpu_delta_us <= 0.0) {
    return 0.0;
  }

  if (delta_energy_uj > 0.0 && delta_busy_us >= MIN_INTERVAL_US &&
      thread_cpu_delta_us >= MIN_INTERVAL_US) {
    double share = thread_cpu_delta_us / delta_busy_us;
    share = std::max(0.0, std::min(1.0, share));
    return delta_energy_uj * share;
  }

  if (rate_uj_per_busy_us > 0.0) {
    return rate_uj_per_busy_us * thread_cpu_delta_us;
  }

  return 0.0;
}

} // namespace utils
} // namespace poirot
