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
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

#include "poirot/utils/sysfs_reader.hpp"
#include "poirot/utils/thread_metrics.hpp"

namespace poirot {
namespace utils {

namespace {

struct ThreadIoFd {
  int fd = -1;
  pid_t pid = -1;
  ~ThreadIoFd() {
    if (fd >= 0) {
      close(fd);
    }
  }
};

thread_local ThreadIoFd g_thread_io_fd;

} // namespace

ThreadMetrics::ThreadMetrics() {
  const char *cache = std::getenv("POIROT_METRIC_CACHE_US");
  if (cache != nullptr && cache[0] != '\0') {
    char *end = nullptr;
    const long long value = std::strtoll(cache, &end, 10);
    if (end != cache && value > 0) {
      this->metric_cache_us_ = value;
    }
  }
  this->statm_fd_ = open("/proc/self/statm", O_RDONLY);
  this->statm_pid_ = getpid();
}

ThreadMetrics::~ThreadMetrics() {
  if (this->statm_fd_ >= 0) {
    close(this->statm_fd_);
  }
}

int64_t ThreadMetrics::read_cpu_time_us() const {
  struct timespec ts;
  if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0) {
    return static_cast<int64_t>(
        std::round(static_cast<double>(ts.tv_sec) * 1e6 +
                   static_cast<double>(ts.tv_nsec) / 1e3));
  }
  return 0;
}

int64_t ThreadMetrics::read_process_cpu_time_us() const {
  struct timespec ts;
  if (clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts) == 0) {
    return static_cast<int64_t>(
        std::round(static_cast<double>(ts.tv_sec) * 1e6 +
                   static_cast<double>(ts.tv_nsec) / 1e3));
  }
  return 0;
}

double ThreadMetrics::parse_scaling_freq_khz(const std::string &text) {
  try {
    size_t parsed = 0;
    const double khz = std::stod(text, &parsed);
    if (parsed == 0) {
      return 0.0;
    }
    return khz / 1000.0;
  } catch (const std::exception &) {
    return 0.0;
  }
}

int ThreadMetrics::read_cpu_id() const {
  const int cpu = sched_getcpu();
  return cpu >= 0 ? cpu : -1;
}

double ThreadMetrics::read_cpu_freq_mhz(int cpu_id) const {
  if (cpu_id < 0) {
    cpu_id = this->read_cpu_id();
  }
  if (cpu_id < 0) {
    return 0.0;
  }

  const auto now = std::chrono::steady_clock::now();
  {
    std::lock_guard<std::mutex> lock(this->freq_mutex_);
    auto it = this->freq_cache_.find(cpu_id);
    if (it != this->freq_cache_.end() &&
        now - it->second.second < std::chrono::milliseconds(100)) {
      ++this->freq_cache_hits_;
      return it->second.first;
    }
  }

  const std::string freq_path = "/sys/devices/system/cpu/cpu" +
                                std::to_string(cpu_id) +
                                "/cpufreq/scaling_cur_freq";
  std::ifstream freq_file(freq_path);
  if (freq_file.is_open()) {
    std::string text;
    if (std::getline(freq_file, text)) {
      const double mhz = this->parse_scaling_freq_khz(text);
      if (mhz > 0.0) {
        std::lock_guard<std::mutex> lock(this->freq_mutex_);
        this->freq_cache_[cpu_id] = {mhz, now};
        return mhz;
      }
    }
  }

  std::ifstream cpuinfo("/proc/cpuinfo");
  if (!cpuinfo.is_open()) {
    std::lock_guard<std::mutex> lock(this->freq_mutex_);
    this->freq_cache_[cpu_id] = {0.0, now};
    return 0.0;
  }

  bool in_cpu = false;
  std::string line;
  while (std::getline(cpuinfo, line)) {
    if (line.rfind("processor", 0) == 0) {
      const size_t colon = line.find(':');
      if (colon != std::string::npos) {
        try {
          in_cpu = std::stoi(line.substr(colon + 1)) == cpu_id;
        } catch (const std::exception &) {
          in_cpu = false;
        }
      }
    } else if (in_cpu && line.rfind("cpu MHz", 0) == 0) {
      const size_t colon = line.find(':');
      if (colon != std::string::npos) {
        try {
          const double mhz = std::stod(line.substr(colon + 1));
          std::lock_guard<std::mutex> lock(this->freq_mutex_);
          this->freq_cache_[cpu_id] = {mhz, now};
          return mhz;
        } catch (const std::exception &) {
          std::lock_guard<std::mutex> lock(this->freq_mutex_);
          this->freq_cache_[cpu_id] = {0.0, now};
          return 0.0;
        }
      }
    }
  }

  {
    std::lock_guard<std::mutex> lock(this->freq_mutex_);
    this->freq_cache_[cpu_id] = {0.0, now};
  }
  return 0.0;
}

uint64_t ThreadMetrics::frequency_cache_hits() const {
  std::lock_guard<std::mutex> lock(this->freq_mutex_);
  return this->freq_cache_hits_;
}

uint64_t ThreadMetrics::memory_cache_hits() const {
  std::lock_guard<std::mutex> lock(this->metric_mutex_);
  return this->memory_cache_hits_;
}

uint64_t ThreadMetrics::io_cache_hits() const {
  std::lock_guard<std::mutex> lock(this->metric_mutex_);
  return this->io_cache_hits_;
}

CpuContext ThreadMetrics::read_cpu_context() const {
  const int cpu_id = this->read_cpu_id();
  if (cpu_id < 0) {
    return CpuContext{};
  }
  return CpuContext{cpu_id, this->read_cpu_freq_mhz(cpu_id)};
}

ThreadStatus ThreadMetrics::read_thread_status() const {
  ThreadStatus status;
  status.mem_kb = this->read_memory_kb();

  struct rusage usage {};
  if (getrusage(RUSAGE_THREAD, &usage) == 0) {
    status.ctx_switches = static_cast<int64_t>(usage.ru_nvcsw) +
                          static_cast<int64_t>(usage.ru_nivcsw);
  }
  // Keep the nanosecond-resolution thread clock for CPU time; getrusage is
  // only used for the context-switch counters.
  status.cpu_time_us = this->read_cpu_time_us();
  return status;
}

int64_t ThreadMetrics::read_memory_kb() const {
  const auto now = std::chrono::steady_clock::now();
  if (this->metric_cache_us_ > 0) {
    std::lock_guard<std::mutex> lock(this->metric_mutex_);
    if (this->memory_cache_kb_ > 0 &&
        std::chrono::duration_cast<std::chrono::microseconds>(
            now - this->memory_cache_time_)
                .count() < this->metric_cache_us_) {
      ++this->memory_cache_hits_;
      return this->memory_cache_kb_;
    }
  }

  // /proc/self/statm is a single line of page counts. Keep the descriptor
  // open and pread it; the second field is the resident set size in pages.
  int64_t value = 0;
  const pid_t pid = getpid();
  if (this->statm_fd_ < 0 || this->statm_pid_ != pid) {
    if (this->statm_fd_ >= 0) {
      close(this->statm_fd_);
    }
    this->statm_fd_ = open("/proc/self/statm", O_RDONLY);
    this->statm_pid_ = pid;
  }
  if (this->statm_fd_ >= 0) {
    char buffer[128] = {0};
    const ssize_t bytes = pread(this->statm_fd_, buffer, sizeof(buffer) - 1, 0);
    if (bytes > 0) {
      int64_t total_pages = 0;
      int64_t resident_pages = 0;
      if (std::sscanf(buffer, "%ld %ld", &total_pages, &resident_pages) == 2) {
        const int64_t page_kb =
            static_cast<int64_t>(sysconf(_SC_PAGESIZE)) / 1024;
        value = resident_pages * page_kb;
      }
    }
  }

  if (this->metric_cache_us_ > 0) {
    std::lock_guard<std::mutex> lock(this->metric_mutex_);
    this->memory_cache_time_ = now;
    this->memory_cache_kb_ = value;
  }
  return value;
}

ThreadIoBytes ThreadMetrics::read_io_bytes() const {
  const auto now = std::chrono::steady_clock::now();
  if (this->metric_cache_us_ > 0) {
    std::lock_guard<std::mutex> lock(this->metric_mutex_);
    if (this->io_cache_time_ != std::chrono::steady_clock::time_point{} &&
        std::chrono::duration_cast<std::chrono::microseconds>(
            now - this->io_cache_time_)
                .count() < this->metric_cache_us_) {
      ++this->io_cache_hits_;
      return this->io_cache_;
    }
  }

  ThreadIoBytes io_bytes;
  const pid_t pid = getpid();
  if (g_thread_io_fd.fd < 0 || g_thread_io_fd.pid != pid) {
    if (g_thread_io_fd.fd >= 0) {
      close(g_thread_io_fd.fd);
    }
    const std::string io_path = SysfsReader::get_thread_status_path("io");
    g_thread_io_fd.fd = open(io_path.c_str(), O_RDONLY);
    g_thread_io_fd.pid = pid;
  }
  if (g_thread_io_fd.fd >= 0) {
    char buffer[512] = {0};
    const ssize_t bytes =
        pread(g_thread_io_fd.fd, buffer, sizeof(buffer) - 1, 0);
    if (bytes > 0) {
      const char *read_ptr = std::strstr(buffer, "read_bytes:");
      const char *write_ptr = std::strstr(buffer, "write_bytes:");
      if (read_ptr != nullptr) {
        io_bytes.read_bytes = std::strtoll(read_ptr + 11, nullptr, 10);
      }
      if (write_ptr != nullptr) {
        io_bytes.write_bytes = std::strtoll(write_ptr + 12, nullptr, 10);
      }
    }
  }

  if (this->metric_cache_us_ > 0) {
    std::lock_guard<std::mutex> lock(this->metric_mutex_);
    this->io_cache_time_ = now;
    this->io_cache_ = io_bytes;
  }
  return io_bytes;
}

int64_t ThreadMetrics::read_context_switches() const {
  // getrusage(RUSAGE_THREAD) exposes the calling thread's voluntary and
  // non-voluntary switches without parsing /proc.
  struct rusage usage {};
  if (getrusage(RUSAGE_THREAD, &usage) != 0) {
    return 0;
  }
  return static_cast<int64_t>(usage.ru_nvcsw) +
         static_cast<int64_t>(usage.ru_nivcsw);
}

int ThreadMetrics::get_pid() const { return static_cast<int>(getpid()); }

int ThreadMetrics::read_num_threads() const {
  // Field 20 of /proc/self/stat is num_threads. After the parenthesized
  // comm field, state is field 3 (index 0), so num_threads is index 17.
  std::ifstream stat("/proc/self/stat");
  if (stat.is_open()) {
    std::string line;
    if (std::getline(stat, line)) {
      const size_t close_paren = line.rfind(')');
      if (close_paren != std::string::npos && close_paren + 2 < line.size()) {
        std::istringstream iss(line.substr(close_paren + 2));
        std::string token;
        int field = 3;
        while (iss >> token) {
          if (field == 20) {
            try {
              return std::stoi(token);
            } catch (const std::exception &) {
              break;
            }
          }
          ++field;
        }
      }
    }
  }

  // Fallback to /proc/self/status.
  std::ifstream status("/proc/self/status");
  if (status.is_open()) {
    std::string line;
    while (std::getline(status, line)) {
      if (line.compare(0, 8, "Threads:") == 0) {
        std::istringstream iss(line.substr(8));
        int threads = 1;
        iss >> threads;
        return threads;
      }
    }
  }

  return 1;
}

} // namespace utils
} // namespace poirot
