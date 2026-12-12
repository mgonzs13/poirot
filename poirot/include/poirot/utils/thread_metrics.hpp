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

#ifndef POIROT__UTILS__THREAD_METRICS_HPP_
#define POIROT__UTILS__THREAD_METRICS_HPP_

#include <chrono>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <utility>

namespace poirot {
namespace utils {

/**
 * @struct ThreadIoBytes
 * @brief Structure to hold thread I/O byte counts.
 */
struct ThreadIoBytes {
  int64_t read_bytes = 0;
  int64_t write_bytes = 0;
};

/// @brief Combined resident memory and context-switch snapshot for one thread.
struct ThreadStatus {
  int64_t mem_kb = 0;
  int64_t ctx_switches = 0;
  int64_t cpu_time_us = 0;
};

/// @brief CPU the calling thread ran on and its effective frequency.
struct CpuContext {
  int cpu_id = -1;
  double freq_mhz = 0.0;
};

/**
 * @class ThreadMetrics
 * @brief Utility class for reading thread-level metrics.
 *
 * Provides methods for measuring CPU time, memory, I/O, and context
 * switches for the current thread. All methods are thread-safe and
 * read data for the calling thread.
 */
class ThreadMetrics {
public:
  /**
   * @brief Constructor; opens the cached process memory descriptor.
   */
  ThreadMetrics();

  /**
   * @brief Destructor; closes the cached process memory descriptor.
   */
  ~ThreadMetrics();

  ThreadMetrics(const ThreadMetrics &) = delete;
  ThreadMetrics &operator=(const ThreadMetrics &) = delete;

  /**
   * @brief Read thread CPU time in microseconds.
   * @return CPU time in microseconds.
   */
  int64_t read_cpu_time_us() const;

  /**
   * @brief Read process CPU time in microseconds.
   * @return CPU time in microseconds.
   */
  int64_t read_process_cpu_time_us() const;

  /**
   * @brief Parse a scaling_cur_freq value (kHz) into MHz.
   * @param text Raw sysfs contents.
   * @return Frequency in MHz, or 0.0 on parse failure.
   */
  static double parse_scaling_freq_khz(const std::string &text);

  /**
   * @brief Return the CPU the calling thread is running on, or -1.
   */
  int read_cpu_id() const;

  /**
   * @brief Return the effective frequency of a CPU in MHz.
   * @param cpu_id CPU index, or -1 to use the current CPU.
   * @return Frequency in MHz, or 0.0 when unavailable.
   */
  double read_cpu_freq_mhz(int cpu_id = -1) const;

  /**
   * @brief Return the CPU id and effective frequency for this thread.
   */
  CpuContext read_cpu_context() const;

  /**
   * @brief Return the number of frequency cache hits (test observability).
   */
  uint64_t frequency_cache_hits() const;

  /**
   * @brief Return the number of memory-value cache hits (test observability).
   */
  uint64_t memory_cache_hits() const;

  /**
   * @brief Return the number of I/O-value cache hits (test observability).
   */
  uint64_t io_cache_hits() const;

  /**
   * @brief Read resident memory and context switches with one status read.
   * @return Combined snapshot.
   */
  ThreadStatus read_thread_status() const;

  /**
   * @brief Read thread memory usage in KB.
   * @return Memory usage in KB (VmRSS).
   */
  int64_t read_memory_kb() const;

  /**
   * @brief Read thread I/O bytes.
   * @return ThreadIoBytes structure with read and write byte counts.
   */
  ThreadIoBytes read_io_bytes() const;

  /**
   * @brief Read thread context switches (voluntary + non-voluntary).
   * @return Total number of context switches.
   */
  int64_t read_context_switches() const;

  /**
   * @brief Read the PID of the current process.
   * @return Process ID (PID).
   */
  int get_pid() const;

  /**
   * @brief Read number of threads in the current process.
   * @return Number of threads.
   */
  int read_num_threads() const;

private:
  /// @brief Cached descriptor for /proc/self/statm and its PID.
  mutable int statm_fd_ = -1;
  mutable pid_t statm_pid_ = 0;
  /// @brief Per-CPU frequency cache and hit counter.
  mutable std::mutex freq_mutex_;
  mutable std::map<int,
                   std::pair<double, std::chrono::steady_clock::time_point>>
      freq_cache_;
  mutable uint64_t freq_cache_hits_ = 0;
  /// @brief Optional value caches for the slow /proc metrics.
  int64_t metric_cache_us_ = 0;
  mutable std::mutex metric_mutex_;
  mutable std::chrono::steady_clock::time_point memory_cache_time_{};
  mutable int64_t memory_cache_kb_ = 0;
  mutable uint64_t memory_cache_hits_ = 0;
  mutable std::chrono::steady_clock::time_point io_cache_time_{};
  mutable ThreadIoBytes io_cache_;
  mutable uint64_t io_cache_hits_ = 0;
};

} // namespace utils
} // namespace poirot

#endif // POIROT__UTILS__THREAD_METRICS_HPP_
