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

#ifndef POIROT__UTILS__RAPL_MONITOR_HPP_
#define POIROT__UTILS__RAPL_MONITOR_HPP_

#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace poirot {
namespace utils {

constexpr char RAPL_PATH[] = "/sys/class/powercap/intel-rapl";

/**
 * @struct EnergySnapshot
 * @brief Point-in-time CPU energy and system busy-time reading.
 */
struct EnergySnapshot {
  /// @brief Accumulated selected-domain energy in microjoules (wrap-handled).
  double energy_uj = 0.0;
  /// @brief Accumulated package-domain energy in microjoules.
  double package_energy_uj = 0.0;
  /// @brief Cumulative busy time of the thread's CPU in microseconds.
  double busy_us = 0.0;
  /// @brief Cumulative busy time across all CPUs in microseconds.
  double package_busy_us = 0.0;
  /// @brief Steady-clock timestamp in microseconds.
  int64_t time_us = 0;
  /// @brief False when RAPL is unavailable or unreadable.
  bool valid = false;
  /// @brief Selected domain name ("core", "package", or empty).
  std::string domain;
  /// @brief Number of packages discovered (1 on a single-socket host).
  int package_count = 0;
  /// @brief True when the package-domain total was read successfully.
  bool package_valid = false;
  /// @brief Process CPU time at the snapshot in microseconds.
  double process_cpu_us = 0.0;
  /// @brief CPU the thread ran on at the snapshot, or -1.
  int cpu_id = -1;
  /// @brief Package index for the thread's CPU, or -1.
  int socket_id = -1;
  /// @brief Selected-domain energy for the thread's package.
  double socket_energy_uj = 0.0;
  /// @brief True when the per-socket counter was read successfully.
  bool socket_valid = false;
  /// @brief Hybrid core type (1 = E-core, 2 = P-core), or -1.
  int core_type = -1;
  /// @brief True when the CPU has SMT siblings.
  bool smt_enabled = false;
};

/**
 * @struct DomainCounter
 * @brief Wrap-aware accumulator for one RAPL powercap domain.
 *
 * Owns a file descriptor, so copy and assignment are deleted.
 */
struct DomainCounter {
  /// @brief Cached energy_uj descriptor.
  int fd = -1;
  /// @brief True after the first raw sample.
  bool initialized = false;
  /// @brief Last raw counter value in microjoules.
  double last_uj = 0.0;
  /// @brief Maximum counter value before wrap-around.
  double max_uj = 0.0;
  /// @brief Accumulated counter delta in microjoules.
  double accumulated_uj = 0.0;

  DomainCounter() = default;
  DomainCounter(const DomainCounter &) = delete;
  DomainCounter &operator=(const DomainCounter &) = delete;

  ~DomainCounter() {
    if (this->fd >= 0) {
      close(this->fd);
    }
  }

  /**
   * @brief Read the raw counter and return the accumulated delta.
   * @param descriptor Open energy_uj descriptor.
   * @return Accumulated microjoules, or -1.0 on failure.
   */
  double read(int descriptor);
};

/**
 * @struct IdleWindow
 * @brief Lazy estimator of package energy per wall microsecond while idle.
 */
struct IdleWindow {
  /// @brief Idle energy per wall microsecond in uJ/us.
  double rate_uj_per_us = 0.0;
  /// @brief True once the window has been initialized.
  bool initialized = false;
  /// @brief Window start time in us.
  int64_t start_time_us = 0;
  /// @brief Accumulated energy at window start in uJ.
  double start_energy_uj = 0.0;
  /// @brief System busy time at window start in us.
  double start_busy_us = 0.0;
  /// @brief Busy fraction below which a window counts as idle.
  double min_idle_fraction = 0.001;
  /// @brief Process CPU time at window start in microseconds.
  double start_process_cpu_us = 0.0;

  /**
   * @brief Refresh the idle rate when a mostly idle window has elapsed.
   * @param now_us Current steady-clock time in microseconds.
   * @param energy_uj Current accumulated energy in microjoules.
   * @param busy_us Current cumulative system busy time in microseconds.
   * @param window_us Window duration in microseconds.
   * @param cpu_count Number of online CPUs.
   * @param min_idle_fraction Busy fraction below which the window is idle.
   */
  void update(int64_t now_us, double energy_uj, double busy_us,
              int64_t window_us, int cpu_count, double min_idle_fraction,
              double process_cpu_us = 0.0);
};

/**
 * @struct RateWindow
 * @brief Lazy windowed estimator of energy per system busy microsecond.
 *
 * The window is opened on first use and refreshed only when it has been
 * open for at least the configured window duration, so it can be driven
 * by call-boundary reads without a dedicated sampler thread.
 */
struct RateWindow {
  /// @brief Energy per system busy microsecond in uJ/us.
  double rate_uj_per_busy_us = 0.0;
  /// @brief Accumulated energy at window start in uJ.
  double start_energy_uj = 0.0;
  /// @brief System busy time at window start in us.
  double start_busy_us = 0.0;
  /// @brief Window start time in us.
  int64_t start_time_us = 0;
  /// @brief True after the first sample.
  bool initialized = false;

  /**
   * @brief Refresh the rate when the window has been open for window_us.
   *
   * Samples with no positive energy and busy-time deltas are discarded,
   * but the window is always reset once it elapses so idle periods
   * cannot poison the rate.
   *
   * @param now_us Current steady-clock time in microseconds.
   * @param energy_uj Current accumulated energy in microjoules.
   * @param busy_us Current cumulative system busy time in microseconds.
   * @param window_us Window duration in microseconds.
   * @param idle_rate_uj_per_us Idle energy per wall microsecond.
   */
  void update(int64_t now_us, double energy_uj, double busy_us,
              int64_t window_us, double idle_rate_uj_per_us = 0.0,
              double min_energy_uj = 0.0,
              int64_t max_window_us = 1000000);
};

static constexpr uint8_t QUALITY_OK = 0;
static constexpr uint8_t QUALITY_SHORT_INTERVAL = 1;
static constexpr uint8_t QUALITY_NESTED = 2;
static constexpr uint8_t QUALITY_FREQ_CHANGED = 4;
static constexpr uint8_t QUALITY_DOMAIN_FALLBACK = 8;
static constexpr uint8_t QUALITY_MULTI_PROCESS = 16;
static constexpr uint8_t QUALITY_MULTI_SOCKET = 32;
static constexpr uint8_t QUALITY_IDLE_NOT_CALIBRATED = 64;
static constexpr uint8_t QUALITY_OVERLAP = 128;
static constexpr double MIN_ENERGY_DELTA_UJ = 100.0;
static constexpr int64_t BUSY_CACHE_US = 20000;
static constexpr int64_t PACKAGE_CACHE_US = 100000;

/**
 * @class EnergyMonitor
 * @brief Class for monitoring CPU energy consumption.
 *
 * Provides methods for reading energy from RAPL, hwmon, or estimating
 * from power measurements. Maintains state for tracking accumulated energy.
 */
class RaplMonitor {
public:
  /**
   * @brief Constructor.
   * @param rapl_root Directory containing the powercap domain entries.
   */
  explicit RaplMonitor(std::string rapl_root = RAPL_PATH,
                       std::string cpu_root = "/sys/devices/system/cpu",
                       std::string energy_scope = "",
                       std::string proc_stat_path = "/proc/stat");

  /**
   * @brief Return the preferred RAPL domain present in the map.
   * @param domains Domain name -> sysfs path.
   * @return "core" when present, otherwise "package", otherwise empty.
   */
  static std::string select_domain(
      const std::map<std::string, std::vector<std::string>> &domains);

  /**
   * @brief Return the non-idle part of a measured energy delta.
   * @param delta_energy_uj Measured energy delta in microjoules.
   * @param delta_wall_us Wall time of the interval in microseconds.
   * @param idle_rate_uj_per_us Idle energy per wall microsecond.
   * @return Dynamic energy in microjoules (never negative).
   */
  static double dynamic_energy_uj(double delta_energy_uj,
                                  double delta_wall_us,
                                  double idle_rate_uj_per_us);

  /**
   * @brief Return the raw package-domain delta for a call.
   */
  static double package_energy_delta_uj(const EnergySnapshot &start,
                                        const EnergySnapshot &end);

  /**
   * @brief Return the mean of the valid start/end frequency samples.
   */
  static double mean_freq_mhz(double start_freq_mhz, double end_freq_mhz);

  /**
   * @brief Return a domain name only when the corresponding snapshot is valid.
   */
  static std::string snapshot_domain(const EnergySnapshot &start,
                                     const EnergySnapshot &end);

  /**
   * @brief Return the bitmask of attribution caveats for one call.
   * @param thread_cpu_delta_us Thread CPU time of the call.
   * @param delta_busy_us System busy-time delta of the call.
   * @param has_parent True when the call is nested.
   * @param start_cpu_id CPU at call start.
   * @param end_cpu_id CPU at call end.
   * @param domain Selected RAPL domain.
   * @return Bitmask of QUALITY_* flags.
   */
  static uint8_t quality_flags(double thread_cpu_delta_us,
                               double delta_busy_us, bool has_parent,
                               int start_cpu_id, int end_cpu_id,
                               const std::string &domain,
                               int package_count = 1,
                               bool idle_calibrated = true,
                               bool overlap = false,
                               double process_cpu_delta_us = 0.0);

  /**
   * @brief Return high-byte flags for the GPU sampler window.
   */
  static uint8_t gpu_window_flags(double wall_time_us, double gpu_window_us);

  /**
   * @brief Return approximate cycles from CPU microseconds and MHz.
   */
  static double cpu_cycles(double cpu_time_us, double freq_mhz);

  /**
   * @brief Return False when a call is below the useful counter resolution.
   */
  static bool energy_resolution_ok(double dynamic_energy_uj);

  /**
   * @brief Return the last dynamic energy delta used for attribution.
   */
  double last_dynamic_energy_uj() const;

  /**
   * @brief Destructor; closes the cached powercap and /proc/stat descriptors.
   */
  ~RaplMonitor();

  /**
   * @brief Read accumulated package energy in microjoules.
   *
   * Keeps the historical package-domain contract used by the experiment
   * scripts and by `cpu_total_energy_uj`.
   *
   * @return Accumulated package energy in microjoules, or -1.0.
   */
  double read_energy_uj();

  /**
   * @brief Read accumulated package-domain energy in microjoules.
   * @return Accumulated package energy in microjoules, or -1.0.
   */
  double read_package_energy_uj();

  /**
   * @brief Read accumulated selected-domain (core-preferred) energy.
   * @return Accumulated selected-domain energy in microjoules, or -1.0.
   */
  double read_selected_energy_uj();

  /**
   * @brief Return the active attribution scope.
   */
  const std::string &energy_scope() const;

  /**
   * @brief Return the learned idle energy rate in uJ per wall microsecond.
   */
  double idle_rate_uj_per_us() const;

  /// @brief Minimum interval for the measured attribution path (20 ms).
  static constexpr double MIN_INTERVAL_US = 20000.0;

  /**
   * @brief Attribute a measured package-energy delta to a thread.
   *
   * Uses the interval path when a measurable energy delta and at least
   * MIN_INTERVAL_US of both system busy time and call CPU time are
   * available; otherwise falls back to the measured rate. The call-side
   * guard prevents a short call on a many-core host from being diluted by
   * unrelated busy time. Returns 0 when no usable data exists.
   *
   * @param delta_energy_uj Package energy delta over the call interval.
   * @param delta_busy_us System busy CPU time delta over the call interval.
   * @param thread_cpu_delta_us Thread CPU time delta over the call interval.
   * @param rate_uj_per_busy_us Fallback energy rate in uJ per busy us.
   * @return Attributed thread energy in microjoules.
   */
  static double attribute_energy(double delta_energy_uj, double delta_busy_us,
                                 double thread_cpu_delta_us,
                                 double rate_uj_per_busy_us);

  /**
   * @brief Parse the aggregate `cpu` line of /proc/stat into busy time.
   *
   * Busy time is user + nice + system + irq + softirq + steal; guest
   * time is already included in user/nice and must not be added again.
   *
   * @param line The first line of /proc/stat (starting with "cpu").
   * @param clk_tck Ticks per second (_SC_CLK_TCK); falls back to 100 if <= 0.
   * @return Busy CPU time in microseconds, or 0.0 on parse failure.
   */
  static double parse_proc_stat_line_busy_us(const std::string &line,
                                             long clk_tck);

  static double parse_proc_stat_busy_us(const std::string &line, long clk_tck);

  /**
   * @brief Read a combined CPU energy and system busy-time snapshot.
   *
   * Also refreshes the lazy fallback rate window when it has elapsed.
   *
   * @return Snapshot; `valid` is false when RAPL is unreadable.
   */
  EnergySnapshot read_snapshot();

  /**
   * @brief Calculate the CPU energy attributed to a profiled call.
   *
   * @param start Snapshot taken at function start.
   * @param end Snapshot taken at function end.
   * @param thread_cpu_delta_us Thread CPU time consumed by the call.
   * @return Attributed energy in microjoules (never negative).
   */
  double calculate_call_energy_uj(const EnergySnapshot &start,
                                  const EnergySnapshot &end,
                                  double thread_cpu_delta_us);

protected:
  /**
   * @brief Access the idle window (used by tests and subclasses).
   */
  IdleWindow &idle_window() { return idle_window_; }

  /**
   * @brief Discover package/core/uncore domains and open their counters.
   * @return Domain name -> sysfs path.
   */
  std::map<std::string, std::vector<std::string>> discover_domains();

  /**
   * @brief Access the fallback rate window (used by tests and subclasses).
   */
  RateWindow &rate_window() { return rate_window_; }

  /**
   * @brief Open the configured proc-stat file, returning -1 on failure.
   */
  int open_stat_file() const;

private:
  /// @brief Lazy fallback rate window.
  RateWindow rate_window_;
  /// @brief Lazy idle-energy window.
  IdleWindow idle_window_;
  /// @brief Rate window duration in microseconds.
  static constexpr int64_t RATE_WINDOW_US = 250000;
  /// @brief Online CPU count.
  int cpu_count_ = 1;
  /// @brief Last dynamic energy delta used for attribution.
  double last_dynamic_energy_uj_ = 0.0;
  /// @brief Per-CPU topology cache: socket, core type, SMT, timestamp.
  std::map<int, std::tuple<int, int, bool, int64_t>> topology_cache_;
  /// @brief Per-CPU busy-time cache: timestamp, CPU busy, package busy.
  std::map<int, std::tuple<int64_t, double, double>> busy_cache_;
  /// @brief Cached package total: timestamp, microjoules.
  std::pair<int64_t, double> package_cache_{0, 0.0};

  /**
   * @brief Read an accumulated domain counter; caller holds rapl_mutex_.
   * @param domain Domain name.
   * @return Accumulated energy in uJ, or -1.0 when unavailable.
   */
  double read_domain_uj_locked(const std::string &domain);

  /**
   * @brief Map a CPU id to the package index used by the counters.
   */
  int socket_for_cpu(int cpu_id) const;

  /**
   * @brief Return cached topology for a CPU.
   */
  std::tuple<int, int, bool> topology_for_cpu(int cpu_id);

  /**
   * @brief Read one package's domain counter; caller holds rapl_mutex_.
   */
  double read_domain_for_socket_uj_locked(const std::string &domain,
                                          int socket_id);

  /**
   * @brief Read system busy time from /proc/stat; caller holds rapl_mutex_.
   * @return Cumulative busy time in microseconds, or 0.0 on failure.
   */
  std::pair<double, double> read_busy_us_locked(int cpu_id = -1);

  /// @brief Mutex for thread-safe RAPL readings
  mutable std::mutex rapl_mutex_;
  /// @brief Root of the powercap hierarchy.
  std::string rapl_root_;
  /// @brief Root of the CPU topology tree.
  std::string cpu_root_;
  /// @brief Attribution scope: package (default) or thread.
  std::string energy_scope_;
  /// @brief Path to the proc-stat file (injectable for tests).
  std::string proc_stat_path_;
  /// @brief Package ids in discovery order.
  std::vector<int> package_ids_;
  /// @brief Highest cpuinfo_max_freq across CPUs (kHz).
  long host_max_freq_khz_ = 0;
  /// @brief Domain name -> sysfs paths (one per package for core/package).
  std::map<std::string, std::vector<std::string>> domain_paths_;
  /// @brief Domain name -> wrap-aware counters.
  std::map<std::string, std::vector<std::unique_ptr<DomainCounter>>> counters_;
  /// @brief Selected domain name (core preferred).
  std::string selected_domain_;
  /// @brief Cached descriptor for /proc/stat.
  int stat_fd_ = -1;
};

} // namespace utils
} // namespace poirot

#endif // POIROT__UTILS__RAPL_MONITOR_HPP_
