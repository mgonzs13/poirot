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
#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>

#include "poirot/utils/rapl_monitor.hpp"

using poirot::utils::RaplMonitor;

TEST(RaplMonitorTest, AttributeEnergyIntervalPath) {
  // 1000 uJ measured over 100 ms of system busy time; thread used 50 ms.
  double energy = RaplMonitor::attribute_energy(1000.0, 100000.0, 50000.0, 0.0);
  EXPECT_DOUBLE_EQ(energy, 500.0);
}

TEST(RaplMonitorTest, AttributeEnergyClampsShareToOne) {
  // Thread CPU time exceeds system busy time -> share clamped to 1.
  double energy =
      RaplMonitor::attribute_energy(1000.0, 100000.0, 200000.0, 0.0);
  EXPECT_DOUBLE_EQ(energy, 1000.0);
}

TEST(RaplMonitorTest, AttributeEnergyUsesRateForShortIntervals) {
  // Busy delta below MIN_INTERVAL_US (20 ms) -> fallback rate path.
  double energy = RaplMonitor::attribute_energy(1000.0, 5000.0, 10000.0, 0.05);
  EXPECT_DOUBLE_EQ(energy, 500.0);
}

TEST(RaplMonitorTest, AttributeEnergyUsesRateForShortCallOnBusyHost) {
  // System busy time is long, but the call itself is only 5 ms. The call-side
  // guard must force the rate path instead of diluting the call by unrelated
  // busy time on other cores.
  double energy = RaplMonitor::attribute_energy(1000.0, 100000.0, 5000.0, 0.2);
  EXPECT_DOUBLE_EQ(energy, 1000.0);
}

TEST(RaplMonitorTest, AttributeEnergyUsesRateWhenNoEnergyDelta) {
  double energy = RaplMonitor::attribute_energy(0.0, 100000.0, 10000.0, 0.2);
  EXPECT_DOUBLE_EQ(energy, 2000.0);
}

TEST(RaplMonitorTest, AttributeEnergyReturnsZeroWithoutData) {
  EXPECT_DOUBLE_EQ(RaplMonitor::attribute_energy(0.0, 100000.0, 10000.0, 0.0),
                   0.0);
  EXPECT_DOUBLE_EQ(RaplMonitor::attribute_energy(1000.0, 100000.0, 0.0, 0.5),
                   0.0);
}

TEST(RaplMonitorTest, AttributeEnergyNeverReturnsNegative) {
  // Negative inputs must never produce negative attributed energy.
  EXPECT_DOUBLE_EQ(
      RaplMonitor::attribute_energy(-1000.0, 100000.0, 10000.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(RaplMonitor::attribute_energy(0.0, 100000.0, 10000.0, -0.5),
                   0.0);
}

TEST(RateWindowTest, InitializesWithoutRate) {
  poirot::utils::RateWindow window;
  window.update(1000, 100.0, 200.0, 250000);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_busy_us, 0.0);
  EXPECT_EQ(window.start_time_us, 1000);
}

TEST(RateWindowTest, UpdatesAfterWindowElapsed) {
  poirot::utils::RateWindow window;
  window.update(1000, 100.0, 200.0, 250000);
  // Window not yet elapsed: no update.
  window.update(200000, 140.0, 280.0, 250000);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_busy_us, 0.0);
  // Window elapsed: (150 - 100) / (300 - 200) = 0.5 uJ per busy us.
  window.update(251000, 150.0, 300.0, 250000);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_busy_us, 0.5);
}

TEST(RateWindowTest, DiscardsIdleWindowAndResets) {
  poirot::utils::RateWindow window;
  window.update(1000, 100.0, 200.0, 250000);
  window.update(251000, 150.0, 300.0, 250000); // rate = 0.5
  // No deltas: discard sample, keep previous rate, reset window.
  window.update(502000, 150.0, 300.0, 250000);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_busy_us, 0.5);
  // New valid window: (250 - 150) / (400 - 300) = 1.0.
  window.update(753000, 250.0, 400.0, 250000);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_busy_us, 1.0);
}

TEST(RaplMonitorTest, ParseProcStatBusyTime) {
  // user nice system idle iowait irq softirq steal guest guest_nice
  std::string line = "cpu  100 0 50 200 10 0 5 0 7 3";
  // busy = 100 + 0 + 50 + 0 + 5 + 0 = 155 jiffies; at 100 Hz -> 1,550,000 us.
  // Guest time (7, 3) is already included in user/nice and must be ignored.
  EXPECT_DOUBLE_EQ(RaplMonitor::parse_proc_stat_busy_us(line, 100), 1550000.0);
  // clk_tck <= 0 falls back to 100.
  EXPECT_DOUBLE_EQ(RaplMonitor::parse_proc_stat_busy_us(line, 0), 1550000.0);
}

TEST(RaplMonitorTest, ParseProcStatRejectsMalformedLines) {
  EXPECT_DOUBLE_EQ(RaplMonitor::parse_proc_stat_busy_us("", 100), 0.0);
  EXPECT_DOUBLE_EQ(RaplMonitor::parse_proc_stat_busy_us("cpu0 1 2 3 4", 100),
                   0.0);
  EXPECT_DOUBLE_EQ(RaplMonitor::parse_proc_stat_busy_us("cpu  1 2 3", 100),
                   0.0);
}

TEST(RaplMonitorTest, CalculateCallEnergyReturnsZeroForInvalidSnapshots) {
  RaplMonitor monitor;
  poirot::utils::EnergySnapshot start;
  poirot::utils::EnergySnapshot end;
  EXPECT_DOUBLE_EQ(monitor.calculate_call_energy_uj(start, end, 1000.0), 0.0);
}

TEST(RaplMonitorTest, CalculateCallEnergyUsesIntervalPath) {
  // Valid snapshots: 1000 uJ over 100 ms busy; thread used 50 ms -> 500 uJ.
  RaplMonitor monitor;
  poirot::utils::EnergySnapshot start;
  start.energy_uj = 0.0;
  start.busy_us = 0.0;
  start.valid = true;
  poirot::utils::EnergySnapshot end;
  end.energy_uj = 1000.0;
  end.busy_us = 100000.0;
  end.package_busy_us = 100000.0;
  end.valid = true;
  EXPECT_DOUBLE_EQ(monitor.calculate_call_energy_uj(start, end, 50000.0),
                   500.0);
}

TEST(RaplMonitorTest, SelectsCoreDomain) {
  std::map<std::string, std::vector<std::string>> domains{
      {"package", {"/tmp/package"}}, {"core", {"/tmp/core"}}};
  EXPECT_EQ(RaplMonitor::select_domain(domains), "core");
}

TEST(RaplMonitorTest, FallsBackToPackageDomain) {
  std::map<std::string, std::vector<std::string>> domains{
      {"package", {"/tmp/package"}}};
  EXPECT_EQ(RaplMonitor::select_domain(domains), "package");
}

TEST(RaplMonitorTest, MissingRaplIsInvalid) {
  const auto missing = std::filesystem::temp_directory_path() /
                       ("poirot-no-rapl-" + std::to_string(getpid()));
  std::filesystem::remove_all(missing);
  RaplMonitor monitor(missing.string());
  auto snapshot = monitor.read_snapshot();
  EXPECT_FALSE(snapshot.valid);
  EXPECT_DOUBLE_EQ(snapshot.energy_uj, 0.0);
  EXPECT_TRUE(snapshot.domain.empty());
}

TEST(IdleWindowTest, LearnsIdleRateAndIgnoresBusyWindows) {
  poirot::utils::IdleWindow window;
  window.update(0, 1000.0, 1000.0, 250000, 8, 0.10);
  window.update(250000, 1250.0, 3000.0, 250000, 8, 0.10);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_us, 0.001);
  window.update(500000, 3000.0, 2000000.0, 250000, 8, 0.10, 100000.0);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_us, 0.001);
}

TEST(IdleWindowTest, IgnoresCallbackDutyCycle) {
  poirot::utils::IdleWindow window;
  window.update(0, 1000.0, 1000.0, 250000, 8, 0.001, 0.0);
  // 3% process CPU is a 100 Hz / 0.3 ms callback, not idle.
  window.update(250000, 1250.0, 2000000.0, 250000, 8, 0.001, 7500.0);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_us, 0.0);
}

TEST(RaplMonitorTest, DynamicEnergyNeverNegative) {
  EXPECT_DOUBLE_EQ(RaplMonitor::dynamic_energy_uj(100.0, 100000.0, 0.01), 0.0);
  EXPECT_DOUBLE_EQ(RaplMonitor::dynamic_energy_uj(1000.0, 100000.0, 0.005),
                   500.0);
}

TEST(RaplMonitorTest, ReadEnergyUsesPackageDomain) {
  namespace fs = std::filesystem;
  const fs::path root = fs::temp_directory_path() /
                        ("poirot-rapl-test-" + std::to_string(getpid()));
  fs::create_directories(root / "intel-rapl:0");
  fs::create_directories(root / "intel-rapl:0:1");

  auto write = [](const fs::path &path, const std::string &text) {
    std::ofstream out(path);
    out << text;
  };

  write(root / "intel-rapl:0" / "name", "package-0\n");
  write(root / "intel-rapl:0" / "energy_uj", "1000\n");
  write(root / "intel-rapl:0" / "max_energy_range_uj", "1000000000\n");
  write(root / "intel-rapl:0:1" / "name", "core\n");
  write(root / "intel-rapl:0:1" / "energy_uj", "1000\n");
  write(root / "intel-rapl:0:1" / "max_energy_range_uj", "1000000000\n");

  RaplMonitor monitor(root.string());
  monitor.read_snapshot();
  write(root / "intel-rapl:0" / "energy_uj", "1200\n");
  write(root / "intel-rapl:0:1" / "energy_uj", "1100\n");

  EXPECT_DOUBLE_EQ(monitor.read_energy_uj(), 200.0);
  EXPECT_DOUBLE_EQ(monitor.read_selected_energy_uj(), 100.0);

  fs::remove_all(root);
}

TEST(RaplMonitorTest, PackageEnergyDeltaUsesPackageFields) {
  poirot::utils::EnergySnapshot start;
  start.package_energy_uj = 0.0;
  start.valid = true;
  poirot::utils::EnergySnapshot end;
  end.package_energy_uj = 250.0;
  end.valid = true;
  EXPECT_DOUBLE_EQ(RaplMonitor::package_energy_delta_uj(start, end), 250.0);
}

TEST(DomainCounterTest, WrapsAround) {
  namespace fs = std::filesystem;
  const fs::path path = fs::temp_directory_path() /
                        ("poirot-counter-test-" + std::to_string(getpid()));
  {
    std::ofstream out(path);
    out << "900\n";
  }
  const int fd = open(path.c_str(), O_RDONLY);
  ASSERT_GE(fd, 0);
  poirot::utils::DomainCounter counter;
  counter.fd = fd;
  counter.max_uj = 1000.0;
  EXPECT_DOUBLE_EQ(counter.read(fd), 0.0);
  {
    std::ofstream out(path, std::ios::trunc);
    out << "100\n";
  }
  EXPECT_DOUBLE_EQ(counter.read(fd), 200.0);
  fs::remove(path);
}

TEST(RaplMonitorTest, RegularFileRootIsInvalid) {
  namespace fs = std::filesystem;
  const fs::path path = fs::temp_directory_path() /
                        ("poirot-rapl-file-" + std::to_string(getpid()));
  {
    std::ofstream out(path);
    out << "not a directory\n";
  }
  RaplMonitor monitor(path.string());
  EXPECT_FALSE(monitor.read_snapshot().valid);
  fs::remove(path);
}

TEST(RaplMonitorTest, MeanFrequency) {
  EXPECT_DOUBLE_EQ(RaplMonitor::mean_freq_mhz(3000.0, 0.0), 3000.0);
  EXPECT_DOUBLE_EQ(RaplMonitor::mean_freq_mhz(2000.0, 4000.0), 3000.0);
  EXPECT_DOUBLE_EQ(RaplMonitor::mean_freq_mhz(0.0, 0.0), 0.0);
}

namespace {
class TestableRaplMonitor : public RaplMonitor {
public:
  using RaplMonitor::RaplMonitor;
  poirot::utils::IdleWindow &test_idle_window() { return idle_window(); }
  poirot::utils::RateWindow &test_rate_window() { return rate_window(); }
};
} // namespace

TEST(RaplMonitorTest, CalculateCallEnergySubtractsIdleRate) {
  TestableRaplMonitor monitor("/tmp/poirot-no-such-rapl");
  monitor.test_idle_window().rate_uj_per_us = 0.005;

  poirot::utils::EnergySnapshot start;
  start.time_us = 0;
  start.valid = true;
  poirot::utils::EnergySnapshot end;
  end.energy_uj = 1000.0;
  end.busy_us = 100000.0;
  end.package_busy_us = 100000.0;
  end.time_us = 100000;
  end.valid = true;

  EXPECT_DOUBLE_EQ(monitor.calculate_call_energy_uj(start, end, 50000.0),
                   250.0);
}

TEST(RaplMonitorTest, SnapshotDomainRequiresValidSnapshot) {
  poirot::utils::EnergySnapshot invalid;
  invalid.domain = "core";
  poirot::utils::EnergySnapshot valid;
  valid.valid = true;
  valid.domain = "core";
  EXPECT_EQ(RaplMonitor::snapshot_domain(invalid, valid), "core");
  EXPECT_EQ(RaplMonitor::snapshot_domain(valid, invalid), "core");
  EXPECT_EQ(RaplMonitor::snapshot_domain(invalid, invalid), "");
}

TEST(RaplMonitorTest, SumsMultiplePackages) {
  namespace fs = std::filesystem;
  const fs::path root = fs::temp_directory_path() /
                        ("poirot-multi-socket-" + std::to_string(getpid()));
  fs::remove_all(root);
  auto write = [](const fs::path &path, const std::string &text) {
    std::ofstream out(path);
    out << text;
  };
  for (int package = 0; package < 2; ++package) {
    const fs::path package_dir =
        root / ("intel-rapl:" + std::to_string(package));
    fs::create_directories(package_dir);
    write(package_dir / "name", "package-" + std::to_string(package) + "\n");
    write(package_dir / "energy_uj", "1000\n");
    write(package_dir / "max_energy_range_uj", "1000000000\n");
    for (int sub = 0; sub < 2; ++sub) {
      const fs::path sub_dir = root / ("intel-rapl:" + std::to_string(package) +
                                       ":" + std::to_string(sub));
      fs::create_directories(sub_dir);
      write(sub_dir / "name", sub == 0 ? "core\n" : "uncore\n");
      write(sub_dir / "energy_uj", "1000\n");
      write(sub_dir / "max_energy_range_uj", "1000000000\n");
    }
  }

  RaplMonitor monitor(root.string());
  auto snapshot = monitor.read_snapshot();
  ASSERT_EQ(snapshot.package_count, 2);
  ASSERT_TRUE(snapshot.package_valid);

  write(root / "intel-rapl:0" / "energy_uj", "1200\n");
  write(root / "intel-rapl:1" / "energy_uj", "1300\n");
  write(root / "intel-rapl:0:0" / "energy_uj", "1100\n");
  write(root / "intel-rapl:1:0" / "energy_uj", "1200\n");
  EXPECT_DOUBLE_EQ(monitor.read_energy_uj(), 500.0);
  EXPECT_DOUBLE_EQ(monitor.read_selected_energy_uj(), 300.0);

  fs::remove_all(root);
}

TEST(IdleWindowTest, LearnsWithHighSystemBusyLowProcessCpu) {
  poirot::utils::IdleWindow window;
  window.update(0, 1000.0, 1000.0, 250000, 8, 0.10, 0.0);
  window.update(250000, 1250.0, 2000000.0, 250000, 8, 0.10, 10000.0);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_us, 0.001);
}

TEST(IdleWindowTest, IgnoresHighProcessCpu) {
  poirot::utils::IdleWindow window;
  window.update(0, 1000.0, 1000.0, 250000, 8, 0.10, 0.0);
  window.update(250000, 1250.0, 2000000.0, 250000, 8, 0.10, 100000.0);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_us, 0.0);
}

TEST(DomainCounterTest, AcceptsZeroSample) {
  namespace fs = std::filesystem;
  const fs::path path = fs::temp_directory_path() /
                        ("poirot-counter-zero-" + std::to_string(getpid()));
  {
    std::ofstream out(path);
    out << "0\n";
  }
  const int fd = open(path.c_str(), O_RDONLY);
  ASSERT_GE(fd, 0);
  poirot::utils::DomainCounter counter;
  counter.fd = fd;
  counter.max_uj = 1000.0;
  EXPECT_DOUBLE_EQ(counter.read(fd), 0.0);
  {
    std::ofstream out(path, std::ios::trunc);
    out << "100\n";
  }
  EXPECT_DOUBLE_EQ(counter.read(fd), 100.0);
  fs::remove(path);
}

TEST(RaplMonitorTest, ParsePerCpuStatLine) {
  const std::string line = "cpu3 100 0 50 200 10 0 5 0 7 3";
  EXPECT_DOUBLE_EQ(RaplMonitor::parse_proc_stat_line_busy_us(line, 100),
                   1550000.0);
}

TEST(RaplMonitorTest, SocketAttributionUsesThreadPackage) {
  namespace fs = std::filesystem;
  const fs::path root =
      fs::temp_directory_path() / ("poirot-socket-" + std::to_string(getpid()));
  fs::remove_all(root);
  auto write = [](const fs::path &path, const std::string &text) {
    std::ofstream out(path);
    out << text;
  };
  for (int package = 0; package < 2; ++package) {
    const fs::path package_dir =
        root / ("intel-rapl:" + std::to_string(package));
    fs::create_directories(package_dir);
    write(package_dir / "name", "package-" + std::to_string(package) + "\n");
    write(package_dir / "energy_uj", "1000\n");
    write(package_dir / "max_energy_range_uj", "1000000000\n");
    for (int sub = 0; sub < 2; ++sub) {
      const fs::path sub_dir = root / ("intel-rapl:" + std::to_string(package) +
                                       ":" + std::to_string(sub));
      fs::create_directories(sub_dir);
      write(sub_dir / "name", sub == 0 ? "core\n" : "uncore\n");
      write(sub_dir / "energy_uj", "1000\n");
      write(sub_dir / "max_energy_range_uj", "1000000000\n");
    }
  }
  const long online_cpus = sysconf(_SC_NPROCESSORS_ONLN);
  if (online_cpus <= 0) {
    GTEST_SKIP() << "online CPU count unavailable";
  }
  const fs::path cpu_root = root / "cpus";
  for (long cpu = 0; cpu < online_cpus; ++cpu) {
    const fs::path topology =
        cpu_root / ("cpu" + std::to_string(cpu)) / "topology";
    fs::create_directories(topology);
    write(topology / "physical_package_id", "1\n");
  }

  RaplMonitor monitor(root.string(), cpu_root.string());
  auto snapshot = monitor.read_snapshot();
  ASSERT_EQ(snapshot.socket_id, 1);
  ASSERT_TRUE(snapshot.socket_valid);

  write(root / "intel-rapl:1:0" / "energy_uj", "1200\n");
  write(root / "intel-rapl:0:0" / "energy_uj", "1100\n");
  snapshot = monitor.read_snapshot();
  EXPECT_DOUBLE_EQ(snapshot.socket_energy_uj, 200.0);
  EXPECT_DOUBLE_EQ(snapshot.energy_uj, 300.0);

  fs::remove_all(root);
}

TEST(RaplMonitorTest, EnergyResolutionFlag) {
  EXPECT_TRUE(RaplMonitor::energy_resolution_ok(150.0));
  EXPECT_FALSE(RaplMonitor::energy_resolution_ok(50.0));
}

TEST(RaplMonitorTest, ShortCallPackageDeltaIsNotCached) {
  namespace fs = std::filesystem;
  const fs::path root = fs::temp_directory_path() /
                        ("poirot-package-delta-" + std::to_string(getpid()));
  fs::remove_all(root);
  auto write = [](const fs::path &path, const std::string &text) {
    std::ofstream out(path);
    out << text;
  };
  fs::create_directories(root / "intel-rapl:0");
  fs::create_directories(root / "intel-rapl:0:0");
  write(root / "intel-rapl:0" / "name", "package-0\n");
  write(root / "intel-rapl:0" / "energy_uj", "1000\n");
  write(root / "intel-rapl:0" / "max_energy_range_uj", "1000000000\n");
  write(root / "intel-rapl:0:0" / "name", "core\n");
  write(root / "intel-rapl:0:0" / "energy_uj", "1000\n");
  write(root / "intel-rapl:0:0" / "max_energy_range_uj", "1000000000\n");

  RaplMonitor monitor(root.string());
  monitor.read_snapshot();
  write(root / "intel-rapl:0" / "energy_uj", "1100\n");
  auto snapshot = monitor.read_snapshot();
  EXPECT_DOUBLE_EQ(snapshot.package_energy_uj, 100.0);

  fs::remove_all(root);
}

TEST(RateWindowTest, WaitsForMinimumEnergy) {
  poirot::utils::RateWindow window;
  window.update(0, 1000.0, 1000.0, 250000);
  window.update(250000, 1050.0, 3000.0, 250000, 0.0, 100.0);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_busy_us, 0.0);
  window.update(500000, 1150.0, 5000.0, 250000, 0.0, 100.0);
  EXPECT_DOUBLE_EQ(window.rate_uj_per_busy_us, 150.0 / 4000.0);
}

TEST(RaplMonitorTest, EnergyScopeUsesPackageBusy) {
  poirot::utils::EnergySnapshot start;
  start.valid = true;
  poirot::utils::EnergySnapshot end;
  end.energy_uj = 1000.0;
  end.busy_us = 50000.0;
  end.package_busy_us = 200000.0;
  end.valid = true;

  RaplMonitor package_monitor("/tmp/poirot-no-rapl", "/tmp/no-cpus", "package");
  EXPECT_DOUBLE_EQ(
      package_monitor.calculate_call_energy_uj(start, end, 50000.0), 250.0);

  RaplMonitor thread_monitor("/tmp/poirot-no-rapl", "/tmp/no-cpus", "thread");
  EXPECT_DOUBLE_EQ(thread_monitor.calculate_call_energy_uj(start, end, 50000.0),
                   1000.0);
}

TEST(RaplMonitorTest, RateWindowUsesPackageBusyScope) {
  namespace fs = std::filesystem;
  const std::string suffix = std::to_string(getpid());
  const fs::path root =
      fs::temp_directory_path() / ("poirot-rate-scope-" + suffix);
  const fs::path stat_path =
      fs::temp_directory_path() / ("poirot-stat-" + suffix);
  fs::remove_all(root);
  fs::create_directories(root / "intel-rapl:0" / "intel-rapl:0:0");

  auto write = [](const fs::path &path, const std::string &text) {
    std::ofstream out(path);
    out << text;
  };
  write(root / "intel-rapl:0" / "name", "package-0\n");
  write(root / "intel-rapl:0" / "energy_uj", "1000\n");
  write(root / "intel-rapl:0" / "max_energy_range_uj", "1000000000\n");
  write(root / "intel-rapl:0" / "intel-rapl:0:0" / "name", "core\n");
  write(root / "intel-rapl:0" / "intel-rapl:0:0" / "energy_uj", "1000\n");
  write(root / "intel-rapl:0" / "intel-rapl:0:0" / "max_energy_range_uj",
        "1000000000\n");

  const long cpu_count = std::max(1L, sysconf(_SC_NPROCESSORS_ONLN));
  auto write_stat = [&](long package_busy_jiffies, long cpu_busy_jiffies) {
    std::ostringstream out;
    out << "cpu " << package_busy_jiffies << " 0 0 1000 0 0 0 0 0 0\n";
    for (long cpu = 0; cpu < cpu_count; ++cpu) {
      out << "cpu" << cpu << " " << cpu_busy_jiffies
          << " 0 0 1000 0 0 0 0 0 0\n";
    }
    write(stat_path, out.str());
  };
  write_stat(0, 0);

  TestableRaplMonitor monitor(root.string(), "/sys/devices/system/cpu",
                              "package", stat_path.string());
  monitor.read_snapshot();

  // Keep the process busy so the idle window does not learn a rate, and
  // let the 250 ms rate window elapse.
  const auto spin_start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - spin_start <
         std::chrono::milliseconds(260)) {
  }

  write(root / "intel-rapl:0" / "energy_uj", "1500\n");
  write(root / "intel-rapl:0" / "intel-rapl:0:0" / "energy_uj", "1500\n");
  // 100 package jiffies = 1,000,000 us; 10 CPU jiffies = 100,000 us.
  write_stat(100, 10);
  monitor.read_snapshot();

  // 500 uJ / 1,000,000 us = 0.0005. The single-CPU denominator would
  // produce 0.005.
  EXPECT_NEAR(monitor.test_rate_window().rate_uj_per_busy_us, 0.0005, 1e-9);

  fs::remove_all(root);
  fs::remove(stat_path);
}
