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

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>

#include "poirot/utils/thread_metrics.hpp"

namespace {

int64_t status_vm_rss_kb() {
  std::ifstream file("/proc/self/status");
  std::string line;
  while (std::getline(file, line)) {
    if (line.compare(0, 6, "VmRSS:") == 0) {
      std::istringstream iss(line.substr(6));
      int64_t value = 0;
      iss >> value;
      return value;
    }
  }
  return -1;
}

int64_t status_threads() {
  std::ifstream file("/proc/self/status");
  std::string line;
  while (std::getline(file, line)) {
    if (line.compare(0, 8, "Threads:") == 0) {
      std::istringstream iss(line.substr(8));
      int64_t value = 0;
      iss >> value;
      return value;
    }
  }
  return -1;
}

} // namespace

TEST(ThreadMetricsTest, ThreadCountMatchesProcStatus) {
  poirot::utils::ThreadMetrics metrics;
  const int64_t status = status_threads();
  ASSERT_GT(status, 0);
  EXPECT_EQ(metrics.read_num_threads(), status);
}

TEST(ThreadMetricsTest, MemoryMatchesProcStatus) {
  poirot::utils::ThreadMetrics metrics;
  const int64_t status_kb = status_vm_rss_kb();
  ASSERT_GT(status_kb, 0);
  EXPECT_NEAR(metrics.read_memory_kb(), status_kb, 256);
}

TEST(ThreadMetricsTest, CombinedStatusMatchesIndividualReads) {
  poirot::utils::ThreadMetrics metrics;
  const auto status = metrics.read_thread_status();
  EXPECT_NEAR(status.mem_kb, metrics.read_memory_kb(), 256);
  EXPECT_GE(status.ctx_switches, 0);
}

TEST(ThreadMetricsTest, CombinedStatusCpuMatchesClock) {
  poirot::utils::ThreadMetrics metrics;
  const auto status = metrics.read_thread_status();
  const int64_t clock_us = metrics.read_cpu_time_us();
  EXPECT_NEAR(status.cpu_time_us, clock_us, 5000);
}

TEST(ThreadMetricsTest, CpuTimeAdvancesDuringBusyWork) {
  poirot::utils::ThreadMetrics metrics;
  const int64_t before = metrics.read_cpu_time_us();
  volatile double sink = 0.0;
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
             .count() < 0.02) {
    for (int i = 0; i < 1000; ++i) {
      sink += static_cast<double>(i) * 0.001;
    }
  }
  const int64_t after = metrics.read_cpu_time_us();
  EXPECT_GT(after, before);
  (void)sink;
}

TEST(ThreadMetricsTest, ContextSwitchesAreNonNegative) {
  poirot::utils::ThreadMetrics metrics;
  const int64_t before = metrics.read_context_switches();
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  const int64_t after = metrics.read_context_switches();
  EXPECT_GE(before, 0);
  EXPECT_GE(after, before);
}

TEST(ThreadMetricsTest, IoCountersAreNonNegative) {
  poirot::utils::ThreadMetrics metrics;
  const auto io = metrics.read_io_bytes();
  EXPECT_GE(io.read_bytes, 0);
  EXPECT_GE(io.write_bytes, 0);
}

TEST(ThreadMetricsTest, ParsesScalingFrequency) {
  EXPECT_DOUBLE_EQ(
      poirot::utils::ThreadMetrics::parse_scaling_freq_khz("3200000\n"),
      3200.0);
  EXPECT_DOUBLE_EQ(poirot::utils::ThreadMetrics::parse_scaling_freq_khz("bad"),
                   0.0);
}

TEST(ThreadMetricsTest, CpuContextIsSafeWhenUnavailable) {
  poirot::utils::ThreadMetrics metrics;
  auto context = metrics.read_cpu_context();
  EXPECT_GE(context.cpu_id, -1);
  EXPECT_GE(context.freq_mhz, 0.0);
}

TEST(ThreadMetricsTest, FrequencyCacheRecordsHits) {
  poirot::utils::ThreadMetrics metrics;
  const int cpu = metrics.read_cpu_id();
  if (cpu < 0) {
    GTEST_SKIP() << "sched_getcpu unavailable";
  }
  metrics.read_cpu_freq_mhz(cpu);
  const auto before = metrics.frequency_cache_hits();
  metrics.read_cpu_freq_mhz(cpu);
  EXPECT_GT(metrics.frequency_cache_hits(), before);
}

TEST(ThreadMetricsTest, ForkReopensCachedMemoryDescriptor) {
  poirot::utils::ThreadMetrics metrics;
  ASSERT_GT(metrics.read_memory_kb(), 0);
  const pid_t pid = fork();
  if (pid == 0) {
    _exit(metrics.read_memory_kb() > 0 ? 0 : 1);
  }
  ASSERT_GE(pid, 0);
  int status = 0;
  ASSERT_EQ(waitpid(pid, &status, 0), pid);
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
}

TEST(ThreadMetricsTest, MetricValueCachesHitWithinTtl) {
  setenv("POIROT_METRIC_CACHE_US", "1000000", 1);
  poirot::utils::ThreadMetrics metrics;
  const int64_t mem1 = metrics.read_memory_kb();
  const uint64_t mem_hits = metrics.memory_cache_hits();
  const int64_t mem2 = metrics.read_memory_kb();
  EXPECT_EQ(mem1, mem2);
  EXPECT_GT(metrics.memory_cache_hits(), mem_hits);

  const auto io1 = metrics.read_io_bytes();
  const uint64_t io_hits = metrics.io_cache_hits();
  const auto io2 = metrics.read_io_bytes();
  EXPECT_EQ(io1.read_bytes, io2.read_bytes);
  EXPECT_GT(metrics.io_cache_hits(), io_hits);
  unsetenv("POIROT_METRIC_CACHE_US");
}
