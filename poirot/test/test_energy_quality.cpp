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

#include "poirot/utils/rapl_monitor.hpp"

using poirot::utils::RaplMonitor;

TEST(EnergyQualityTest, FlagsShortAndNested) {
  auto flags = RaplMonitor::quality_flags(1000.0, 1000.0, true, 3, 3, "core");
  EXPECT_TRUE(flags & poirot::utils::QUALITY_SHORT_INTERVAL);
  EXPECT_TRUE(flags & poirot::utils::QUALITY_NESTED);
}

TEST(EnergyQualityTest, FlagsFrequencyChangeAndFallback) {
  auto flags = RaplMonitor::quality_flags(50000.0, 50000.0, false, 3, 7,
                                          "package");
  EXPECT_TRUE(flags & poirot::utils::QUALITY_FREQ_CHANGED);
  EXPECT_TRUE(flags & poirot::utils::QUALITY_DOMAIN_FALLBACK);
}

TEST(EnergyQualityTest, CleanCallHasNoFlags) {
  EXPECT_EQ(RaplMonitor::quality_flags(50000.0, 50000.0, false, 3, 3, "core"),
            0);
}

TEST(EnergyQualityTest, ComputesCycles) {
  EXPECT_DOUBLE_EQ(RaplMonitor::cpu_cycles(1000.0, 3000.0), 3000000.0);
}

TEST(EnergyQualityTest, FlagsUncalibratedIdle) {
  auto flags = RaplMonitor::quality_flags(50000.0, 50000.0, false, 3, 3,
                                          "core", 1, false);
  EXPECT_TRUE(flags & poirot::utils::QUALITY_IDLE_NOT_CALIBRATED);
}

TEST(EnergyQualityTest, FlagsOverlapAndMultiProcess) {
  auto flags = RaplMonitor::quality_flags(50000.0, 50000.0, false, 3, 3,
                                          "core", 1, true, true, 100000.0);
  EXPECT_TRUE(flags & poirot::utils::QUALITY_OVERLAP);
  EXPECT_TRUE(flags & poirot::utils::QUALITY_MULTI_PROCESS);
}

TEST(EnergyQualityTest, GpuWindowFlag) {
  EXPECT_EQ(RaplMonitor::gpu_window_flags(1000.0, 2000.0), 1);
  EXPECT_EQ(RaplMonitor::gpu_window_flags(2000.0, 1000.0), 0);
  EXPECT_EQ(RaplMonitor::gpu_window_flags(0.0, 1000.0), 0);
}
