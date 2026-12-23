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

#include "poirot/poirot.hpp"
#include "rclcpp/rclcpp.hpp"

TEST(PoirotSingletonTest, ResetAllowsRecreation) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  auto &first = poirot::Poirot::get_instance();
  EXPECT_EQ(&first, &poirot::Poirot::get_instance());
  poirot::Poirot::reset_instance();
  auto &second = poirot::Poirot::get_instance();
  EXPECT_EQ(&second, &poirot::Poirot::get_instance());
  poirot::Poirot::reset_instance();
  rclcpp::shutdown();
}
