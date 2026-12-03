// Copyright 2026 Team Hector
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

#ifndef CM_TEST_SUITE__SUITE_HPP_
#define CM_TEST_SUITE__SUITE_HPP_

#include <string>

#include "cm_test_suite/cm_under_test.hpp"

/// Registers the acceptance, fuzz and replay tests for one controller manager with gtest.
/// Call it after rclcpp::init and before RUN_ALL_TESTS. Environment variables are listed in the
/// README.
namespace cm_test_suite
{
void register_suite(const std::string & name, const Capabilities & capabilities, CmFactory factory);

}  // namespace cm_test_suite

#endif  // CM_TEST_SUITE__SUITE_HPP_
