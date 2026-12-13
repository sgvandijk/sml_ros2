// Copyright 2026 Sander van Dijk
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

#include <string>
#include <vector>

#include "boost/sml.hpp"
#include "rclcpp/logger.hpp"
#include "rcutils/logging.h"
#include "sml_ros2/logger.hpp"

namespace
{
namespace msgs
{
struct Pose
{
};
}  // namespace msgs

template <class Msg>
struct Received
{
};

struct Idle
{
};
struct Moving
{
};

struct Fsm
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    // clang-format off
    return boost::sml::make_transition_table(
      *state<Idle> + event<Received<msgs::Pose>> = state<Moving>
    );
    // clang-format on
  }
};

struct LogLine
{
  int severity;
  std::string message;
};

std::vector<LogLine> g_lines;

void capture(
  rcutils_log_location_t const *, int severity, char const *, rcutils_time_point_value_t,
  char const * format, va_list * args)
{
  auto buffer = std::vector<char>(1024);
  vsnprintf(buffer.data(), buffer.size(), format, *args);
  g_lines.push_back(LogLine{severity, buffer.data()});
}

class RclcppLoggerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_EQ(rcutils_logging_initialize(), RCUTILS_RET_OK);
    rcutils_logging_set_output_handler(capture);
    ASSERT_EQ(
      rcutils_logging_set_logger_level("sml_test", RCUTILS_LOG_SEVERITY_DEBUG), RCUTILS_RET_OK);
    g_lines.clear();
  }

  void TearDown() override
  {
    rcutils_logging_set_output_handler(rcutils_logging_console_output_handler);
  }

  sml_ros2::RclcppLogger logger_{rclcpp::get_logger("sml_test")};
};

TEST_F(RclcppLoggerTest, LogsTransitionAtInfoWithUnqualifiedNames)
{
  auto sm = boost::sml::sm<Fsm, boost::sml::logger<sml_ros2::RclcppLogger>>{logger_};

  sm.process_event(Received<msgs::Pose>{});

  ASSERT_FALSE(g_lines.empty());
  EXPECT_EQ(g_lines.back().severity, RCUTILS_LOG_SEVERITY_INFO);
  EXPECT_EQ(g_lines.back().message, "[Fsm][transition] Idle -> Moving");
}

TEST_F(RclcppLoggerTest, KeepsTemplateArgumentsInEventNames)
{
  auto sm = boost::sml::sm<Fsm, boost::sml::logger<sml_ros2::RclcppLogger>>{logger_};
  g_lines.clear();

  sm.process_event(Received<msgs::Pose>{});

  ASSERT_FALSE(g_lines.empty());
  EXPECT_EQ(g_lines.front().severity, RCUTILS_LOG_SEVERITY_DEBUG);
  EXPECT_EQ(g_lines.front().message, "[Fsm][process_event] Received<Pose>");
}
}  // namespace
