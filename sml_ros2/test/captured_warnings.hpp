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

#ifndef CAPTURED_WARNINGS_HPP_
#define CAPTURED_WARNINGS_HPP_

#include <rcutils/logging.h>

#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

namespace test_support
{
inline std::vector<std::string> g_warnings;

inline void capture_warnings(
  rcutils_log_location_t const *, int severity, char const *, rcutils_time_point_value_t,
  char const * format, va_list * args)
{
  if (severity != RCUTILS_LOG_SEVERITY_WARN) {
    return;
  }
  auto buffer = std::vector<char>(1024);
  vsnprintf(buffer.data(), buffer.size(), format, *args);
  g_warnings.push_back(buffer.data());
}

// Collects the warnings logged while it exists
class CapturedWarnings
{
public:
  CapturedWarnings()
  {
    g_warnings.clear();
    rcutils_logging_set_output_handler(capture_warnings);
  }
  ~CapturedWarnings() { rcutils_logging_set_output_handler(previous_); }

  std::vector<std::string> const & get() const { return g_warnings; }

private:
  rcutils_logging_output_handler_t previous_ = rcutils_logging_get_output_handler();
};
}  // namespace test_support

#endif  // CAPTURED_WARNINGS_HPP_
