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

#ifndef SML_ROS2__CALL_HPP_
#define SML_ROS2__CALL_HPP_

#include <algorithm>
#include <string>
#include <type_traits>

#include "sml_ros2/detail/sml_types.hpp"

namespace sml_ros2
{
namespace detail
{
template <class T, class Function>
T class_of(Function T::*);
}  // namespace detail

// Calls a method of one of the machine's dependencies; see `call`
template <auto Method, auto... Args>
struct Call
{
  using Object = decltype(detail::class_of(Method));
  static_assert(
    std::is_invocable_v<decltype(Method), Object &, decltype(Args)...>,
    "`call` needs a value for every parameter of the method, of the right type");

  auto operator()(Object & object) const { return (object.*Method)(Args...); }
};

// A guard or action that calls a method of one of the machine's dependencies,
// such as an output, with fixed arguments:
//
//   state<Idle> + event<Go> [call<&Battery::is_ok>] / call<&Outputs::drive, Gear::First>
//
// Diagrams and logs show it as `Battery::is_ok` and `drive(First)`: methods of
// an abstract class, which is an interface to the outside, go without its name.
template <auto Method, auto... Args>
inline constexpr auto call = Call<Method, Args...>{};

namespace detail
{
template <auto Value>
struct ValueTag
{
};

// A constant as written in the code, without qualifiers
template <auto Value>
std::string value_name()
{
  auto const tag = type_name<ValueTag<Value>>();
  auto const begin = tag.find('<') + 1;
  return tag.substr(begin, tag.rfind('>') - begin);
}

template <auto Method, auto... Args>
struct TypeName<Call<Method, Args...>>
{
  static std::string get()
  {
    // Compilers write `&navigate`, or `(& navigate)`
    auto name = value_name<Method>();
    auto const is_decoration = [](char c) { return c == '&' || c == '(' || c == ')' || c == ' '; };
    name.erase(std::remove_if(name.begin(), name.end(), is_decoration), name.end());
    using Object = typename Call<Method, Args...>::Object;
    if (!std::is_abstract_v<Object>) {
      name = type_name<Object>() + "::" + name;
    }

    auto args = std::string{};
    ((args += (args.empty() ? "" : ", ") + value_name<Args>()), ...);
    return args.empty() ? name : name + "(" + args + ")";
  }
};
}  // namespace detail
}  // namespace sml_ros2

#endif  // SML_ROS2__CALL_HPP_
