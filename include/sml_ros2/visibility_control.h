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

#ifndef SML_ROS2__VISIBILITY_CONTROL_H_
#define SML_ROS2__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
#ifdef __GNUC__
#define SML_ROS2_EXPORT __attribute__((dllexport))
#define SML_ROS2_IMPORT __attribute__((dllimport))
#else
#define SML_ROS2_EXPORT __declspec(dllexport)
#define SML_ROS2_IMPORT __declspec(dllimport)
#endif
#ifdef SML_ROS2_BUILDING_LIBRARY
#define SML_ROS2_PUBLIC SML_ROS2_EXPORT
#else
#define SML_ROS2_PUBLIC SML_ROS2_IMPORT
#endif
#define SML_ROS2_PUBLIC_TYPE SML_ROS2_PUBLIC
#define SML_ROS2_LOCAL
#else
#define SML_ROS2_EXPORT __attribute__((visibility("default")))
#define SML_ROS2_IMPORT
#if __GNUC__ >= 4
#define SML_ROS2_PUBLIC __attribute__((visibility("default")))
#define SML_ROS2_LOCAL __attribute__((visibility("hidden")))
#else
#define SML_ROS2_PUBLIC
#define SML_ROS2_LOCAL
#endif
#define SML_ROS2_PUBLIC_TYPE
#endif

#endif  // SML_ROS2__VISIBILITY_CONTROL_H_
