// Copyright 2026 JetRover contributors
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

#ifndef NAV2_UTIL__LIFECYCLE_SHUTDOWN_HPP_
#define NAV2_UTIL__LIFECYCLE_SHUTDOWN_HPP_

#include <atomic>
#include <mutex>
#include <shared_mutex>

namespace nav2_util
{

// Shared via Context::get_sub_context. The ROS context is still valid while
// pre-shutdown callbacks run, and their order is not guaranteed on Humble.
struct LifecycleShutdown
{
  // Managers can transition different nodes concurrently. A node must not run its
  // cleanup while its activation is still returning to the inactive state.
  std::shared_mutex transitions;
  std::atomic_bool started{false};

  void begin()
  {
    // First signal cancellation so a costmap waiting for TF can return. Then wait
    // for pending lifecycle service responses before inspecting the nodes' states.
    started = true;
    std::unique_lock<std::shared_mutex> lock(transitions);
  }
};

}  // namespace nav2_util

#endif  // NAV2_UTIL__LIFECYCLE_SHUTDOWN_HPP_
