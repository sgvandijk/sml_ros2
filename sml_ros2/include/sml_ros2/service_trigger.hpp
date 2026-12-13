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

#ifndef SML_ROS2__SERVICE_TRIGGER_HPP_
#define SML_ROS2__SERVICE_TRIGGER_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <variant>

#include "rclcpp/client.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/timer.hpp"
#include "sml_ros2/detail/one_shot_timers.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/machine.hpp"

namespace sml_ros2
{
enum class ServiceFailure
{
  Unavailable,
  TimedOut,
};

namespace detail
{
template <class Service>
struct DefaultServiceResponse
{
  ServiceResponse<Service> operator()(typename Service::Response const & response) const
  {
    return ServiceResponse<Service>{response};
  }
};

template <class Service>
struct DefaultServiceFailure
{
  std::variant<ServiceUnavailable<Service>, ServiceTimedOut<Service>> operator()(
    ServiceFailure failure) const
  {
    if (failure == ServiceFailure::Unavailable) {
      return ServiceUnavailable<Service>{};
    }
    return ServiceTimedOut<Service>{};
  }
};
}  // namespace detail

// Says what a ServiceTrigger sends for each outcome. Each mapper returns what
// the mappers of inputs return: an event, std::optional<Event>,
// std::variant<Events...> or nothing. By default:
// - a response sends ServiceResponse<Service>{response};
// - a failure sends ServiceUnavailable<Service> or ServiceTimedOut<Service>.
template <
  class Service, class OnResponse = detail::DefaultServiceResponse<Service>,
  class OnFailed = detail::DefaultServiceFailure<Service>>
struct ServiceEvents
{
  // `f(Response const &)`
  template <class F>
  ServiceEvents<Service, F, OnFailed> on_response(F f) const
  {
    return {std::move(f), map_failure};
  }

  // `f(ServiceFailure)`
  template <class F>
  ServiceEvents<Service, OnResponse, F> on_failed(F f) const
  {
    return {map_response, std::move(f)};
  }

  OnResponse map_response;
  OnFailed map_failure;
};

// A service client whose every outcome becomes an event. Port
// implementations call it from table actions; the machine learns how the
// call went from the event that follows.
//
// Only the call in flight produces an event: a new call or cancel() makes the
// response of an earlier call irrelevant, and it is dropped.
//
// The machine owns the client. A trigger used after its machine is gone does
// nothing.
template <class Service>
class ServiceTrigger
{
public:
  using Request = typename Service::Request;
  using Response = typename Service::Response;

  template <class Machine, class Node, class Events = ServiceEvents<Service>>
  ServiceTrigger(Machine & machine, Node & node, std::string const & name, Events events = {})
  {
    auto const core = std::make_shared<Core>(node, machine.callback_group());
    core->client =
      node.template create_client<Service>(name, rclcpp::ServicesQoS(), machine.callback_group());
    core->on_response = [&machine, map = std::move(events.map_response)](Response const & r) {
      detail::map_and_dispatch(machine, map, r);
    };
    core->on_failure = [&machine, map = std::move(events.map_failure)](ServiceFailure failure) {
      detail::map_and_dispatch(machine, map, failure);
    };
    detail::MachineAccess::own(machine, core);
    core_ = core;
  }

  // Sends the request, replacing any call still in flight. Without a server
  // ready, the failure is Unavailable. With a timeout, the failure is TimedOut
  // if no response arrives in time.
  void call(Request request, std::optional<std::chrono::nanoseconds> timeout = std::nullopt)
  {
    if (auto const core = core_.lock()) {
      core->call(std::move(request), timeout);
    }
  }

  // Drops the call in flight, if any, without sending an event
  void cancel()
  {
    if (auto const core = core_.lock()) {
      auto const lock = std::lock_guard{core->mutex};
      core->forget_current();
    }
  }

  // Whether a server is ready to take a call
  bool is_ready() const
  {
    auto const core = core_.lock();
    return core && core->client->service_is_ready();
  }

private:
  struct Core
  {
    template <class Node>
    Core(Node & node, rclcpp::CallbackGroup::SharedPtr group) : timers{node, std::move(group)}
    {
    }

    void call(Request request, std::optional<std::chrono::nanoseconds> timeout)
    {
      auto const lock = std::lock_guard{mutex};
      forget_current();
      auto const id = generation;
      // Sent from the executor, as the caller is a table action, which must
      // not process events itself
      if (!client->service_is_ready()) {
        timer = timers.soon([this, id] { fail(id, ServiceFailure::Unavailable); });
        return;
      }
      pending_request = client
                          ->async_send_request(
                            std::make_shared<Request>(std::move(request)),
                            [this, id](typename rclcpp::Client<Service>::SharedFuture future) {
                              respond(id, *future.get());
                            })
                          .request_id;
      if (timeout) {
        timer = timers.after(*timeout, [this, id] { fail(id, ServiceFailure::TimedOut); });
      }
    }

    void respond(std::uint64_t id, Response const & response)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
        forget_current();
      }
      on_response(response);
    }

    void fail(std::uint64_t id, ServiceFailure failure)
    {
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
        forget_current();
      }
      on_failure(failure);
    }

    // Makes every outstanding callback of the current call stale
    void forget_current()
    {
      ++generation;
      if (pending_request) {
        client->remove_pending_request(*pending_request);
        pending_request.reset();
      }
      if (timer) {
        timer->cancel();
      }
    }

    detail::OneShotTimers timers;
    typename rclcpp::Client<Service>::SharedPtr client;
    std::function<void(Response const &)> on_response;
    std::function<void(ServiceFailure)> on_failure;

    std::mutex mutex;
    std::uint64_t generation = 0;
    std::optional<std::int64_t> pending_request;
    rclcpp::TimerBase::SharedPtr timer;
  };

  std::weak_ptr<Core> core_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__SERVICE_TRIGGER_HPP_
