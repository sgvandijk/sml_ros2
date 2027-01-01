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

#include "rclcpp/client.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/timer.hpp"
#include "sml_ros2/detail/server_wait.hpp"
#include "sml_ros2/detail/timers.hpp"
#include "sml_ros2/events.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/machine.hpp"

namespace sml_ros2
{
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
}  // namespace detail

// Says what a ServiceTrigger sends for each outcome. Each mapper returns what
// the mappers of inputs return: an event, std::optional<Event>,
// std::variant<Events...> or nothing. An event can take the place of a mapper
// that always returns it. By default:
// - a response sends ServiceResponse<Service>{response};
// - a failure sends ServiceFailed<Service>{reason}.
template <
  class Service, class OnResponse = detail::DefaultServiceResponse<Service>,
  class OnFailed = detail::SendAsIs>
struct ServiceEvents
{
  // `f(Response const &)`, or an event
  template <class F>
  ServiceEvents<Service, detail::MapperFor<F, typename Service::Response const &>, OnFailed>
  on_response(F f) const
  {
    return {detail::to_mapper<typename Service::Response const &>(std::move(f)), map_failure};
  }

  // `f(ServiceFailed<Service> const &)`, or an event
  template <class F>
  ServiceEvents<Service, OnResponse, detail::MapperFor<F, ServiceFailed<Service> const &>>
  on_failed(F f) const
  {
    return {map_response, detail::to_mapper<ServiceFailed<Service> const &>(std::move(f))};
  }

  OnResponse map_response;
  OnFailed map_failure;
};

// A service client whose every outcome becomes an event. Output
// implementations call it from table actions; the machine learns how the
// call went from the event that follows. Failures are also logged as
// warnings.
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
    auto const ref = detail::MachineAccess::ref(machine);
    core->on_response = [ref, map = std::move(events.map_response)](Response const & r) {
      ref.use([&](Machine & m) { detail::map_and_dispatch(m, map, r); });
    };
    core->on_failure = [ref, map = std::move(events.map_failure), logger = node.get_logger(),
                        name](ServiceFailureReason reason) {
      ref.use([&](Machine & m) {
        RCLCPP_WARN(logger, "Service %s %s", name.c_str(), to_string(reason));
        detail::map_and_dispatch(m, map, ServiceFailed<Service>{reason});
      });
    };
    core->when_running = [ref](std::function<void()> fn) {
      ref.use([&fn](Machine & m) { detail::MachineAccess::when_running(m, std::move(fn)); });
    };
    detail::MachineAccess::on_reset(machine, [weak = std::weak_ptr{core}] {
      if (auto const self = weak.lock()) {
        self->cancel();
      }
    });
    detail::MachineAccess::own(machine, core);
    core_ = core;
  }

  // Lets later calls wait this long for a server to appear. By default they
  // don't wait.
  void set_server_timeout(std::chrono::duration<double> timeout)
  {
    if (auto const core = core_.lock()) {
      auto const lock = std::lock_guard{core->mutex};
      core->server_timeout = timeout;
    }
  }

  // Sends the request, replacing any call still in flight. Without a server
  // ready, it fails as Unavailable, see set_server_timeout(). With a timeout,
  // it fails as TimedOut if no response arrives in time. Waiting for the
  // server counts towards that.
  void call(Request request, std::optional<std::chrono::duration<double>> timeout = std::nullopt)
  {
    if (auto const core = core_.lock()) {
      core->call(std::move(request), timeout);
    }
  }

  // Drops the call in flight, if any, without sending an event
  void cancel()
  {
    if (auto const core = core_.lock()) {
      core->cancel();
    }
  }

  // Whether a server is ready to take a call
  bool is_ready() const
  {
    auto const core = core_.lock();
    return core && core->client->service_is_ready();
  }

private:
  // Its callbacks hold it weakly: the machine owns it, and may be destroyed
  // while the executor runs one of them
  struct Core : std::enable_shared_from_this<Core>
  {
    template <class Node>
    Core(Node & node, rclcpp::CallbackGroup::SharedPtr group) : timers{node, std::move(group)}
    {
    }

    void call(Request request, std::optional<std::chrono::duration<double>> timeout)
    {
      auto const lock = std::lock_guard{mutex};
      forget_current();
      auto const id = generation;
      auto const weak = this->weak_from_this();
      if (timeout) {
        timer = timers.after(*timeout, [weak, id] {
          if (auto const self = weak.lock()) {
            self->time_out(id);
          }
        });
      }
      if (client->service_is_ready()) {
        send(id, std::move(request));
        return;
      }
      // Fails from the executor, as the caller is a table action, which must
      // not process events itself
      wait_for_server.start(
        timers, server_timeout,
        [weak, id, request = std::move(request)] {
          if (auto const self = weak.lock()) {
            self->send_once_ready(id, request);
          }
        },
        [weak, id] {
          if (auto const self = weak.lock()) {
            self->fail(id, ServiceFailureReason::Unavailable);
          }
        });
    }

    void send_once_ready(std::uint64_t id, Request const & request)
    {
      auto const lock = std::lock_guard{mutex};
      if (id == generation && client->service_is_ready()) {
        wait_for_server.stop();
        send(id, request);
      }
    }

    // The caller holds the mutex
    void send(std::uint64_t id, Request request)
    {
      pending_request = client
                          ->async_send_request(
                            std::make_shared<Request>(std::move(request)),
                            [weak = this->weak_from_this(),
                             id](typename rclcpp::Client<Service>::SharedFuture future) {
                              if (auto const self = weak.lock()) {
                                self->respond(id, future.get());
                              }
                            })
                          .request_id;
    }

    void time_out(std::uint64_t id)
    {
      auto const was_sent = [this] {
        auto const lock = std::lock_guard{mutex};
        return pending_request.has_value();
      }();
      fail(id, was_sent ? ServiceFailureReason::TimedOut : ServiceFailureReason::Unavailable);
    }

    void cancel()
    {
      auto const lock = std::lock_guard{mutex};
      forget_current();
    }

    void respond(std::uint64_t id, std::shared_ptr<Response const> response)
    {
      conclude(id, [this, response = std::move(response)] { on_response(*response); });
    }

    void fail(std::uint64_t id, ServiceFailureReason reason)
    {
      conclude(id, [this, reason] { on_failure(reason); });
    }

    // Ends call `id` and sends its outcome, if it is still the call in flight.
    // A paused machine gets the outcome once it runs again, unless a new call
    // or cancel() has made it irrelevant by then.
    void conclude(std::uint64_t id, std::function<void()> send_outcome)
    {
      auto ended = std::uint64_t{};
      {
        auto const lock = std::lock_guard{mutex};
        if (id != generation) {
          return;
        }
        forget_current();
        ended = generation;
      }
      when_running([weak = this->weak_from_this(), ended, send = std::move(send_outcome)] {
        if (auto const self = weak.lock(); self && self->is_current(ended)) {
          send();
        }
      });
    }

    bool is_current(std::uint64_t id)
    {
      auto const lock = std::lock_guard{mutex};
      return id == generation;
    }

    // Makes every outstanding callback of the current call stale
    void forget_current()
    {
      ++generation;
      if (pending_request) {
        client->remove_pending_request(*pending_request);
        pending_request.reset();
      }
      wait_for_server.stop();
      if (timer) {
        timer->cancel();
      }
    }

    detail::Timers timers;
    typename rclcpp::Client<Service>::SharedPtr client;
    std::function<void(Response const &)> on_response;
    std::function<void(ServiceFailureReason)> on_failure;
    std::function<void(std::function<void()>)> when_running;

    std::mutex mutex;
    std::uint64_t generation = 0;
    std::chrono::duration<double> server_timeout{0};
    detail::ServerWait wait_for_server;
    std::optional<std::int64_t> pending_request;
    rclcpp::TimerBase::SharedPtr timer;
  };

  std::weak_ptr<Core> core_;
};
}  // namespace sml_ros2

#endif  // SML_ROS2__SERVICE_TRIGGER_HPP_
