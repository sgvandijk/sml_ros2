# sml_ros2

Lightweight C++ state machines for ROS 2: define your node's states and transitions in a few
readable lines, and sml_ros2 connects them to topics, services and actions.

![The patrol example: a state machine in a node that offers an action, listens to a topic, and calls an action and a service](doc/overview.svg)

Built on [Boost.SML](https://github.com/boost-ext/sml).

## Features

- **Inputs become events.** Bind a subscription, a service or a timer to a machine, with a small
  mapper that turns each message or request into an event.
- **Side effects go through ports.** Table actions call an interface you define in the robot's own
  terms. The node implements it with publishers and clients; tests implement it with a fake.
- **Service and action calls report back as events.** A trigger sends a request or goal and turns
  every outcome into an event: success, failure, timeout, feedback. Late results of a replaced call
  are dropped.
- **Actions can be offered too.** An action server turns goals and cancel requests into events and
  accepts them only if the table handles them.
- **State hooks.** Run node code on entering or leaving a state, periodically while in it, or send a
  timeout event after a while in it.
- **Introspection.** The machine publishes its active states, serves its transition table as a
  PlantUML diagram, and logs every transition through rclcpp.
- **Safe by construction.** Everything a machine creates runs in one mutually exclusive callback
  group, and the machine owns those entities, so their callbacks cannot outlive it.
- **Composite states and parallel regions** are supported throughout: hooks, status and diagrams.
- **Test helpers.** Run scenarios against a table with `expect_transitions`, and test a node's
  wiring against fake action servers and services.

The repository holds four packages:

| Package | What it holds |
| --- | --- |
| `sml_ros2` | The header-only library |
| `sml_ros2_interfaces` | The status message and describe service |
| `sml_ros2_examples` | Seven example nodes; see [its README](sml_ros2_examples/README.md) |
| `boost_sml_vendor` | Boost.SML 1.2.0, unmodified |

It targets ROS 2 Jazzy and C++17. Build it like any colcon workspace:

```sh
colcon build --packages-up-to sml_ros2_examples
colcon test --packages-select sml_ros2 sml_ros2_examples
```

## Quick start

A robot must stop while its path is blocked. The state machine is a header without any ROS in it:

```cpp
#include "boost/sml.hpp"

namespace path_guard
{
// Events
struct PathBlocked {};
struct PathFree {};

// States
struct Driving {};
struct Halted {};

// Everything the machine does to the outside world
class Ports
{
public:
  virtual ~Ports() = default;
  virtual void allow_driving(bool allowed) = 0;
};

struct PathGuard
{
  auto operator()() const
  {
    using namespace boost::sml;
    auto const drive = [](Ports & ports) { ports.allow_driving(true); };
    auto const halt = [](Ports & ports) { ports.allow_driving(false); };

    return make_transition_table(
      *state<Driving> + on_entry<_> / drive,
       state<Driving> + event<PathBlocked> = state<Halted>,
       state<Halted>  + on_entry<_> / halt,
       state<Halted>  + event<PathFree> = state<Driving>);
  }
};
}  // namespace path_guard
```

The node connects it to ROS. It turns messages on `path_blocked` into events, and implements the
port by publishing on `driving_allowed`:

```cpp
class PathGuardNode : public rclcpp::Node, public path_guard::Ports
{
public:
  PathGuardNode() : Node{"path_guard"}, machine_{*this, *this}
  {
    sml_ros2::bind_subscription<Bool>(
      machine_, *this, "path_blocked", 10,
      [](Bool const & msg) -> std::variant<path_guard::PathBlocked, path_guard::PathFree> {
        if (msg.data) {
          return path_guard::PathBlocked{};
        }
        return path_guard::PathFree{};
      });
    sml_ros2::publish_status(machine_, *this, "~/state", 1s);
    sml_ros2::serve_description(machine_, *this);
    machine_.start();
  }

  void allow_driving(bool allowed) override { publisher_->publish(Bool{}.set__data(allowed)); }

private:
  rclcpp::Publisher<Bool>::SharedPtr publisher_ = create_publisher<Bool>("driving_allowed", 10);
  sml_ros2::Machine<path_guard::PathGuard, path_guard::Ports> machine_;
};
```

The table is tested without a node:

```cpp
TEST(PathGuard, HaltsWhileThePathIsBlocked)
{
  auto ports = FakePorts{};
  auto sm = boost::sml::sm<PathGuard>{static_cast<Ports &>(ports)};

  expect_transitions(sm, step(PathBlocked{}, state<Halted>));
  EXPECT_FALSE(ports.allowed);

  expect_transitions(sm, step(PathFree{}, state<Driving>));
  EXPECT_TRUE(ports.allowed);
}
```

While the node runs, `ros2 topic echo /path_guard/state` shows its state, and
`ros2 service call /path_guard/describe sml_ros2_interfaces/srv/DescribeStateMachine` returns its
diagram. [sml_ros2_examples](sml_ros2_examples/README.md) has seven complete nodes, each showing a
different part of the library.

## State machines in Boost.SML

A Boost.SML state machine is a struct whose `operator()` returns a transition table. States and
events are plain types, usually empty structs. Each row of the table reads like a sentence:

```cpp
state<Source> + event<Event> [guard] / action = state<Destination>
```

"In `Source`, on `Event`, if `guard` holds, run `action` and go to `Destination`." Every part
except the source state is optional.

### Initial state

`*` marks the state the machine starts in:

```cpp
*state<Idle> + event<Go> = state<Moving>
```

### Guards and actions

Guards and actions are callables, usually lambdas. SML passes them what they ask for by type:
the event, and any object the machine was built with. A guard returns `bool`.

```cpp
struct Context { int retries_left; };

auto const retries_left = [](Context const & ctx) { return ctx.retries_left > 0; };
auto const use_retry = [](Context & ctx) { --ctx.retries_left; };
auto const report = [](Ports & ports, Failed const & event) { ports.report(event.reason); };

state<Navigating> + event<Failed> [retries_left] / use_retry = state<Recovering>,
state<Navigating> + event<Failed> [!retries_left] / report = state<Stopped>,
```

Rows are tried in order; the first whose guard holds is taken. Several actions run in sequence
with `/ (first, second)`, and guards combine with `&&`, `||` and `!`. These operators live in
`boost::sml`, so a table that uses them needs `using namespace boost::sml;`.

Named function objects work too. Diagrams then show their names instead of `guard` and `action`,
and debug logs instead of the compiler's name for a lambda. The [recovery](sml_ros2_examples/README.md#recovery) example writes one table both
ways.

### Entry and exit actions

`on_entry` and `on_exit` run an action whenever a state is entered or left, however that happens:

```cpp
state<Docking> + on_entry<_> / start_approach,
state<Docking> + on_exit<_> / stop_approach,
```

### Internal transitions

A row without a destination runs its action and stays in the state, without exit or entry
actions:

```cpp
state<Docked> + event<DockRequested> / report_docked,
```

### Composite states

A state can be a state machine itself. Its table runs while the outer machine is in it, and
leaving it runs the exit action of whichever inner state is active:

```cpp
struct Operating
{
  auto operator()() const
  {
    return make_transition_table(
      *state<Docked> + event<Go> = state<Navigating>,
       state<Navigating> + event<Arrived> = state<Docked>);
  }
};

struct Robot
{
  auto operator()() const
  {
    return make_transition_table(
      *state<Operating> + event<EStopPressed> = state<EmergencyStopped>,
       state<EmergencyStopped> + event<EStopReleased> = state<Operating>);
  }
};
```

Marking the inner initial state with `(H)` instead of `*` adds history: re-entering `Operating`
resumes the inner state it was in, and runs that state's entry action again.

```cpp
state<Docked>(H) + event<Go> = state<Navigating>,
```

### Parallel regions

A table with several initial states has several regions. The machine is in one state per region,
and every event reaches all of them:

```cpp
*state<Idle> + event<Go> = state<Moving>,
 state<Moving> + event<BatteryLow> = state<Idle>,
*state<BatteryOk> + event<BatteryLow> = state<BatteryCritical>,
```

Regions suit parts of a robot that constrain each other often. Parts that only exchange a few
events are usually simpler as separate machines.

### Terminating

`= X` ends the machine, or the composite state the row belongs to.

## ROS 2 capabilities

All functions below are in namespace `sml_ros2`.

### Machine

`Machine<Fsm, Deps...>` runs the table `Fsm` inside a node. `Deps` are the objects its guards and
actions take, usually the ports and a context, passed by reference:

```cpp
sml_ros2::Machine<Fsm, Ports, Context> machine_{*this, *this, context_};
```

- It works with `rclcpp::Node` and `rclcpp_lifecycle::LifecycleNode`.
- `start()` enters the initial state the first time, so entry actions can use triggers and
  publishers created after the machine. `pause()` drops events until the next `start()`, which
  suits a lifecycle node's `on_deactivate`.
- `process_event(event)` returns whether a transition handled it, and is safe from any thread.
  Unhandled events are logged at DEBUG, so a forgotten failure path is easy to spot.
- `is<State>()`, `active_states()`, `last_event()` and `plantuml()` report on the machine.
- Everything the machine creates runs in its own mutually exclusive callback group, so even a
  multi-threaded executor never runs two of its callbacks at once.
- A machine can be destroyed while another thread runs one of its callbacks: it waits for that
  callback, and later ones do nothing. `close()` does the same without destroying it. A node whose
  ports use members declared after the machine, such as triggers, calls `machine_.close()` first
  in its destructor, so no action runs on a half-destroyed node.

### Inputs

Each input binding creates a ROS entity in the machine's callback group and hands it to the
machine, which owns it:

```cpp
bind_subscription<Msg>(machine, node, topic, qos);          // sends Received<Msg>{msg}
bind_subscription<Msg>(machine, node, topic, qos, mapper);  // sends what the mapper returns
bind_service<Srv>(machine, node, name, mapper, respond);     // respond(accepted, response)
bind_timer(machine, node, period);                           // sends Tick
```

A mapper returns an event, a `std::optional<Event>` (empty sends nothing), a
`std::variant<Events...>` (one message, several possible events), or nothing at all. A service
response says whether the request's event caused a transition, so a request that makes no sense in
the current state is rejected.

### Outputs: ports and triggers

Table actions call a ports interface; the node implements it. For calls whose result matters, a
trigger turns every outcome into an event:

```cpp
ServiceTrigger<SetBool> enable_{
  machine_, *this, "motor_driver/enable",
  ServiceEvents<SetBool>{}
    .on_response([](SetBool::Response const &) { return MotorsEnabled{}; })
    .on_failed([](ServiceFailed<SetBool> const &) { return EnableFailed{}; })};

ActionTrigger<DockRobot> dock_{
  machine_, *this, "dock_robot",
  ActionEvents<DockRobot>{}
    .on_succeeded([](auto const &) { return DockingSucceeded{}; })
    .on_failed([](ActionFailed<DockRobot> const &) { return DockingFailed{}; })};

void dock() override { dock_.send(goal, 60s); }  // the port method
```

- `ServiceTrigger::call(request, timeout)` sends `ServiceResponse<S>{response}` or
  `ServiceFailed<S>{reason}`, where the reason is `Unavailable` or `TimedOut`.
- `ActionTrigger::send(goal, deadline)` sends `ActionSucceeded<A>{result}` or
  `ActionFailed<A>{reason, result}`. The reason is `Unavailable`, `Rejected`, `Aborted`,
  `Canceled` or `TimedOut`; the result is there for aborted and canceled goals. Feedback is
  ignored unless `on_feedback` maps it.
- Without a mapper, the generic events above are sent as they are.
- A new call or goal replaces the previous one, whose late results are dropped. A replaced goal,
  and one past its deadline, is cancelled on the server. `cancel()` stops the current one without
  an event.
- An unavailable server is reported through the executor, never from inside the port call, so a
  table action never re-enters the machine.

### Action server

`ActionServer<A>` offers an action whose goals become `GoalReceived<A>{goal}` and whose cancel
requests become `CancelRequested<A>`. Each is accepted only if its event causes a transition.
Port methods report progress with `publish_feedback` and end the goal with `succeed`, `abort` or
`canceled`. It handles one goal at a time.

### State hooks

Hooks attach node code to states from outside the table. They suit presentation, such as status
lights; behaviour belongs in the table.

```cpp
machine_.on_enter<Docking>([this] { docking_since_ = now(); });
machine_.on_exit<Docking>([this] { /* ... */ });
machine_.while_in<Docking>(500ms, [this] { publish_progress(); });
machine_.timeout<Docking, DockingTimedOut>(30s);  // sends DockingTimedOut after 30 s in Docking
```

Durations are `std::chrono::duration<double>` in seconds, so both `500ms` and a parameter such as
`std::chrono::duration<double>{declare_parameter("timeout", 30.0)}` work. Timers follow the node's
clock, including simulated time.

### Introspection

- `publish_status(machine, node, "~/state", 1s)` publishes a
  `sml_ros2_interfaces/msg/StateMachineStatus` whenever the state changes and once per period. It
  holds one path of state names per region, outermost first, and the last handled event.
- `serve_description(machine, node)` offers `~/describe`, which returns the transition table as
  PlantUML. Lambdas show as `action` and `guard`; named function objects show their names.
  Combinations show as written, such as `[RetriesLeft && !IsFirstFailure] / (UseRetry, Navigate)`.
- Transitions are logged at INFO through the node's logger; events, guards and actions at DEBUG.

### Testing

Tests come at two levels:

- **The table, without ROS.** `sml_ros2/testing.hpp` runs a scenario and reports the first step
  that ends in the wrong state, with the active states of every region:
  ```cpp
  expect_transitions(sm,
    step(DockRequested{}, state<Docking>),
    step(ChargingStarted{}, state<Docked>));
  ```
- **The node's wiring.** `sml_ros2/fake_servers.hpp` offers `FakeActionServer<A>` and
  `FakeService<S>`, which stand in for the real servers on a test node. They record what they
  receive; the test decides how each goal ends, can make goals be rejected, and can make the
  service stop answering.

## Caveats

- An action server that disappears during a goal is noticed by checking the ROS graph every
  second while the goal is active. The goal fails as `Unavailable` about two seconds after the
  server goes.
- A service server that disappears during a call is not noticed. Give calls a timeout.
