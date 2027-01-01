# sml_ros2

[![CI](https://github.com/sgvandijk/sml_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/sgvandijk/sml_ros2/actions/workflows/ci.yml)

Lightweight C++ state machines for ROS 2: define your node's states
and transitions in a few readable lines, and sml_ros2 connects them to
topics, services and actions.

![A robot on patrol: its state machine moves from driving to its charger, charging, and back](doc/patrol.gif)

## Features

- **Define state machines easily & in one place**, using Boost.SML's
  compact and type-safe notation.
- **Simple machines = simple code**, while more complex, hierarchical
  and/or orthogonal machines are just as easy to define.
- **Driven by ROS 2**: bind topics, services & actions directly
  to events that trigger transitions.
- **A thin interface triggers your node's behaviour**: transitions
  call your callbacks to publish, call services and actions, or do
  anything else.
- **Look inside a running machine** with a [panel for Lichtblick and
  Foxglove](sml_ros2_panel/README.md), a generated diagram, and
  transition logging.
- **Easy to test**: check the transition table without ROS, and your
  node against fake services and actions.

Built on [Boost.SML](https://github.com/boost-ext/sml). Supports ROS 2
Jazzy, Lyrical and Rolling, and needs C++17.

> [!NOTE]
> sml_ros2 is new. Its API and messages can still change between
> versions until 1.0.0.

## Quick start

### Install

Clone sml_ros2 into your workspace and build it:

```sh
git clone https://github.com/sgvandijk/sml_ros2.git src/sml_ros2
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to sml_ros2
source install/setup.bash
```

On Rolling, add `--skip-keys nav2_msgs` to the `rosdep` command. Only
the examples need it, and it is not released there.

### Write a node

This node controls a door that opens and closes with a button, and
closes itself after a while. This is all of it, in a package called
`door`:

```c++
#include <chrono>
#include <memory>

#include "boost/sml.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sml_ros2/call.hpp"
#include "sml_ros2/inputs.hpp"
#include "sml_ros2/inspection.hpp"
#include "sml_ros2/machine.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"

// Events
struct ButtonPressed {};
struct AutoClose {};

// States
struct Closed {};
struct Open {};

// What the state machine can make the node do
struct Outputs
{
  virtual ~Outputs() = default;
  virtual void move_door(bool open) = 0;
};

// The behaviour: from + event / action = to
struct Door
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;
    using sml_ros2::call;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Closed> + event<ButtonPressed> / call<&Outputs::move_door, true>  = state<Open>,
       state<Open>   + event<ButtonPressed> / call<&Outputs::move_door, false> = state<Closed>,
       state<Open>   + event<AutoClose>     / call<&Outputs::move_door, false> = state<Closed>
    );
    // clang-format on
  }
};

class DoorNode : public rclcpp::Node, public Outputs
{
public:
  DoorNode() : Node{"door"}
  {
    // A message on `button` sends an event, and so does staying open for 5 s
    sml_ros2::bind_subscription<std_msgs::msg::Empty>(
      machine_, *this, "button", 10, ButtonPressed{});
    machine_.timeout<Open, AutoClose>(std::chrono::seconds{5});

    sml_ros2::enable_inspection(machine_, *this);
    machine_.start();
  }

  ~DoorNode() override { machine_.close(); }

  void move_door(bool open) override { motor_->publish(std_msgs::msg::Bool{}.set__data(open)); }

private:
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr motor_ =
    create_publisher<std_msgs::msg::Bool>("door_open", 10);
  sml_ros2::Machine<Door, Outputs> machine_{*this, *this};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DoorNode>());
  rclcpp::shutdown();
}
```

Its `CMakeLists.txt`:

```cmake
cmake_minimum_required(VERSION 3.10)
project(door)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sml_ros2 REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(door src/door_node.cpp)
target_link_libraries(door sml_ros2::sml_ros2 rclcpp::rclcpp ${std_msgs_TARGETS})
install(TARGETS door DESTINATION lib/${PROJECT_NAME})

ament_package()
```

And the dependencies in its `package.xml`:

```xml
<buildtool_depend>ament_cmake</buildtool_depend>
<depend>rclcpp</depend>
<depend>sml_ros2</depend>
<depend>std_msgs</depend>
```

### Run it

Build and start the node:

```sh
colcon build --packages-select door
source install/setup.bash
ros2 run door door
```

Press the button from another terminal, and look at the state:

```sh
ros2 topic pub --once /button std_msgs/msg/Empty
ros2 topic echo /door/state_machine/state
```

The node logs every transition. The door closes after 5 seconds:

```
[door]: [Door][transition] Closed -> Open
[door]: [Door][transition] Open -> Closed
```

Finally, ask the node for a diagram of its state machine:

```sh
ros2 service call /door/state_machine/describe sml_ros2_interfaces/srv/DescribeStateMachine
```

```mermaid
stateDiagram-v2
[*] --> Closed
Closed --> Open : ButtonPressed / move_door(true)
Open --> Closed : ButtonPressed / move_door(false)
Open --> Closed : AutoClose / move_door(false)
```

This is the Mermaid diagram that the service returned.

## Examples

The [examples](sml_ros2_examples/README.md) are small robot nodes that
each show a different part of the package, from a speed limiter to a
patrol that recharges on the way:

![The patrol example: a state machine in a node that offers an action, listens to a topic, and calls an action and a service](doc/overview.svg)

Build them with `colcon build --packages-up-to sml_ros2_examples`. They
use Nav2's messages; on Rolling, build `nav2_msgs` from source.

The [patrol demo](sml_ros2_examples/README.md#demo) runs without a
robot, and shows the state machine live in Lichtblick.

## When to use it

sml_ros2 fits when a node's behaviour is a set of modes with clear
rules for moving between them, and you want to see those rules in one
place, checked by the compiler. The machine lives inside an ordinary
C++ node, so you can add it to a node you already have.

Something else may fit better if you:

- write your nodes in Python: see
  [YASMIN](https://github.com/uleroboticsgroup/yasmin);
- want to change behaviour without recompiling, or compose it from many
  reusable parts: see [behaviour
  trees](https://github.com/BehaviorTree/BehaviorTree.ROS2).

## Packages

| Package | What it holds |
| --- | --- |
| `sml_ros2` | The main library, header-only |
| `sml_ros2_interfaces` | Status message and description service interface |
| `sml_ros2_examples` | Collection of example nodes |
| `sml_ros2_panel` | Panel for Lichtblick and Foxglove; not a ROS package |
| `boost_sml_vendor` | Boost.SML 1.2.0 |

## Boost.SML primer

Boost.SML is a scalable, C++14, single-header State Machine Library
with no dependencies. The magic of C++ template metaprogramming lets
it provide a compact way to define state machines, using _embedded
UML_ (eUML), a _Domain-Specific Language_ (DSL).

That may sound scary, but for a user it just means that you can write
short, readable state machines.

This section shows briefly how some common state machine concepts map
to Boost.SML. For more detail, see the [Boost.SML
documentation](https://boost-ext.github.io/sml/index.html).

### States

A state is specified as a plain type. Basic states can be defined
simply as empty structs:

```c++
struct Stopped {};
struct Moving {};
```

### Events

Events are defined similarly:

```c++
struct ObstacleDetected {};
struct PathClear {};
```

### Transitions

A transition combines a source state and an event, and assigns the
next state:

```c++
using boost::sml::event;
using boost::sml::state;

*state<Stopped> + event<PathClear> = state<Moving>,
state<Moving> + event<ObstacleDetected> = state<Stopped>,
```

Some things to note here:
- The asterisk `*` indicates the _entry point_ of a state machine, and
  the initial state it starts with.
- You can create state and event instances to simplify notation:

    ```c++
    auto stopped = state<Stopped>;
    auto moving = state<Moving>;
    auto path_clear = event<PathClear>;
    auto obstacle_detected = event<ObstacleDetected>;

    *stopped + path_clear = moving,
    moving + obstacle_detected = stopped,
    ```

### State machine

A state machine is a struct whose `operator()` returns a transition
table: a comma-separated list of transitions such as those defined
above, passed to `boost::sml::make_transition_table`:

```c++
struct StopAndGo
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Stopped> + event<PathClear> = state<Moving>,
      state<Moving> + event<ObstacleDetected> = state<Stopped>
    );
    // clang-format on
  }
};
```

Turning formatting off is helpful to keep the table readable with one
transition per line.

### Actions

A transition can trigger a side effect by attaching an _action_ to it
(not to be confused with ROS 2 actions).

An action is defined as a callable object that does not return a
value. In its simplest form it can be a lambda without arguments:

```c++
auto log_moving = []() { puts("Let's go!"); };
```

It is attached to a transition with a forward slash:

```c++
*state<Stopped> + event<PathClear> / log_moving = state<Moving>
```

It is also possible to take the event that triggered the transition as
an argument, for instance if the event holds additional data:

```c++
struct SpeedTargetReceived {
  double target;
};

auto log_target = [](SpeedTargetReceived const & received) {
  printf("Speeding up to: %f m/s\n", received.target);
};

*state<Waiting> + event<SpeedTargetReceived> / log_target = state<Speeding>
```

### Guards

A guard offers an additional verification of a transition: it is a
callable that returns a `bool`, and the transition only happens when
the guard returns `true`.

This can be based on data held by the triggering event, similar to
described for actions above, but a more typical use case is to perform
a check based on additional context beyond the immediate event:

```c++
struct Context { int retries_left; };

// A guard that checks additional context
auto const retries_left = [](Context const & ctx) { return ctx.retries_left > 0; };
// An action that updates the context as a side effect
auto const use_retry = [](Context & ctx) { --ctx.retries_left; };

state<Navigating> + event<Failed> [retries_left] / use_retry = state<Recovering>,
state<Navigating> + event<Failed> [!retries_left] = state<Stopped>,
```

See below how a dependency like such a context is provided using
`sml_ros2`.

### Entry and exit actions

An action can also run whenever a state is entered or left, however
that happens, using `on_entry` and `on_exit`:

```c++
using boost::sml::_;
using boost::sml::on_entry;
using boost::sml::on_exit;

state<Docking> + on_entry<_> / start_approach,
state<Docking> + on_exit<_> / stop_approach,
```

### Internal transitions

A transition without a next state runs its action and stays in the
current state, without running exit or entry actions:

```c++
state<Docked> + event<DockRequested> / report_docked,
```

### Composite states

A state can be a state machine itself. Its transition table runs while
the outer machine is in that state. Leaving it runs the exit action of
whichever inner state is active:

```c++
struct Operating
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Docked> + event<Go> = state<Navigating>,
      state<Navigating> + event<Arrived> = state<Docked>
    );
    // clang-format on
  }
};

struct Robot
{
  auto operator()() const
  {
    using boost::sml::event;
    using boost::sml::state;

    // clang-format off
    return boost::sml::make_transition_table(
      *state<Operating> + event<EStopPressed> = state<EmergencyStopped>,
      state<EmergencyStopped> + event<EStopReleased> = state<Operating>
    );
    // clang-format on
  }
};
```

Marking the inner initial state with `(H)` instead of `*` adds
_history_: re-entering `Operating` resumes the inner state it was in,
and runs that state's entry action again:

```c++
using boost::sml::H;

state<Docked>(H) + event<Go> = state<Navigating>,
```

### Parallel regions

A transition table with several initial states has several
_regions_. The machine is in one state per region, and every event
reaches all of them:

```c++
*state<Idle> + event<Go> = state<Moving>,
state<Moving> + event<BatteryLow> = state<Idle>,
*state<BatteryOk> + event<BatteryLow> = state<BatteryCritical>,
```

### Terminating

Transitioning to `boost::sml::X` ends the machine, or the composite
state the transition belongs to:

```c++
using boost::sml::X;

state<Moving> + event<ShutdownRequested> = X,
```

## ROS 2 integration

The structure of the state machine can be defined using just
Boost.SML, without a dependency on ROS. `sml_ros2` provides the tools
to interface the machine with your node. This section covers the main
concepts for doing so.

All types and functions below are in namespace `sml_ros2`.

### Machine

The class `sml_ros2::Machine` runs the state machine inside a node.
Create it as a member variable of your node, and pass it a reference
to the node. Both `rclcpp::Node` and `rclcpp_lifecycle::LifecycleNode`
are supported:

```c++
class StopAndGoNode : public rclcpp::Node
{
  // ...

private:
  // Swap `StopAndGo` with the type of your state machine
  sml_ros2::Machine<StopAndGo> machine_{*this};
};
```

A machine can't be copied or moved, so create it where it is
declared, as above, or in the node constructor's initializer list.

Use its methods to execute the machine:
- Call `start()` to enter the initial state the first time. Entry
  actions can use triggers and publishers created after the
  machine.
- Call `reset()` to stop the machine and forget its state; the next
  `start()` begins at the initial state again. It cancels the service
  calls and action goals the machine still waits for, and aborts a
  goal it is serving. Your own dependencies, such as `Context`, keep
  their values.
- Call `pause()` to stop the machine but keep its state; the next
  `start()` carries on from there. Inputs are dropped while
  paused. Outcomes of service calls and action goals are held until
  `start()`, so that a state waiting for one does not get stuck.
- Call `process_event(event)` to pass in an event. It returns
  whether a transition handled it.
- Use `is<State>()`, `active_states()`, `entries()`, `last_event()` and
  `diagram()` to inspect the machine.
- Call `machine_.close()` as the first statement in your node's
  destructor, to ensure that no action runs on a half-destroyed node.

To stop and start the machine with a lifecycle node, call `start()`
in `on_activate` and `reset()` in `on_deactivate`. Prefer `reset()`
over `pause()`: the machine then always starts the same way, instead
of from a state that may no longer match the world around it.

You can add additional dependencies to the machine's
constructor. Boost.SML injects those in the right places based on
their types. A typical use case looks like:

```c++
class StopAndGoNode : public rclcpp::Node, public Outputs
{
  // ...

private:
  Context context_;
  sml_ros2::Machine<StopAndGo, Outputs, Context> machine_{*this, *this, context_};
};
```

Here, `Outputs` is an interface with methods for actions to call to
generate outputs (see below), and `Context` is a type that can be used
to provide additional information to actions and guards, as seen
earlier. Declare such dependencies before the machine, so they exist
when it is created.

Some notes:
- `process_event(event)` is thread safe. It logs unhandled events to
  `DEBUG`.
- Everything the machine creates runs in its own mutually exclusive
  callback group, so it is safe to use it with a multi-threaded
  executor.

### Inputs

`sml_ros2` provides several `bind_*` functions to define inputs and
bind them to state machine events.

1. `bind_subscription<Msg>(machine, node, topic, qos)`

    Creates a subscription and sends `Received<Msg>{msg}` events to
    the state machine.
2. `bind_subscription<Msg>(machine, node, topic, qos, mapper)`

    Same as 1., but each received message is passed to `mapper` and
    the result is sent to the state machine.
3. `bind_service<Srv>(machine, node, name, mapper, respond)`

    Creates a service. All received requests (type `Srv::Request`) are
    passed to `mapper` and the result is sent to the state
    machine. After that the `respond` function is called, with
    arguments `bool handled, Srv::Response & response` to determine
    the service response. The `handled` flag indicates whether the
    event resulted in a transition.
4. `bind_timer(machine, node, period)`

    Creates a timer on the given node that sends a `Tick` event to the
    state machine every period.

A mapper can return:
- an event
- an `std::optional<Event>`; if empty, no event will be sent to the
  state machine
- an `std::variant<Events...>`; when several event types are possible,
  e.g. a classification of the input

If the input's content doesn't matter, pass the event itself instead
of a mapper:

```c++
bind_subscription<Empty>(machine_, *this, "go", 10, PathClear{});
```

### Outputs and triggers

Define an interface for the state machine to provide outputs or any
other type of side effect. This README calls it `Outputs`, but any name
works. A typical pattern is for your node to implement it, to for
instance publish messages or call external services and actions. This
is known as the [ports and adapters
pattern](https://en.wikipedia.org/wiki/Hexagonal_architecture_(software)).

This package provides `ServiceTrigger<Srv>` and
`ActionTrigger<Action>` helpers for when the results of service or
action calls should feed back into the state machine. Together with
the `ServiceEvents` and `ActionEvents` types they determine what
events should be sent to the state machine based on the different
possible outcomes of the calls. Like the machine, they are best
declared as members, after the machine. For example:

```c++
ServiceTrigger<SetBool> enable_{
  machine_, *this, "motor_driver/enable",
  ServiceEvents<SetBool>{}
    .on_response(MotorsEnabled{})
    .on_failed(EnableFailed{})};

ActionTrigger<DockRobot> dock_{
  machine_, *this, "dock_robot",
  ActionEvents<DockRobot>{}
    .on_succeeded(DockingSucceeded{})
    .on_failed([](ActionFailed<DockRobot> const & failure) -> std::variant<DockTaken, DockingFailed> {
      if (failure.reason == ActionFailureReason::Rejected) {
        return DockTaken{};
      }
      return DockingFailed{};
    })};

// The output method
void dock() override { dock_.send(goal, 60s); }
```

- `ServiceTrigger::call(request, timeout)` sends
  `ServiceResponse<S>{response}` or `ServiceFailed<S>{reason}`, where
  the reason is `Unavailable` or `TimedOut`.
- `ActionTrigger::send(goal, deadline)` sends
  `ActionSucceeded<A>{result}` or `ActionFailed<A>{reason, result}`.
  The reason is `Unavailable`, `Rejected`, `Aborted`, `Canceled` or
  `TimedOut`; the result is there for aborted and canceled
  goals. Feedback is ignored unless `on_feedback` maps it.
- As with inputs, pass an event, or a mapper that returns one. Without
  either, the generic events above are sent as they are.
- Every failure is also logged as a warning, such as `Action
  dock_robot timed out`, so your mappers don't have to.
- A new call or goal replaces the previous one, whose late results are
  dropped. A replaced goal, and one past its deadline, is canceled on
  the server. `cancel()` stops the current one without an event.
- `ActionTrigger::request_cancel()` asks the server to cancel the goal
  and waits for it to end. How it ended arrives as usual: a canceled
  goal as `ActionFailed<A>` with the reason `Canceled`. Use it when the
  machine must not go on before the other side has stopped.
- Without a server, a call or goal fails at once. Let it wait for one
  with `set_server_timeout(10s)`, for instance because nodes start at
  the same time. The wait counts towards the call's own timeout.
- An unavailable server is reported through the executor, never from
  inside the output call, so an action in the transition table never
  re-enters the machine.

Most actions do nothing but call an output. Use `call` to name its
method in the transition table directly, instead of writing a lambda or
struct for each:

```c++
using sml_ros2::call;

state<Navigating> + event<Failed> [call<&Retries::left>]
  / call<&Outputs::clear_costmap, Costmap::Local> = state<Recovering>,
```

It works for the methods of every dependency, as an action and as a
guard. Arguments follow the method, and must be known at compile
time. Diagrams and logs show them too: `clear_costmap(Local)`. Methods
of a class that is not abstract show the class as well, such as
`Retries::left`.

Write a lambda or struct for an action or guard that does more, or
that uses the event's data.

### Action server

`ActionServer<A>` offers an action whose goals become
`GoalReceived<A>{goal}` events, and whose cancel requests become
`CancelRequested<A>` events. Each is accepted only if its event causes
a transition. Output methods report progress with `publish_feedback`,
and end the goal with `succeed`, `abort` or `canceled`.

It handles one goal at a time. The table decides what happens to a new
goal while one is active: if a transition takes it, it replaces the
active goal, which is aborted. Otherwise the new goal is rejected. An
`on_goal` mapper also runs for a goal that is then rejected, so leave
anything that changes the node to the transition's action.

### State hooks

Hooks attach node code to states from outside the transition
table. They suit presentation, such as status lights; behaviour
belongs in the table.

A self-transition such as `state<Docking> + event<Retry> =
state<Docking>` leaves the state and enters it again, so it runs the
hooks and restarts timeouts. Without the target state, the machine
stays in the state and they carry on.

```c++
machine_.on_enter<Docking>([this] { docking_since_ = now(); });
machine_.on_exit<Docking>([this] { /* ... */ });
machine_.while_in<Docking>(500ms, [this] { publish_progress(); });
// Sends DockingTimedOut after 30 s in Docking
machine_.timeout<Docking, DockingTimedOut>(30s);
```

Durations are `std::chrono::duration<double>` in seconds, so both
`500ms` and a parameter such as
`std::chrono::duration<double>{declare_parameter("timeout", 30.0)}`
work.

Everything that takes time, such as these timers and the deadlines of
triggers, follows simulated time if the node has `use_sim_time` set.
Otherwise it runs on a steady clock, so corrections of the system clock
don't affect it.

### Inspection

Call `enable_inspection(machine, node)` to let tools look into the
running machine, such as the [panel for Lichtblick and
Foxglove](sml_ros2_panel/README.md):

![The panel following a delivery robot](doc/panel.png)

It offers:

- The topic `~/state_machine/state` holds a
  `sml_ros2_interfaces/msg/StateMachineStatus`, published whenever the
  active states change. It holds:
  - the active state of each region, such as `Operating/Navigating` for
    a nested state;
  - how each active state was entered: from which state, by which event
    and when;
  - the last handled event.
- The topic `~/state_machine/diagram` holds the transition table as
  data, for tools that draw it themselves.
- The service `~/state_machine/describe` returns the table as a Mermaid
  or PlantUML diagram:

    ```sh
    ros2 service call /door/state_machine/describe sml_ros2_interfaces/srv/DescribeStateMachine "{format: 1}"
    ```

    The format is `MERMAID` (0, the default), which GitHub shows as a
    diagram, or `PLANTUML` (1).

Both topics are latched: late joiners get the current states and the
diagram, and recordings hold both.

In diagrams, lambdas show as `action` and `guard`; named function
objects and methods used with `call` show their names. Combinations
show as written, such as
`[RetriesLeft && !IsFirstFailure] / (UseRetry, Navigate)`.

If your node has several machines, give each a name to use instead of
`state_machine`. This puts the topics and service of `arm_` under
`~/arm/`:

```c++
sml_ros2::enable_inspection(arm_, *this, "arm");
```

Use `publish_status`, `publish_diagram` or `serve_description` for only
one of them. In code, `machine.diagram()` returns
the table as data, and `to_plantuml` and `to_mermaid` turn that into
text.

Transitions are logged at `INFO` through the node's logger; events,
guards and actions at `DEBUG`.

### Testing

Tests come at two levels:

- **The transition table, without ROS.** `sml_ros2/testing.hpp` runs
  a scenario and reports the first step that ends in the wrong state,
  with the active states of every region:

    ```c++
    expect_transitions(sm,
      step(DockRequested{}, state<Docking>),
      step(ChargingStarted{}, state<Docked>));
    ```
- **The node's wiring.** `sml_ros2/fake_servers.hpp` offers
  `FakeActionServer<A>` and `FakeService<S>`, which stand in for the
  real servers on a test node. They record what they receive; the test
  decides how each goal ends, can make goals be rejected, and can make
  the service stop answering.

## Caveats

- An action server that disappears during a goal is noticed by
  checking the ROS graph every second while the goal is active. The
  goal fails as `Unavailable` about two seconds after the server goes.
- A service server that disappears during a call is not noticed. Give
  calls a timeout.
