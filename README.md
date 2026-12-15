# sml_ros2

Lightweight C++ state machines for ROS 2: define your node's states and transitions in a few
readable lines, and sml_ros2 connects them to topics, services and actions.

![The patrol example: a state machine in a node that offers an action, listens to a topic, and calls an action and a service](doc/overview.svg)

Built on [Boost.SML](https://github.com/boost-ext/sml).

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
- **Run-time introspection**, by publishing active states, a generated
  PlantUML diagram behind a service, and transition logging.

The repository holds four packages:

| Package | What it holds |
| --- | --- |
| `sml_ros2` | The main library |
| `sml_ros2_interfaces` | Status message and description service interface |
| `sml_ros2_examples` | Collection of example nodes; see [its README](sml_ros2_examples/README.md) |
| `boost_sml_vendor` | Boost.SML 1.2.0 |

It currently targets ROS 2 Jazzy and C++17.

The core `sml_ros2` package is header-only so does not need to be built separately. To build the examples:

```sh
colcon build --packages-up-to sml_ros2_examples
colcon test --packages-select sml_ros2 sml_ros2_examples
```

## Quick start

Check out the [examples](sml_ros2_examples) to get a feel for what using this package looks like.

Start with the `SpeedLimiter`: see how a simple state machine is defined in [`speed_limiter.hpp`](sml_ros2_examples/include/sml_ros2_examples/speed_limiter.hpp), and how it is used in a node in [`speed_limiter_node.cpp`](sml_ros2_examples/src/speed_limiter_node.cpp).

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

A state is specified as a plain type. Basic states can be defined simply as empty structs:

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

A transition combines a source state and an event, and assigns the next state:

```c++
using boost::sml::event;
using boost::sml::state;

*state<Stopped> + event<PathClear> = state<Moving>,
state<Moving> + event<ObstacleDetected> = state<Stopped>,
```

Some things to note here:
- The asterisk `*` indicates the _entry point_ of a state machine, and the initial state it starts with.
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

A transition can trigger a side effect by attaching an _action_ to it (not to be confused with ROS 2 actions).

An action is defined as a callable object that does not return a value. In its simplest form it can be a lambda without arguments:

```c++
auto log_moving = []() { puts("Let's go!"); };
```

It is attached to a transition with a forward slash:

```c++
*state<Stopped> + event<PathClear> / log_moving = state<Moving>
```

It is also possible to take the event that triggered the transition as an argument, for instance if the event holds additional data:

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
callable that return a `bool`, and the transition only happens when
the guard returns `true`.

This can be based on data held by the triggering event, similar as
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
