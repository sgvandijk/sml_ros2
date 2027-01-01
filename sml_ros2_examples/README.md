# sml_ros2_examples

Seven small robot nodes, each built on sml_ros2 and each showing a different part of it. Every
example has the same layout:

- a state machine header in `include/sml_ros2_examples/`, plain C++ without ROS;
- a node in `src/` that wires it to ROS and implements its outputs;
- tests in `test/` for the table, and for three of the nodes also for the wiring.

Every node publishes its state on `~/state_machine/state` and returns its diagram from
`~/state_machine/describe`:

```sh
ros2 run sml_ros2_examples speed_limiter
ros2 topic echo /speed_limiter/state_machine/state
ros2 service call /speed_limiter/state_machine/describe sml_ros2_interfaces/srv/DescribeStateMachine
```

The diagrams below come from that service. The guards and actions are named function objects or
methods, so the diagrams show their names; [recovery](#recovery) compares this with lambdas.

| Example | Inputs | Outputs | Also shows |
| --- | --- | --- | --- |
| [speed_limiter](#speed_limiter) | subscription | publisher | variant mapper, context |
| [drive_mode](#drive_mode) | services | publisher | accepting or rejecting requests |
| [motor_enabler](#motor_enabler) | — | service call | failure mapping, retry timeout, node test |
| [docking_server](#docking_server) | subscription, offered action | action result and feedback | state hooks, cancel requests |
| [battery_manager](#battery_manager) | subscription | action call | deadline, feedback, node test |
| [recovery](#recovery) | subscription | action call, service calls | guards, structs vs lambdas |
| [patrol](#patrol) | offered action, subscription | action call, service call | composite state, event data, node test |

## speed_limiter

Limits the robot's speed by how close the nearest obstacle is. It cruises while the path is
clear, slows down when an obstacle is near, and stops when one is close.

```mermaid
stateDiagram-v2
[*] --> Clear
Clear : Clear
Clear : entry / LimitToCruiseSpeed
Slow : Slow
Slow : entry / LimitToSlowSpeed
Stopped : Stopped
Stopped : entry / Stop
Clear --> Slow : ObstacleNear
Clear --> Stopped : ObstacleClose
Slow --> Clear : PathClear
Slow --> Stopped : ObstacleClose
Stopped --> Slow : ObstacleNear
Stopped --> Clear : PathClear
```

- **Subscription with a mapper.** A `sensor_msgs/Range` on `range` goes through `classify`, which
  returns a `std::variant` of `PathClear`, `ObstacleNear` or `ObstacleClose`.
- **Entry actions** set the speed limit, so every way into a state publishes the right limit.
- **Context.** The distances and speeds are parameters, held in a `Context` that the machine's
  actions read.
- **Failing safe.** An invalid reading, such as NaN, counts as an obstacle close by.

| Topic | Type | |
| --- | --- | --- |
| `range` | `sensor_msgs/Range` | in |
| `max_speed` | `std_msgs/Float64` | out, latched |

Parameters: `near_distance` (2.0 m), `close_distance` (0.5 m), `cruise_speed` (1.5 m/s),
`slow_speed` (0.3 m/s).

## drive_mode

Decides whether the robot's autonomy stack may drive. An operator switches between manual,
autonomous and paused through services.

```mermaid
stateDiagram-v2
[*] --> Manual
Manual : Manual
Manual : entry / DisableAutonomy
Autonomous : Autonomous
Autonomous : entry / EnableAutonomy
Paused : Paused
Paused : entry / DisableAutonomy
Manual --> Autonomous : Engage
Autonomous --> Paused : Pause
Autonomous --> Manual : Disengage
Paused --> Autonomous : Resume
Paused --> Manual : Disengage
```

- **Services as events.** Four `std_srvs/Trigger` services each send one event, through
  `bind_service`.
- **Rejecting requests.** The response's `success` says whether the event caused a transition, so
  resuming while in manual mode is refused without any extra code.

| Name | Type | |
| --- | --- | --- |
| `~/engage`, `~/pause`, `~/resume`, `~/disengage` | `std_srvs/Trigger` | services |
| `autonomy_enabled` | `std_msgs/Bool` | out, latched |

## motor_enabler

Brings up the motors at startup by asking the motor driver to enable them, and retries until it
succeeds.

```mermaid
stateDiagram-v2
[*] --> Enabling
Enabling : Enabling
Enabling : entry / RequestEnable
Enabling --> Ready : MotorsEnabled
Enabling --> Failed : EnableFailed
Failed --> Enabling : Retry
```

- **Service trigger.** The output `request_enable` calls `motor_driver/enable` through a
  `ServiceTrigger`, with a timeout.
- **Mapping outcomes.** A response becomes `MotorsEnabled` or `EnableFailed`, depending on its
  `success` field. A missing driver or a call that times out also becomes `EnableFailed`, so the
  table needs one failure row. The node logs the reason.
- **Retry with a timeout.** `timeout<Failed, Retry>` sends `Retry` after a while in `Failed`.
- **Node test.** `test_motor_enabler_node` runs the real node against a `FakeService`. It checks
  that the node becomes ready, keeps asking while the driver refuses, and keeps asking when the
  driver does not answer.

| Name | Type | |
| --- | --- | --- |
| `motor_driver/enable` | `std_srvs/SetBool` | service it calls |

Parameters: `call_timeout` (1.0 s), `retry_delay` (2.0 s).

## docking_server

Offers Nav2's `DockRobot` action. Docking succeeds once the charging contacts close, fails if that
takes too long, and succeeds at once if the robot is already docked.

```mermaid
stateDiagram-v2
[*] --> Undocked
Docking : Docking
Docking : entry / StartApproach
Docking : exit / StopApproach
Docked : Docked
Docked : DockRequested / ReportDocked
Undocked --> Docking : DockRequested
Undocked --> Docked : ChargingStarted
Docking --> Docked : ChargingStarted / ReportDocked
Docking --> Undocked : DockingTimedOut / ReportTimedOut
Docking --> Undocked : CancelDocking / ReportCanceled
Docked --> Undocked : ChargingStopped
```

- **Action server.** Goals and cancel requests on `dock_robot` become `DockRequested` and
  `CancelDocking`. The table accepts a cancel only while docking.
- **Ending goals from outputs.** `report_docked`, `report_timed_out` and `report_canceled` end the
  goal as succeeded, aborted with `FAILED_TO_CHARGE`, or canceled.
- **Internal transition.** `Docked + DockRequested / report_docked` answers a request while
  already docked, without leaving the state.
- **Exit action.** Leaving `Docking`, however it happens, stops the approach controller.
- **State hooks.** `timeout<Docking, DockingTimedOut>` gives up after `docking_timeout`,
  `on_enter<Docking>` notes the start time, and `while_in<Docking>` publishes feedback every
  0.5 s.

| Name | Type | |
| --- | --- | --- |
| `dock_robot` | `nav2_msgs/DockRobot` | action it offers |
| `charging` | `std_msgs/Bool` | in, latched |
| `dock_approach/enable` | `std_msgs/Bool` | out, latched |

Parameters: `docking_timeout` (30.0 s).

## battery_manager

Sends the robot to its charger when the battery runs low, and back to work once it is full. If
docking fails, the robot keeps working, and the next low reading tries again.

```mermaid
stateDiagram-v2
[*] --> Working
Docking : Docking
Docking : entry / SendToDock
Working --> Docking : BatteryLow
Docking --> Charging : DockingSucceeded
Docking --> Working : DockingFailed
Charging --> Working : BatteryFull
```

- **Action trigger.** The output `dock` sends a `DockRobot` goal with a deadline. Success becomes
  `DockingSucceeded`; any failure becomes `DockingFailed`, logged with its reason.
- **Feedback.** A mapper that returns nothing logs the docking time from the feedback, without
  sending an event.
- **Classifying a continuous value.** The battery charge goes through `classify` into `BatteryLow`,
  `BatteryNormal` or `BatteryFull`; the table ignores the ones that don't matter in a state.
- **Node test.** `test_battery_manager_node` runs the real node against a `FakeActionServer`. It
  checks the goal it sends, that a successful dock leads to `Charging`, and that an aborted one
  leads back to `Working`.

| Name | Type | |
| --- | --- | --- |
| `battery_state` | `sensor_msgs/BatteryState` | in |
| `dock_robot` | `nav2_msgs/DockRobot` | action it calls |

Parameters: `low_level` (0.2), `full_level` (0.95), `dock_id` (`home_dock`),
`docking_deadline` (60.0 s).

### Running the two together

`battery_manager` and `docking_server` talk over `dock_robot`. In three terminals:

```sh
ros2 run sml_ros2_examples docking_server
ros2 run sml_ros2_examples battery_manager
ros2 topic pub --once /battery_state sensor_msgs/msg/BatteryState "{percentage: 0.1}"
```

The battery manager sends a dock goal, and the docking server starts its approach. Report closed
charging contacts to finish docking:

```sh
ros2 topic pub --once /charging std_msgs/msg/Bool "{data: true}"
```

Without that message, the docking server gives up after 30 s and the battery manager goes back to
`Working`.

## recovery

Recovers when the robot fails to reach a goal. The first failure clears the local costmap and tries
again, later failures clear the global costmap, and once the retries are used up the robot gives up
on the goal. A new goal starts over with all retries.

The same table is written twice in `recovery.hpp`: once with named structs, which the node runs,
and once with lambdas. One test runs every scenario on both, so they behave the same. Their
diagrams differ:

With structs:

```mermaid
stateDiagram-v2
[*] --> Idle
Navigating : Navigating
Navigating : GoalReceived / (ResetRetries, Navigate)
Idle --> Navigating : GoalReceived / (ResetRetries, Navigate)
Navigating --> Idle : NavigationSucceeded
Navigating --> Recovering : NavigationFailed [RetriesLeft && IsFirstFailure] / (UseRetry, ClearCostmap)
Navigating --> Recovering : NavigationFailed [RetriesLeft && !IsFirstFailure] / (UseRetry, ClearCostmap)
Navigating --> Idle : NavigationFailed [!RetriesLeft] / GiveUp
Recovering --> Navigating : CostmapCleared / Navigate
Recovering --> Navigating : GoalReceived / (ResetRetries, Navigate)
```

With lambdas:

```mermaid
stateDiagram-v2
[*] --> Idle
Navigating : Navigating
Navigating : GoalReceived / (action, action)
Idle --> Navigating : GoalReceived / (action, action)
Navigating --> Idle : NavigationSucceeded
Navigating --> Recovering : NavigationFailed [guard && guard] / (action, action)
Navigating --> Recovering : NavigationFailed [guard && !guard] / (action, action)
Navigating --> Idle : NavigationFailed [!guard] / action
Recovering --> Navigating : CostmapCleared / action
Recovering --> Navigating : GoalReceived / (action, action)
```

- **Guards.** `RetriesLeft` and `IsFirstFailure` read a `Retries` counter that the machine owns as
  a dependency, and the actions `UseRetry` and `ResetRetries` change it.
- **Combining guards and actions.** `[RetriesLeft && !IsFirstFailure]` and
  `/ (UseRetry, ClearCostmap)`. The three `NavigationFailed` rows have guards that exclude each
  other, so the diagram is clear without knowing that SML tries rows in order.
- **Structs or lambdas.**

  | | Structs | Lambdas |
  | --- | --- | --- |
  | Diagrams | show the name, such as `RetriesLeft` | show `guard` and `action` |
  | Debug logs | show the name | show the compiler's name for the lambda |
  | Settings | `ClearCostmap{Costmap::Local}`; the diagram shows only `ClearCostmap` | one lambda per setting |
  | Testing one on its own | call it with a fake `Outputs` | only through the machine |
  | Reuse in other tables | yes | no |
  | Where the code is | apart from the table, and longer | next to the table |

  Structs suit tables that others read as diagrams; lambdas suit quick sketches. An action or
  guard that only calls a method needs neither: [patrol](#patrol) names the method in the table with
  `call`.
- **Two kinds of trigger.** Goals go out through an `ActionTrigger` for Nav2's `NavigateToPose`,
  and the costmaps are cleared through two `ServiceTrigger`s. A failed clear is logged and the
  robot tries again regardless.

| Name | Type | |
| --- | --- | --- |
| `~/goal` | `geometry_msgs/PoseStamped` | in |
| `navigate_to_pose` | `nav2_msgs/NavigateToPose` | action it calls |
| `local_costmap/clear_entirely_local_costmap` | `nav2_msgs/ClearEntireCostmap` | service it calls |
| `global_costmap/clear_entirely_global_costmap` | `nav2_msgs/ClearEntireCostmap` | service it calls |

Parameters: `max_retries` (2), `clear_timeout` (5.0 s).

Goals come in on `~/goal` rather than `goal_pose`, because Nav2's `bt_navigator` already listens
on `goal_pose` and would navigate to every goal twice. Nav2's own behaviour tree also retries
inside `navigate_to_pose`, by clearing costmaps, spinning and backing up, so this machine only
sees a failure once those are used up. In a real robot, pick one place for recovery.

## patrol

Drives a route of waypoints on request. When the battery runs low on the way, the robot drives to
its charger, switches it on, and carries on to the waypoint it was heading for once the battery is
full. It brings together everything the other examples show one at a time.

```mermaid
stateDiagram-v2
[*] --> Idle
state OnPatrol {
  [*] --> Driving
  Driving : Driving
  Driving : NavigationSucceeded [MoreWaypoints] / NextWaypoint
  Driving --> ToCharger : BatteryReading [IsLow] / navigate_to_charger
  ToCharger --> Charging : NavigationSucceeded / enable_charger
  Charging --> Driving : BatteryReading [IsFull] / ResumeRoute
}
Idle --> OnPatrol : PatrolRequested / StartRoute
OnPatrol --> Idle : NavigationSucceeded [!MoreWaypoints] / report_done
OnPatrol --> Idle : PatrolCanceled / (stop_navigating, report_canceled)
OnPatrol --> Idle : NavigationFailed / report_failed(Navigation)
OnPatrol --> Idle : ChargerFailed / report_failed(Charging)
OnPatrol --> Idle : ChargingTimedOut / report_failed(Charging)
```

- **Offered and called actions together.** Goals on `patrol`, a Nav2 `FollowWaypoints` action,
  start a patrol; the node drives each leg through `navigate_to_pose`. Reaching the last waypoint,
  a cancel request and every failure end the patrol goal from a table action.
- **Composite state.** `OnPatrol` holds `Driving`, `ToCharger` and `Charging`. Events it doesn't
  handle go on to the outer table, so one row each covers a cancel request or a failure in any of
  them. A new patrol always starts in `Driving`.
- **Event data in guards and actions.** `BatteryReading` carries the charge, which the guards
  `IsLow` and `IsFull` compare with the `Levels` from the parameters. `PatrolRequested` carries the
  number of waypoints, which `StartRoute` stores in the `Route`.
- **The same event, two meanings.** `NavigationSucceeded` moves on to the next waypoint in
  `Driving`, but means "at the charger" in `ToCharger`.
- **Outputs called from the table.** Actions that only call an output use `call`, such as
  `call<&Outputs::report_failed, Failure::Charging>`. The diagram shows the method and its arguments.
- **Mapping a service response.** `charger/enable` answers with a `success` field. Only a refusal,
  or a call that fails, becomes `ChargerFailed`; the mapper returns an empty `std::optional`
  otherwise.
- **State hooks.** `while_in<OnPatrol>` publishes the current waypoint as feedback every second,
  and `timeout<Charging, ChargingTimedOut>` gives up on a charger that never fills the battery.
- **Node test.** `test_patrol_node` runs the real node against a fake Nav2 and a fake charger. It
  checks that the node drives the route and succeeds, that it charges and then carries on to the
  same waypoint, that a refusing charger aborts the patrol, and that an empty route is rejected.

### Demo

See the patrol run in [Lichtblick](https://github.com/lichtblick-suite/lichtblick), without a robot
or Nav2:

![The patrol demo in Lichtblick](../doc/patrol_demo.png)

```sh
ros2 launch sml_ros2_examples patrol_demo.launch.py
```

This starts the patrol node, a `simulated_robot` that drives, uses up its battery and charges, and
the bridge to Lichtblick. A new patrol starts shortly after each one ends.

1. Install the [panel](../sml_ros2_panel/README.md).
2. In Lichtblick, open **Layouts** and import `config/patrol_demo.json`.
3. Open a **Foxglove WebSocket** connection to `ws://localhost:8765`.

It shows the state machine, the robot and its charger, a timeline of the states, and the battery.

| Name | Type | |
| --- | --- | --- |
| `patrol` | `nav2_msgs/FollowWaypoints` | action it offers |
| `battery_state` | `sensor_msgs/BatteryState` | in |
| `navigate_to_pose` | `nav2_msgs/NavigateToPose` | action it calls |
| `charger/enable` | `std_srvs/SetBool` | service it calls |

Parameters: `low_level` (0.2), `full_level` (0.95), `charger.x`, `charger.y`, `charger.yaw`
(0.0), `charger.frame_id` (`map`), `charger_timeout` (5.0 s), `charging_timeout` (3600.0 s).

A patrol drives its route once, from the first waypoint. Goals that ask for loops or a later start
are rejected, as are goals without waypoints.
