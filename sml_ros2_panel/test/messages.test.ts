import { expect, test } from "vitest";

import { findMachines } from "../src/messages";

test("finds machines by message type, with either way of writing it", () => {
  const machines = findMachines([
    { name: "/robot/state", schemaName: "sml_ros2_interfaces/msg/StateMachineStatus" },
    { name: "/robot/diagram", schemaName: "sml_ros2_interfaces/msg/StateMachineDiagram" },
    { name: "/door/state", schemaName: "sml_ros2_interfaces/StateMachineStatus" },
    { name: "/door/diagram", schemaName: "sml_ros2_interfaces/StateMachineDiagram" },
    { name: "/other/state", schemaName: "std_msgs/msg/String" },
  ]);

  expect(machines).toEqual([
    { name: "/door", status: "/door/state", diagram: "/door/diagram" },
    { name: "/robot", status: "/robot/state", diagram: "/robot/diagram" },
  ]);
});

test("leaves out machines whose diagram is missing", () => {
  const machines = findMachines([
    { name: "/robot/state", schemaName: "sml_ros2_interfaces/msg/StateMachineStatus" },
  ]);

  expect(machines).toEqual([]);
});
