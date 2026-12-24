import { expect, test } from "vitest";

import { buildGraph, forwardTransitions, repeatedTransitions } from "../src/graph";
import { diagram } from "./diagram";

const graph = buildGraph(diagram);

test("nests states in their composite state and splits them by region", () => {
  const names = graph.regions.map((region) => region.map(({ name }) => name));
  const inner = graph.states.get("Delivering")?.regions[0]?.map(({ name }) => name);

  expect(names).toEqual([
    ["Idle", "Delivering", "Manual", "Charging"],
    ["Clear", "Halted"],
  ]);
  expect(inner).toEqual(["Loading", "Driving"]);
});

test("keeps transitions that stay in the state apart from those that leave it", () => {
  const idle = graph.states.get("Idle");

  expect(idle?.internal.map(({ label }) => label)).toEqual([
    "OrderReceived [!Battery::is_ok] / reject_order",
  ]);
  expect(idle?.outgoing.map(({ label }) => label)).toEqual([
    "OrderReceived [Battery::is_ok] / accept_order",
    "TookOver",
  ]);
});

test("names only transitions that three or more states share", () => {
  const repeated = repeatedTransitions(graph);

  const named = graph.transitions.filter(({ id }) => repeated.has(id));
  expect(named.map(({ source, target }) => `${source} > ${target}`)).toEqual([
    "Idle > Manual",
    "Delivering > Manual",
    "Charging > Manual",
  ]);
});

test("does not count transitions back to an earlier state as forward", () => {
  const forward = forwardTransitions(graph);

  const back = graph.transitions.filter(({ id }) => !forward.has(id));
  expect(back.map(({ source, target }) => `${source} > ${target}`)).toEqual([
    "Charging > Idle",
    "Manual > Idle",
    "Halted > Clear",
  ]);
});
