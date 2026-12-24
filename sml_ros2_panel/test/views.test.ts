// @vitest-environment jsdom
import { expect, test } from "vitest";

import { drawFocus, type Drawing } from "../src/focus";
import { buildGraph } from "../src/graph";
import type { StateEntry } from "../src/messages";
import { drawOverview } from "../src/overview";
import { diagram } from "./diagram";

const graph = buildGraph(diagram);

const loading = [
  entry("Delivering", "Idle", "OrderReceived"),
  entry("Delivering/Loading", "", "OrderReceived"),
  entry("Clear", "Halted", "PathClear"),
];
const halted = [
  entry("Manual", "Delivering", "TookOver"),
  entry("Halted", "Clear", "ObstacleClose"),
];

function entry(state: string, source: string, event: string): StateEntry {
  return { state, source, event, since: { sec: 0, nsec: 0 } };
}

function parse({ svg }: Drawing): Element {
  const element = document.createElement("div");
  element.innerHTML = `<svg>${svg}</svg>`;
  return element;
}

function all(element: Element, attribute: string): (string | null)[] {
  return [...element.querySelectorAll(`[${attribute}]`)].map((e) => e.getAttribute(attribute));
}

test("focus shows every active state with the states before and after it", () => {
  const view = parse(drawFocus(graph, loading, true));

  expect(all(view, "data-card")).toEqual(["Delivering", "Delivering/Loading", "Clear"]);
  expect(all(view, "data-source")).toEqual(["Idle", "Halted"]);
  expect(all(view, "data-target")).toEqual(["Manual", "Charging", "Delivering/Driving", "Halted"]);
});

test("focus without neighbours names them in the rows instead", () => {
  const view = parse(drawFocus(graph, loading, false));

  expect(all(view, "data-target")).toEqual([]);
  const text = view.textContent?.replace(/\s+/g, " ");
  expect(text).toContain("← OrderReceived from Idle");
  expect(text).toContain("→ Charging");
  expect(text).toContain("initial state");
});

test.each([true, false])("focus keeps every region in its place (neighbours: %s)", (neighbours) => {
  const top = (entries: StateEntry[], state: string) =>
    parse(drawFocus(graph, entries, neighbours))
      .querySelector(`[data-card="${state}"] .box`)
      ?.getAttribute("y");

  expect(top(loading, "Clear")).toBeDefined();
  expect(top(halted, "Halted")).toBe(top(loading, "Clear"));
});

test("the overview draws every state, and a line for every transition that is not named", async () => {
  const view = parse(await drawOverview(graph));

  expect(all(view, "data-card").sort()).toEqual([...graph.states.keys()].sort());
  expect(view.querySelectorAll(".line")).toHaveLength(graph.transitions.length - 3);
  const manual = view.querySelector('[data-card="Manual"]')?.textContent?.replace(/\s+/g, " ");
  expect(manual).toContain("← TookOver from Idle, Delivering, Charging");
});

test("text from a message cannot add elements to the panel", () => {
  const evil = buildGraph({
    ...diagram,
    transitions: [{ source: "Idle", target: "", event: "<img src=x>", guard: "", action: "" }],
  });

  const view = parse(drawFocus(evil, [entry("Idle", "", "")], true));

  expect(view.querySelector("img")).toBeNull();
  expect(view.textContent).toContain("<img src=x>");
});
