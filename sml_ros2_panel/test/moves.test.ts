import { expect, test } from "vitest";

import { drawFocus } from "../src/focus";
import { buildGraph } from "../src/graph";
import { findOrigins, type Kind, type Shape } from "../src/moves";
import { diagram } from "./diagram";

const graph = buildGraph(diagram);

// What a focus drawing shows when `state` was entered from `source`
function shapes(state: string, source: string): Shape[] {
  const entry = { state, source, event: "", since: { sec: 0, nsec: 0 } };
  const { svg } = drawFocus(graph, [entry], true);
  return [...svg.matchAll(/data-(card|source|target)="([^"]*)"(?: data-of="([^"]*)")?/g)].map(
    ([, kind, name = "", of]) => ({ kind: kind as Kind, state: name, of }),
  );
}

function origins(before: Shape[], after: Shape[]): Record<string, string> {
  const found = [...findOrigins(before, after)];
  return Object.fromEntries(found.map(([{ kind, state }, origin]) => [`${kind} ${state}`, origin]));
}

test("the next state grows from its box on the right, and the last one shrinks to the left", () => {
  const moves = origins(shapes("Idle", ""), shapes("Manual", "Idle"));

  expect(moves["card Manual"]).toBe("target Manual");
  expect(moves["source Idle"]).toBe("card Idle");
  // Idle is on both sides, but its card can only go to one
  expect(moves["target Idle"]).toBeUndefined();
});

test("going back, the state grows from the left, and the last one shrinks to the right", () => {
  const moves = origins(shapes("Manual", "Idle"), shapes("Idle", "Manual"));

  expect(moves["card Idle"]).toBe("source Idle");
  expect(moves["target Manual"]).toBe("card Manual");
  expect(moves["source Manual"]).toBeUndefined();
});

test("states that are on screen before and after stay the same shape", () => {
  const moves = origins(shapes("Clear", ""), shapes("Clear", "Halted"));

  expect(moves["card Clear"]).toBe("card Clear");
  expect(moves["target Halted"]).toBe("target Halted");
});
