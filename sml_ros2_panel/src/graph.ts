import type { DiagramTransition, StateMachineDiagram } from "./messages";

export type Transition = DiagramTransition & {
  id: number;
  // Its event, guard and action as in the table: `Go [IsReady] / Drive`
  label: string;
};

export type State = {
  path: string;
  name: string;
  region: number;
  initial: boolean;
  // The states of a composite state, one list per parallel region
  regions: State[][];
  // Entry and exit actions, and events handled without leaving the state
  internal: Transition[];
  outgoing: Transition[];
};

export type Graph = {
  // The outermost states, one list per parallel region
  regions: State[][];
  states: Map<string, State>;
  transitions: Transition[];
};

export function buildGraph(diagram: StateMachineDiagram): Graph {
  const states = new Map<string, State>();
  for (const { path, region, initial } of diagram.states) {
    const name = nameOf(path);
    states.set(path, { path, name, region, initial, regions: [], internal: [], outgoing: [] });
  }
  const graph: Graph = { regions: [], states, transitions: [] };
  for (const state of states.values()) {
    const siblings = (states.get(parentOf(state.path)) ?? graph).regions;
    (siblings[state.region] ??= []).push(state);
  }
  diagram.transitions.forEach((transition, id) => {
    const withLabel = { ...transition, id, label: labelOf(transition) };
    const source = states.get(transition.source);
    if (transition.target === "") {
      source?.internal.push(withLabel);
    } else {
      source?.outgoing.push(withLabel);
      graph.transitions.push(withLabel);
    }
  });
  return graph;
}

export function nameOf(path: string): string {
  // The target of a transition that ends the machine
  return path === "[*]" ? "end" : path.slice(path.lastIndexOf("/") + 1);
}

export function parentOf(path: string): string {
  return path.slice(0, Math.max(path.lastIndexOf("/"), 0));
}

function labelOf({ event, guard, action }: DiagramTransition): string {
  return [event, guard && `[${guard}]`, action && `/ ${action}`].filter(Boolean).join(" ");
}

// Transitions to name in their states instead of drawing them: the same event
// leading to the same state from several others. Their lines are what makes a
// large diagram hard to follow.
export function repeatedTransitions(graph: Graph): Set<number> {
  const groups = new Map<string, number[]>();
  for (const { event, target, id } of graph.transitions) {
    const key = `${event} ${target}`;
    groups.set(key, [...(groups.get(key) ?? []), id]);
  }
  return new Set([...groups.values()].filter((ids) => ids.length >= 3).flat());
}

// Transitions found walking from the initial states, without those that lead
// back. A layout that keeps their direction starts at the initial state.
export function forwardTransitions(graph: Graph): Set<number> {
  const forward = new Set<number>();
  const seen = new Set<string>();
  const walk = (state: State | undefined, walked: string[]) => {
    if (!state || seen.has(state.path)) {
      return;
    }
    seen.add(state.path);
    const path = [...walked, state.path];
    state.regions.forEach((region) => {
      walk(initialOf(region), path);
    });
    for (const { id, target } of state.outgoing) {
      if (!path.includes(target)) {
        forward.add(id);
        walk(graph.states.get(target), path);
      }
    }
  };
  graph.regions.forEach((region) => {
    walk(initialOf(region), []);
  });
  return forward;
}

function initialOf(region: State[]): State | undefined {
  return region.find((state) => state.initial);
}
