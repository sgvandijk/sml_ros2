import ELK, { type ElkExtendedEdge, type ElkNode, type ElkPoint } from "elkjs/lib/elk.bundled.js";

import {
  HEADER,
  MARKERS,
  ROW,
  cardHeight,
  drawCard,
  headerWidth,
  rowWidth,
  type Row,
} from "./card";
import type { Drawing } from "./focus";
import {
  forwardTransitions,
  nameOf,
  repeatedTransitions,
  type Graph,
  type State,
  type Transition,
} from "./graph";

// The whole machine, with every state as a card. A transition's line starts at
// its row. Repeated transitions are named at both ends instead.

const LAYOUT = {
  "elk.algorithm": "layered",
  "elk.direction": "RIGHT",
  "elk.edgeRouting": "ORTHOGONAL",
  "elk.hierarchyHandling": "INCLUDE_CHILDREN",
  "elk.padding": "[top=14,left=14,bottom=14,right=14]",
  "elk.spacing.nodeNode": "26",
  "elk.spacing.edgeNode": "16",
  "elk.spacing.edgeEdge": "11",
  "elk.layered.spacing.nodeNodeBetweenLayers": "46",
  "elk.layered.spacing.edgeEdgeBetweenLayers": "11",
  "elk.layered.spacing.edgeNodeBetweenLayers": "16",
  "elk.layered.nodePlacement.strategy": "NETWORK_SIMPLEX",
  "elk.layered.cycleBreaking.strategy": "GREEDY",
};

export async function drawOverview(graph: Graph): Promise<Drawing> {
  const layout = new OverviewLayout(graph);
  const elk = new ELK();
  let width = 0;
  let height = 0;
  for (const region of graph.regions) {
    const root = await elk.layout(layout.describe(region));
    layout.draw(root, height);
    width = Math.max(width, root.width ?? 0);
    height += root.height ?? 0;
  }
  return { svg: layout.finish(), width, height };
}

class OverviewLayout {
  #graph: Graph;
  #repeated: Set<number>;
  #forward: Set<number>;
  #composites: string[] = [];
  #lines: string[] = [];
  #cards: string[] = [];

  constructor(graph: Graph) {
    this.#graph = graph;
    this.#repeated = repeatedTransitions(graph);
    this.#forward = forwardTransitions(graph);
  }

  finish(): string {
    return [MARKERS, ...this.#composites, ...this.#lines, ...this.#cards].join("");
  }

  describe(region: State[]): ElkNode {
    const inRegion = new Set(region.flatMap(withDescendants));
    const edges = this.#graph.transitions
      .filter((t) => this.#isDrawn(t) && inRegion.has(t.source))
      .map((t) => ({
        id: `${t.id}`,
        sources: [`out ${t.id}`],
        targets: [`in ${t.target}`],
        layoutOptions: { "elk.layered.priority.direction": this.#forward.has(t.id) ? "10" : "0" },
      }));
    return {
      id: "root",
      layoutOptions: LAYOUT,
      children: region.map((state) => this.#describeState(state)),
      edges,
    };
  }

  #isDrawn({ id, target }: Transition): boolean {
    return !this.#repeated.has(id) && this.#graph.states.has(target);
  }

  #describeState(state: State): ElkNode {
    const rows = this.#rows(state);
    const width = Math.max(headerWidth(state.name), ...rows.map(rowWidth));
    const height = cardHeight(rows.length);
    const composite = state.regions.length > 0;
    const outgoing = rows.flatMap(({ kind, id }, i) => {
      const transition =
        kind === "transition" ? state.outgoing.find((t) => t.id === id) : undefined;
      return transition && this.#isDrawn(transition) ? [{ id: `out ${id}`, y: rowMiddle(i) }] : [];
    });
    const port = (id: string, side: string, x: number, y: number, index: number) => ({
      id,
      // The width of a composite state is up to the layout
      ...(composite ? {} : { x, y }),
      layoutOptions: { "elk.port.side": side, "elk.port.index": `${index}` },
    });
    return {
      id: state.path,
      width,
      height,
      ports: [
        ...outgoing.map(({ id, y }, i) => port(id, "EAST", width, y, i)),
        port(`in ${state.path}`, "WEST", 0, HEADER / 2, outgoing.length),
      ],
      layoutOptions: composite
        ? {
            "elk.portConstraints": "FIXED_ORDER",
            "elk.padding": `[top=${height + 16},left=26,bottom=20,right=26]`,
            "elk.nodeSize.constraints": "MINIMUM_SIZE PORTS",
            "elk.nodeSize.minimum": `(${width},${height})`,
          }
        : { "elk.portConstraints": "FIXED_POS" },
      children: state.regions.flat().map((child) => this.#describeState(child)),
    };
  }

  #rows(state: State): Row[] {
    const incoming = new Map<string, string[]>();
    for (const { id, event, source, target } of this.#graph.transitions) {
      if (target === state.path && this.#repeated.has(id)) {
        incoming.set(event, [...(incoming.get(event) ?? []), nameOf(source)]);
      }
    }
    return [
      ...[...incoming].map(([event, sources]): Row => ({
        kind: "incoming",
        lead: `← ${event}`,
        rest: `from ${sources.join(", ")}`,
      })),
      ...state.internal.map(({ label }): Row => ({ kind: "internal", lead: "", rest: label })),
      ...state.outgoing.map((transition): Row => {
        const { id, event, label, target } = transition;
        const row: Row = {
          kind: "transition",
          lead: event,
          rest: label.slice(event.length).trimStart(),
          id,
        };
        // The lines of a composite state don't start at its rows
        const named = !this.#isDrawn(transition) || state.regions.length > 0;
        return named ? { ...row, target: nameOf(target) } : row;
      }),
    ];
  }

  draw(root: ElkNode, top: number): void {
    const origins = new Map([["root", { x: 0, y: top }]]);
    const drawNode = (node: ElkNode, origin: ElkPoint) => {
      const { x = 0, y = 0, width = 0, height = 0 } = node;
      const box = { x: origin.x + x, y: origin.y + y, width, height };
      origins.set(node.id, box);
      const state = this.#graph.states.get(node.id);
      if (state) {
        const list = state.regions.length > 0 ? this.#composites : this.#cards;
        list.push(drawCard(state, box, this.#rows(state), false));
      }
      node.children?.forEach((child) => {
        drawNode(child, box);
      });
    };
    root.children?.forEach((child) => {
      drawNode(child, { x: 0, y: top });
    });
    for (const edge of edgesOf(root)) {
      const origin = origins.get(edge.container ?? "root") ?? { x: 0, y: top };
      for (const { startPoint, bendPoints = [], endPoint } of edge.sections ?? []) {
        const points = [startPoint, ...bendPoints, endPoint].map(({ x, y }) => ({
          x: x + origin.x,
          y: y + origin.y,
        }));
        this.#lines.push(
          `<path class="line" data-transition="${edge.id}" d="${roundedPath(points)}"/>`,
        );
      }
    }
  }
}

function withDescendants(state: State): string[] {
  return [state.path, ...state.regions.flat().flatMap(withDescendants)];
}

function rowMiddle(row: number): number {
  return HEADER + row * ROW + ROW / 2;
}

type LaidOutEdge = ElkExtendedEdge & { container?: string };

function edgesOf(node: ElkNode): LaidOutEdge[] {
  return [...((node.edges ?? []) as LaidOutEdge[]), ...(node.children ?? []).flatMap(edgesOf)];
}

function roundedPath(points: ElkPoint[]): string {
  const towards = (from: ElkPoint, to: ElkPoint) => {
    const length = Math.hypot(to.x - from.x, to.y - from.y) || 1;
    const radius = Math.min(5, length / 2);
    const at = (a: number, b: number) => a + ((b - a) / length) * radius;
    return `${at(from.x, to.x)} ${at(from.y, to.y)}`;
  };
  return points
    .map((point, i) => {
      const [before, after] = [points[i - 1], points[i + 1]];
      if (!before) {
        return `M${point.x} ${point.y}`;
      }
      return after
        ? `L${towards(point, before)}Q${point.x} ${point.y} ${towards(point, after)}`
        : `L${point.x} ${point.y}`;
    })
    .join("");
}
