import {
  HEADER,
  MARKERS,
  ROW,
  cardHeight,
  drawCard,
  escape,
  headerWidth,
  nameWidth,
  rowWidth,
  textWidth,
  type Box,
  type Row,
} from "./card";
import { nameOf, type Graph, type State } from "./graph";
import type { StateEntry } from "./messages";

// The focus view: every active state as a card, with where it was entered from
// and where it can go. With neighbours, those are boxes on its left and right;
// without, they are rows in the card.

export type Drawing = { svg: string; width: number; height: number };

const MARGIN = 12;
const PADDING = 18;
const REGION_GAP = 26;
const SOURCE_GAP = 36;
const TARGET_GAP = 52;
const TARGET_STEP = 30;

export function drawFocus(graph: Graph, entries: StateEntry[], neighbours: boolean): Drawing {
  const layout = new FocusLayout(graph, entries, neighbours);
  let y = MARGIN;
  for (const region of graph.regions) {
    layout.drawRegion(region, MARGIN, y);
    y += layout.regionSize(region).height + REGION_GAP;
  }
  const width = Math.max(...graph.regions.map((region) => layout.regionSize(region).width));
  return layout.finish(width + 2 * MARGIN, y - REGION_GAP + MARGIN);
}

type Size = { width: number; height: number };

class FocusLayout {
  #entries: Map<string, StateEntry>;
  #neighbours: boolean;
  #sourceWidth: number;
  #targetWidth: number;
  #cards: string[] = [];
  #lines: string[] = [];
  #boxes: string[] = [];

  constructor(graph: Graph, entries: StateEntry[], neighbours: boolean) {
    this.#entries = new Map(entries.map((entry) => [entry.state, entry]));
    this.#neighbours = neighbours;
    const widest = (widths: number[]) => Math.max(0, ...widths) + 20;
    const names = [...graph.states.values()].map(({ name }) => nameWidth(name));
    this.#targetWidth = widest(names);
    this.#sourceWidth = widest([...names, ...graph.transitions.map((t) => textWidth(t.event))]);
  }

  finish(width: number, height: number): Drawing {
    const content = [MARKERS, ...this.#cards, ...this.#lines, ...this.#boxes].join("");
    return { svg: content, width, height };
  }

  // Room for the largest state of the region, whichever is active, so nothing
  // moves when another part of the machine changes
  regionSize(region: State[]): Size {
    const sizes = region.map((state) => this.#size(state));
    return {
      width: Math.max(...sizes.map((size) => size.width)),
      height: Math.max(...sizes.map((size) => size.height)),
    };
  }

  drawRegion(region: State[], x: number, y: number): void {
    const active = region.find((state) => this.#entries.has(state.path));
    if (active) {
      this.#draw(active, x, y);
    }
  }

  #size(state: State): Size {
    const card = this.#cardSize(state);
    if (!this.#neighbours) {
      return card;
    }
    const targets = targetsOf(state).length;
    return {
      width: this.#sourceWidth + SOURCE_GAP + card.width + TARGET_GAP + this.#targetWidth,
      height: Math.max(card.height, this.#targetsTop(state) + targets * TARGET_STEP),
    };
  }

  #cardSize(state: State): Size {
    const rows = this.#rows(state);
    const inner = state.regions.map((region) => this.regionSize(region));
    const own = cardHeight(rows.length);
    return {
      width: Math.max(
        headerWidth(state.name),
        ...rows.map(rowWidth),
        ...inner.map((size) => size.width + 2 * PADDING),
      ),
      height: inner.reduce((height, size) => height + size.height + PADDING, own),
    };
  }

  #rows(state: State): Row[] {
    const entry = this.#entries.get(state.path);
    const rows: Row[] = state.internal.map(({ label }) => ({
      kind: "internal",
      lead: "",
      rest: label,
    }));
    for (const { id, event, label, target } of state.outgoing) {
      const rest = label.slice(event.length).trimStart();
      const row: Row = { kind: "transition", lead: event, rest, id };
      rows.push(this.#neighbours ? row : { ...row, target: nameOf(target) });
    }
    if (this.#neighbours) {
      return rows;
    }
    // Always present, so the card keeps its size
    const entered: Row = entry?.source
      ? {
          kind: "incoming",
          lead: `← ${entry.event}`,
          rest: `from ${nameOf(entry.source)}`,
          highlighted: true,
        }
      : { kind: "internal", lead: "", rest: "initial state" };
    return [entered, ...rows];
  }

  #draw(state: State, x: number, y: number): void {
    const size = this.#cardSize(state);
    const box: Box = { ...size, x: x + (this.#neighbours ? this.#sourceWidth + SOURCE_GAP : 0), y };
    const rows = this.#rows(state);
    this.#cards.push(drawCard(state, box, rows, true));
    if (this.#neighbours) {
      this.#drawSource(state, x, box);
      this.#drawTargets(state, box);
    }
    let innerY = y + cardHeight(rows.length) + PADDING / 2;
    for (const region of state.regions) {
      this.drawRegion(region, box.x + PADDING, innerY);
      innerY += this.regionSize(region).height + PADDING;
    }
  }

  #drawSource(state: State, x: number, card: Box): void {
    const entry = this.#entries.get(state.path);
    if (!entry?.source) {
      return;
    }
    const { y } = card;
    const width = this.#sourceWidth;
    this.#boxes
      .push(`<g class="neighbour" data-source="${escape(entry.source)}" data-of="${escape(state.path)}">
      <rect class="box" x="${x}" y="${y}" width="${width}" height="38" rx="6"/>
      <text class="name" x="${x + 9}" y="${y + 16}">${escape(nameOf(entry.source))}</text>
      <g class="entered"><text x="${x + 9}" y="${y + 31}"><tspan class="lead">${escape(entry.event)}</tspan></text></g>
    </g>`);
    this.#lines.push(
      `<path class="line entered" data-of="${escape(state.path)}" d="M${x + width} ${y + 13}H${card.x - 1}"/>`,
    );
  }

  #drawTargets(state: State, card: Box): void {
    const right = card.x + card.width;
    const x = right + TARGET_GAP;
    const targets = targetsOf(state);
    const yOf = (target: string) =>
      card.y + this.#targetsTop(state) + targets.indexOf(target) * TARGET_STEP;
    for (const target of targets) {
      this.#boxes
        .push(`<g class="neighbour" data-target="${escape(target)}" data-of="${escape(state.path)}">
        <rect class="box" x="${x}" y="${yOf(target)}" width="${this.#targetWidth}" height="24" rx="6"/>
        <text class="name" x="${x + 9}" y="${yOf(target) + 16}">${escape(nameOf(target))}</text>
      </g>`);
    }
    state.outgoing.forEach(({ id, target }, i) => {
      const from = card.y + HEADER + (state.internal.length + i) * ROW + 10;
      const to = yOf(target) + 12;
      // Lower rows turn first, so that lines don't cross
      const turn =
        right + 8 + ((state.outgoing.length - 1 - i) * (TARGET_GAP - 20)) / state.outgoing.length;
      this.#lines.push(
        `<path class="line" data-of="${escape(state.path)}" data-transition="${id}" d="M${right} ${from}H${turn}V${to}H${x - 1}"/>`,
      );
    });
  }

  // Level with the first transition of the card
  #targetsTop(state: State): number {
    return HEADER + state.internal.length * ROW - 2;
  }
}

function targetsOf(state: State): string[] {
  return [...new Set(state.outgoing.map(({ target }) => target))];
}
