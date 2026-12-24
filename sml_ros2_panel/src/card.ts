import type { State } from "./graph";

// Sizes that both views share. Text is monospace, so its width follows from
// its length.
export const ROW = 20;
export const HEADER = 26;
const CHARACTER = 6.7;

export function textWidth(text: string): number {
  return Math.ceil(text.length * CHARACTER);
}

export type Row = {
  // `internal` rows are actions and events that stay in the state
  kind: "transition" | "internal" | "incoming";
  // The part to emphasise, usually an event
  lead: string;
  rest: string;
  // Name of the state it leads to, shown at the end of the row
  target?: string;
  // The transition it belongs to
  id?: number;
  highlighted?: boolean;
};

export function rowWidth({ lead, rest, target }: Row): number {
  return textWidth(`${lead} ${rest}`) + (target ? textWidth(`→ ${target}`) + 16 : 0) + 24;
}

// Names are bold and slightly larger than other text
export function nameWidth(name: string): number {
  return textWidth(name) * 1.1;
}

export function headerWidth(name: string): number {
  // Leaves room for the initial state's dot and the time in the state
  return nameWidth(name) + 96;
}

export function cardHeight(rows: number): number {
  return HEADER + rows * ROW + (rows > 0 ? 6 : 0);
}

export type Box = { x: number; y: number; width: number; height: number };

export function drawCard(state: State, box: Box, rows: Row[], active: boolean): string {
  const { x, y, width, height } = box;
  const classes = ["card", active && "active", state.regions.length > 0 && "composite"];
  const nameAt = x + (state.initial ? 22 : 10);
  return `<g class="${classes.filter(Boolean).join(" ")}" data-card="${escape(state.path)}">
    <rect class="box" x="${x}" y="${y}" width="${width}" height="${height}" rx="6"/>
    <path class="header" d="M${x} ${y + HEADER}v-20a6 6 0 0 1 6-6h${width - 12}a6 6 0 0 1 6 6v20z"/>
    ${state.initial ? `<circle class="initial" cx="${x + 12}" cy="${y + 13}" r="4"/>` : ""}
    <text class="name" x="${nameAt}" y="${y + 17.5}">${escape(state.name)}</text>
    <text class="time" data-time="${escape(state.path)}" text-anchor="end" x="${x + width - 10}" y="${y + 17}"></text>
    ${rows.map((row, i) => drawRow(row, x, y + HEADER + i * ROW + 14, width)).join("")}
  </g>`;
}

function drawRow(row: Row, x: number, y: number, width: number): string {
  const { kind, lead, rest, target, id, highlighted } = row;
  const attributes = `class="${kind}${highlighted ? " entered" : ""}" ${id != undefined ? `data-transition="${id}"` : ""}`;
  return `<g ${attributes}>
    <text x="${x + 10}" y="${y}"><tspan class="lead">${escape(lead)}</tspan> ${escape(rest)}</text>
    ${target ? `<text class="target" text-anchor="end" x="${x + width - 10}" y="${y}">→ ${escape(target)}</text>` : ""}
  </g>`;
}

export function escape(text: string): string {
  const entities: Record<string, string> = {
    "&": "&amp;",
    "<": "&lt;",
    ">": "&gt;",
    '"': "&quot;",
  };
  return text.replace(/[&<>"]/g, (character) => entities[character] ?? character);
}

export const MARKERS = `<defs>${["line", "entered"]
  .map(
    (name) =>
      `<marker id="arrow-${name}" class="arrow ${name}-arrow" viewBox="0 0 8 8" refX="7.5" refY="4" markerWidth="7" markerHeight="7" markerUnits="userSpaceOnUse" orient="auto"><path d="M0 0L8 4L0 8z"/></marker>`,
  )
  .join("")}</defs>`;
