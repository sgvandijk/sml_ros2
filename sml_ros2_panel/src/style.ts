export const STYLE = `
.sml { --bg: #fff; --text: #17212b; --muted: #5a6671; --line: #7a8896; --border: #5b6b7c;
  --card: #fff; --composite: #f3f6f9; --header: #e3e9ef; --target: #0b62a8;
  --active: #0b7a4b; --active-header: #bfe8d3; --entered: #c9430c;
  display: flex; flex-direction: column; height: 100%; background: var(--bg); color: var(--text);
  font: 12px system-ui, sans-serif; }
.sml.dark { --bg: #15151a; --text: #e6ebf0; --muted: #a3aebb; --line: #7f8d9c; --border: #6b7a8a;
  --card: #1f252c; --composite: #1a1f25; --header: #2c353f; --target: #7cbcf2;
  --active: #48c78e; --active-header: #1f5a40; --entered: #ff8a57; }
.sml .bar { display: flex; flex-wrap: wrap; gap: 6px; align-items: center; padding: 6px 8px;
  border-bottom: 1px solid var(--header); }
.sml .bar button, .sml .bar select { font: inherit; color: inherit; background: var(--card);
  border: 1px solid var(--border); border-radius: 4px; padding: 3px 8px; cursor: pointer; }
.sml .bar button[aria-pressed="true"] { background: var(--active-header); border-color: var(--active); }
.sml .bar .machine { font-weight: 600; margin-right: 6px; }
.sml .bar [role="group"] { display: flex; }
.sml .bar [role="group"] button { border-radius: 4px 0 0 4px; }
.sml .bar [role="group"] button + button { border-radius: 0 4px 4px 0; margin-left: -1px; }
.sml .bar label { display: flex; align-items: center; gap: 4px; cursor: pointer; }
.sml [hidden] { display: none !important; }
.sml .hint { margin: 4px 12px 12px; color: var(--muted); }
.sml .view { flex: 1; min-height: 0; overflow: auto; }
.sml .notice { padding: 16px; max-width: 60ch; line-height: 1.5; color: var(--muted); }
.sml svg { display: block; font: 11px "DejaVu Sans Mono", Menlo, Consolas, monospace; }
.sml .box { fill: var(--card); stroke: var(--border); }
.sml .composite > .box { fill: var(--composite); }
.sml .neighbour > .box { stroke-dasharray: 4 3; }
.sml .header { fill: var(--header); }
.sml .active > .box { stroke: var(--active); stroke-width: 2.5; }
.sml .active > .header { fill: var(--active-header); }
.sml svg text, .sml .initial { fill: var(--text); }
.sml svg .name { font-size: 12px; font-weight: 700; }
.sml svg .time, .sml svg .internal text { fill: var(--muted); }
.sml svg .internal text { font-style: italic; }
.sml svg .target, .sml svg .incoming text { fill: var(--target); }
.sml svg .target, .sml svg .incoming .lead { font-weight: 700; }
.sml .line { fill: none; stroke: var(--line); stroke-width: 1.2; marker-end: url(#arrow-line); }
.sml .line.entered { stroke: var(--entered); stroke-width: 2.6; marker-end: url(#arrow-entered); }
.sml svg .entered text { fill: var(--entered); font-weight: 700; }
.sml .line-arrow { fill: var(--line); stroke: none; }
.sml .entered-arrow { fill: var(--entered); stroke: none; }
`;
