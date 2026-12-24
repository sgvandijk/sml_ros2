import type { Immutable, PanelExtensionContext, RenderState } from "@foxglove/extension";

import { replaceAnimated } from "./animate";
import { drawFocus, type Drawing } from "./focus";
import { buildGraph, type Graph } from "./graph";
import {
  findMachines,
  type MachineTopics,
  type StateEntry,
  type StateMachineDiagram,
  type StateMachineStatus,
  type Time,
  type Topic,
} from "./messages";
import { drawOverview } from "./overview";
import { STYLE } from "./style";
import { formatDuration, secondsBetween } from "./time";

type Settings = {
  // Namespace of the machine to show; the first one found if unset
  machine?: string;
  view: "focus" | "overview";
  follow: boolean;
};

export function initPanel(context: PanelExtensionContext): () => void {
  const panel = new Panel(context);
  return () => {
    panel.close();
  };
}

// A focus drawing is scaled down to this at most, before the neighbours go
const SMALLEST_SCALE = 0.75;

class Panel {
  #context: PanelExtensionContext;
  #settings: Settings;
  #resizes: ResizeObserver;

  #machines: MachineTopics[] = [];
  #shown?: MachineTopics;
  #graph?: Graph;
  #entries?: StateEntry[];
  #now?: Time;
  #overview?: Drawing;

  #root = document.createElement("div");
  #bar = document.createElement("div");
  #view = document.createElement("div");
  #svg?: SVGSVGElement;

  constructor(context: PanelExtensionContext) {
    this.#context = context;
    const saved = context.initialState as Partial<Settings> | undefined;
    this.#settings = { view: "focus", follow: false, ...saved };

    const style = document.createElement("style");
    style.textContent = STYLE;
    this.#root.className = "sml";
    this.#bar.className = "bar";
    this.#view.className = "view";
    this.#root.append(style, this.#bar, this.#view);
    context.panelElement.append(this.#root);

    this.#resizes = new ResizeObserver(() => {
      this.#draw();
    });
    this.#resizes.observe(this.#view);

    context.onRender = (state, done) => {
      this.#update(state);
      done();
    };
    context.watch("topics");
    context.watch("currentFrame");
    context.watch("didSeek");
    context.watch("currentTime");
    context.watch("colorScheme");
    this.#drawBar();
    this.#draw();
  }

  close(): void {
    this.#resizes.disconnect();
    this.#root.remove();
  }

  #update(state: Immutable<RenderState>): void {
    this.#root.classList.toggle("dark", state.colorScheme === "dark");
    this.#now = state.currentTime;
    if (state.topics) {
      this.#machines = findMachines(state.topics as readonly Topic[]);
      this.#select();
    }
    let changed = false;
    if (state.didSeek === true) {
      // The states from before the jump no longer hold
      this.#entries = undefined;
      changed = true;
    }
    for (const { topic, message } of state.currentFrame ?? []) {
      if (topic === this.#shown?.diagram) {
        this.#setDiagram(message as StateMachineDiagram);
        changed = true;
      } else if (topic === this.#shown?.status) {
        this.#entries = (message as StateMachineStatus).entries;
        changed = true;
      }
    }
    if (changed) {
      this.#draw();
    }
    this.#drawTimes();
  }

  // Follows the settings and the available topics
  #select(): void {
    const { machine } = this.#settings;
    const selected = this.#machines.find(({ name }) => name === machine) ?? this.#machines[0];
    if (selected?.name !== this.#shown?.name) {
      this.#shown = selected;
      this.#graph = undefined;
      this.#entries = undefined;
      this.#overview = undefined;
      const topics = selected ? [selected.diagram, selected.status] : [];
      this.#context.subscribe(topics.map((topic) => ({ topic })));
      this.#context.setDefaultPanelTitle(selected?.name);
      this.#draw();
    }
    this.#drawBar();
  }

  #setDiagram(diagram: StateMachineDiagram): void {
    const graph = buildGraph(diagram);
    this.#graph = graph;
    this.#overview = undefined;
    drawOverview(graph)
      .then((overview) => {
        if (this.#graph === graph) {
          this.#overview = overview;
          this.#draw();
        }
      })
      .catch((error: unknown) => {
        console.error("Could not lay out the state machine", error);
      });
  }

  #save(settings: Partial<Settings>): void {
    this.#settings = { ...this.#settings, ...settings };
    this.#context.saveState(this.#settings);
    this.#drawBar();
  }

  #drawBar(): void {
    const { view, follow } = this.#settings;
    const button = (text: string, pressed: boolean, settings: Partial<Settings>) => {
      const element = document.createElement("button");
      element.type = "button";
      element.textContent = text;
      element.setAttribute("aria-pressed", `${pressed}`);
      element.onclick = () => {
        this.#save(settings);
        this.#draw();
      };
      return element;
    };
    this.#bar.replaceChildren(
      this.#machinePicker(),
      ...(view === "overview" ? [button("Follow", follow, { follow: !follow })] : []),
      button("Focus", view === "focus", { view: "focus" }),
      button("Whole machine", view === "overview", { view: "overview" }),
    );
  }

  #machinePicker(): HTMLElement {
    if (this.#machines.length < 2) {
      const name = document.createElement("span");
      name.textContent = this.#shown?.name ?? "";
      name.className = "machine";
      return name;
    }
    const picker = document.createElement("select");
    picker.className = "machine";
    picker.setAttribute("aria-label", "State machine");
    picker.append(...this.#machines.map(({ name }) => new Option(name)));
    picker.value = this.#shown?.name ?? "";
    picker.onchange = () => {
      this.#save({ machine: picker.value });
      this.#select();
    };
    return picker;
  }

  #draw(): void {
    const notice = this.#notice();
    if (notice != undefined) {
      this.#svg = undefined;
      const element = document.createElement("p");
      element.className = "notice";
      element.textContent = notice;
      this.#view.replaceChildren(element);
      return;
    }
    if (this.#settings.view === "overview") {
      this.#drawOverview();
    } else {
      this.#drawFocus();
    }
    this.#drawTimes();
  }

  #notice(): string | undefined {
    if (!this.#shown) {
      return "No state machine found. Call sml_ros2::enable_inspection in your node, and check that its ~/state and ~/diagram topics are recorded or forwarded.";
    }
    if (!this.#graph) {
      return `Waiting for ${this.#shown.diagram}. It is published once, so a recording has to start with it.`;
    }
    if (this.#settings.view === "overview") {
      return this.#overview ? undefined : "Laying out the state machine…";
    }
    if (!this.#entries) {
      return `Waiting for ${this.#shown.status}.`;
    }
    return this.#entries.length === 0 ? "The state machine has been reset." : undefined;
  }

  #drawFocus(): void {
    const graph = this.#graph;
    if (!graph) {
      return;
    }
    const entries = this.#entries ?? [];
    const wide = drawFocus(graph, entries, true);
    const fits = this.#view.clientWidth >= wide.width * SMALLEST_SCALE;
    const drawing = fits ? wide : drawFocus(graph, entries, false);
    const kind = fits ? "neighbours" : "rows";
    if (this.#svg?.dataset["kind"] === kind) {
      if (this.#svg.dataset["entries"] !== JSON.stringify(entries)) {
        replaceAnimated(this.#svg, drawing.svg);
      }
    } else {
      this.#svg = this.#createSvg(kind, drawing);
    }
    this.#svg.dataset["entries"] = JSON.stringify(entries);
    const scale = Math.min(1, this.#view.clientWidth / drawing.width);
    this.#setSize(drawing, Math.max(scale, SMALLEST_SCALE));
  }

  #drawOverview(): void {
    const [graph, overview] = [this.#graph, this.#overview];
    if (!graph || !overview) {
      return;
    }
    if (this.#svg?.dataset["kind"] !== "overview") {
      this.#svg = this.#createSvg("overview", overview);
    }
    const { clientWidth, clientHeight } = this.#view;
    const fit = Math.min(1, clientWidth / overview.width, clientHeight / overview.height);
    this.#setSize(overview, this.#settings.follow ? 1 : fit);

    const entries = this.#entries ?? [];
    const active = new Set(entries.map(({ state }) => state));
    const entered = new Set(
      entries.flatMap(({ state, source, event }) =>
        graph.transitions
          .filter((t) => t.source === source && t.target === state && t.event === event)
          .map(({ id }) => `${id}`),
      ),
    );
    for (const card of this.#svg.querySelectorAll("[data-card]")) {
      card.classList.toggle("active", active.has(card.getAttribute("data-card") ?? ""));
    }
    for (const element of this.#svg.querySelectorAll("[data-transition]")) {
      const id = element.getAttribute("data-transition") ?? "";
      element.classList.toggle("entered", entered.has(id));
    }
    if (this.#settings.follow) {
      this.#scrollToActive();
    }
  }

  // To the innermost active state of the first region
  #scrollToActive(): void {
    const first = this.#entries?.[0]?.state;
    const states = (this.#entries ?? []).map(({ state }) => state);
    const innermost = states
      .filter((state) => state === first || state.startsWith(`${first}/`))
      .at(-1);
    const box =
      innermost && this.#svg?.querySelector(`[data-card="${CSS.escape(innermost)}"] .box`);
    if (box) {
      const at = (name: string) => Number(box.getAttribute(name));
      this.#view.scrollTo({
        left: at("x") + at("width") / 2 - this.#view.clientWidth / 2,
        top: at("y") + at("height") / 2 - this.#view.clientHeight / 2,
        behavior: "smooth",
      });
    }
  }

  #createSvg(kind: string, { svg, width, height }: Drawing): SVGSVGElement {
    const element = document.createElementNS("http://www.w3.org/2000/svg", "svg");
    element.dataset["kind"] = kind;
    element.setAttribute("viewBox", `0 0 ${width} ${height}`);
    element.innerHTML = svg;
    this.#view.replaceChildren(element);
    return element;
  }

  #setSize({ width, height }: Drawing, scale: number): void {
    this.#svg?.setAttribute("width", `${width * scale}`);
    this.#svg?.setAttribute("height", `${height * scale}`);
  }

  // How long each state has been active
  #drawTimes(): void {
    const since = new Map(this.#entries?.map((entry) => [entry.state, entry.since]));
    for (const element of this.#svg?.querySelectorAll("[data-time]") ?? []) {
      const start = since.get(element.getAttribute("data-time") ?? "");
      element.textContent =
        start && this.#now ? formatDuration(secondsBetween(start, this.#now)) : "";
    }
  }
}
