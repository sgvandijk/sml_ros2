import type { Immutable, PanelExtensionContext, RenderState } from "@foxglove/extension";

import { replaceAnimated } from "./animate";
import { Bar, type Settings } from "./bar";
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

export function initPanel(context: PanelExtensionContext): () => void {
  const panel = new Panel(context);
  return () => {
    panel.close();
  };
}

const DEFAULT_ANIMATION = 0.6;

// A focus drawing is scaled down to this at most, before the neighbours go
const SMALLEST_SCALE = 0.75;

class Panel {
  #context: PanelExtensionContext;
  #settings: Settings;
  #resizes: ResizeObserver;

  #machines: MachineTopics[] = [];
  // Namespace of the machine to show, and its topics while they exist
  #wanted?: string;
  #shown?: MachineTopics;
  #graph?: Graph;
  #entries?: StateEntry[];
  #now?: Time;
  #overview?: Drawing;

  #root = document.createElement("div");
  #bar: Bar;
  #view = document.createElement("div");
  #svg?: SVGSVGElement;

  constructor(context: PanelExtensionContext) {
    this.#context = context;
    const saved = context.initialState as Partial<Settings> | undefined;
    this.#settings = { view: "focus", follow: false, animation: DEFAULT_ANIMATION, ...saved };

    const style = document.createElement("style");
    style.textContent = STYLE;
    this.#root.className = "sml";
    this.#view.className = "view";
    this.#bar = new Bar((settings) => {
      this.#change(settings);
    });
    this.#root.append(style, this.#bar.element, this.#view);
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
    this.#updateBar();
    this.#updateSettingsEditor();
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
    // Stays with the machine it shows: others may come and go, and it may be
    // back itself after its node restarts
    this.#wanted = this.#settings.machine ?? this.#wanted ?? this.#machines[0]?.name;
    const selected = this.#machines.find(({ name }) => name === this.#wanted);
    if (selected?.name !== this.#shown?.name) {
      this.#shown = selected;
      this.#graph = undefined;
      this.#entries = undefined;
      this.#overview = undefined;
      const topics = selected ? [selected.diagram, selected.status] : [];
      this.#context.subscribe(topics.map((topic) => ({ topic })));
      this.#context.setDefaultPanelTitle(this.#wanted);
      this.#draw();
    }
    this.#updateBar();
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

  #change(settings: Partial<Settings>): void {
    this.#settings = { ...this.#settings, ...settings };
    this.#context.saveState(this.#settings);
    this.#updateSettingsEditor();
    this.#select();
    this.#draw();
  }

  // The settings the app shows in its sidebar
  #updateSettingsEditor(): void {
    this.#context.updatePanelSettingsEditor({
      actionHandler: (action) => {
        if (action.action === "update" && action.payload.path.at(-1) === "duration") {
          // Empty when the field is cleared
          const value = action.payload.value as number | undefined;
          this.#change({ animation: Math.max(0, value ?? DEFAULT_ANIMATION) });
        }
      },
      nodes: {
        animation: {
          label: "Animation",
          fields: {
            duration: {
              label: "Duration (s)",
              help: "How long states take to move after a transition. 0 turns animation off.",
              input: "number",
              min: 0,
              step: 0.1,
              value: this.#settings.animation,
            },
          },
        },
      },
    });
  }

  #updateBar(): void {
    const machines = this.#machines.map(({ name }) => name);
    this.#bar.update(this.#settings, machines, this.#wanted ?? "");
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
    if (!this.#shown && this.#wanted) {
      return `Waiting for ${this.#wanted}.${this.#machines.length > 0 ? " Choose another state machine at the top left." : ""}`;
    }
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
        replaceAnimated(this.#svg, drawing.svg, this.#settings.animation);
      }
    } else {
      this.#svg = this.#createSvg(kind, drawing);
      if (!fits) {
        const hint = document.createElement("p");
        hint.className = "hint";
        hint.textContent =
          "Make this panel wider to see the neighbouring states around each state.";
        this.#view.append(hint);
      }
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
        behavior: this.#settings.animation > 0 ? "smooth" : "auto",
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
