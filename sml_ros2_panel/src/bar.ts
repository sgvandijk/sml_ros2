export type Settings = {
  // Namespace of the machine to show; the first one found if unset
  machine?: string;
  view: "focus" | "overview";
  // Zooms in on the active state in the overview
  follow: boolean;
  // How long states take to move, in seconds; 0 turns animation off
  animation: number;
};

// The controls above the drawing. The app renders many times per second, so
// they are only changed, never replaced: a click on a control that is replaced
// before the mouse button is released gets lost.
export class Bar {
  element = document.createElement("div");
  #name = document.createElement("span");
  #picker = document.createElement("select");
  #focus = document.createElement("button");
  #overview = document.createElement("button");
  #followLabel = document.createElement("label");
  #follow = document.createElement("input");
  #machines: string[] = [];

  constructor(onChange: (settings: Partial<Settings>) => void) {
    this.element.className = "bar";
    this.#name.className = "machine";
    this.#picker.className = "machine";
    this.#picker.setAttribute("aria-label", "State machine");
    this.#picker.onchange = () => {
      onChange({ machine: this.#picker.value });
    };

    const views = document.createElement("div");
    views.setAttribute("role", "group");
    views.setAttribute("aria-label", "View");
    this.#focus.textContent = "Focus";
    this.#focus.onclick = () => {
      onChange({ view: "focus" });
    };
    this.#overview.textContent = "Whole machine";
    this.#overview.onclick = () => {
      onChange({ view: "overview" });
    };
    views.append(this.#focus, this.#overview);

    this.#follow.type = "checkbox";
    this.#follow.onchange = () => {
      onChange({ follow: this.#follow.checked });
    };
    this.#followLabel.append(this.#follow, "Follow the active state");

    this.element.append(this.#name, this.#picker, views, this.#followLabel);
  }

  // `machines` are those that can be shown now, which may not include `shown`
  update({ view, follow }: Settings, available: string[], shown: string): void {
    const machines = [...new Set([...available, shown])].filter(Boolean).sort();
    if (machines.join() !== this.#machines.join()) {
      this.#machines = machines;
      this.#picker.replaceChildren(...machines.map((name) => new Option(name)));
    }
    this.#picker.value = shown;
    this.#picker.hidden = machines.length < 2;
    this.#name.textContent = shown;
    this.#name.hidden = !this.#picker.hidden;
    this.#focus.setAttribute("aria-pressed", `${view === "focus"}`);
    this.#overview.setAttribute("aria-pressed", `${view === "overview"}`);
    this.#follow.checked = follow;
    this.#followLabel.hidden = view !== "overview";
  }
}
