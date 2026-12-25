// @vitest-environment jsdom
import type { PanelExtensionContext, RenderState, SettingsTree } from "@foxglove/extension";
import { beforeEach, expect, test, vi } from "vitest";

import { initPanel } from "../src/panel";
import { diagram } from "./diagram";

// Stands in for the app: hands the panel what it would render
class FakeApp {
  panelElement = document.createElement("div");
  initialState = undefined;
  watch = vi.fn();
  subscribe = vi.fn();
  saveState = vi.fn();
  setDefaultPanelTitle = vi.fn();
  settings?: SettingsTree;
  updatePanelSettingsEditor = (settings: SettingsTree) => {
    this.settings = settings;
  };
  onRender?: (state: RenderState, done: () => void) => void;

  constructor() {
    initPanel(this as unknown as PanelExtensionContext);
  }

  // As the app does many times per second, also when nothing has changed
  render(messages: [string, unknown][] = [], machines = ["/robot"]): void {
    const topics = machines.flatMap((name) => [
      { name: `${name}/state`, schemaName: "sml_ros2_interfaces/msg/StateMachineStatus" },
      { name: `${name}/diagram`, schemaName: "sml_ros2_interfaces/msg/StateMachineDiagram" },
    ]);
    const currentFrame = messages.map(([topic, message]) => ({ topic, message }));
    this.onRender?.({ topics, currentFrame } as unknown as RenderState, () => {});
  }

  button(text: string): HTMLButtonElement {
    const buttons = [...this.panelElement.querySelectorAll("button")];
    const button = buttons.find((candidate) => candidate.textContent === text);
    expect(button, text).toBeDefined();
    return button!;
  }
}

beforeEach(() => {
  vi.stubGlobal(
    "ResizeObserver",
    class {
      observe() {}
      disconnect() {}
    },
  );
  vi.stubGlobal("matchMedia", () => ({ matches: false }));
  Element.prototype.animate = vi.fn();
});

const status = {
  machine: "Robot",
  active_states: ["Idle", "Clear"],
  entries: [
    { state: "Idle", source: "", event: "", since: { sec: 0, nsec: 0 } },
    { state: "Clear", source: "", event: "", since: { sec: 0, nsec: 0 } },
  ],
  last_event: "",
};

test("keeps its buttons while the app renders, so that a click is not lost halfway", () => {
  const app = new FakeApp();
  app.render([
    ["/robot/diagram", diagram],
    ["/robot/state", status],
  ]);
  const pressed = app.button("Whole machine");

  app.render();

  expect(app.button("Whole machine")).toBe(pressed);
});

test("offers to follow the active state only for the whole machine", () => {
  const app = new FakeApp();
  app.render([["/robot/diagram", diagram]]);
  const follow = app.panelElement.querySelector("label");
  const hiddenInFocus = follow?.hidden;

  app.button("Whole machine").click();

  expect(hiddenInFocus).toBe(true);
  expect(follow?.hidden).toBe(false);
  expect(app.saveState).toHaveBeenLastCalledWith(expect.objectContaining({ view: "overview" }));
});

test("says how to see more when the panel is too narrow for the neighbours", () => {
  const app = new FakeApp();

  app.render([
    ["/robot/diagram", diagram],
    ["/robot/state", status],
  ]);

  expect(app.panelElement.textContent).toContain("Make this panel wider");
});

test.each([
  [0.6, true],
  [0, false],
])("with an animation of %s seconds, moves states: %s", (value, animated) => {
  const app = new FakeApp();
  const halted = { state: "Halted", source: "Clear", event: "", since: { sec: 1, nsec: 0 } };
  app.render([
    ["/robot/diagram", diagram],
    ["/robot/state", status],
  ]);

  app.settings?.actionHandler({
    action: "update",
    payload: { path: ["animation", "duration"], input: "number", value },
  });
  app.render([["/robot/state", { ...status, entries: [status.entries[0], halted] }]]);

  expect(app.saveState).toHaveBeenLastCalledWith(expect.objectContaining({ animation: value }));
  expect(vi.mocked(Element.prototype.animate).mock.calls.length > 0).toBe(animated);
});

test("stays with the machine it shows when others appear", () => {
  const app = new FakeApp();
  app.render([["/robot/diagram", diagram]]);

  app.render([], ["/arm", "/robot"]);

  expect(app.setDefaultPanelTitle).toHaveBeenLastCalledWith("/robot");
  expect(app.subscribe).toHaveBeenCalledTimes(1);
});

test("waits for its machine when that goes away, and shows it again once it is back", () => {
  const app = new FakeApp();
  const messages: [string, unknown][] = [
    ["/robot/diagram", diagram],
    ["/robot/state", status],
  ];
  app.render(messages);

  app.render([], ["/arm"]);
  const whileAway = app.panelElement.textContent;
  app.render();
  app.render(messages);

  expect(whileAway).toContain("Waiting for /robot");
  expect(app.panelElement.querySelectorAll("[data-card]")).toHaveLength(2);
});

test("lets the user choose another machine, also when the chosen one is away", () => {
  const app = new FakeApp();
  app.render();
  app.render([], ["/arm"]);
  const picker = app.panelElement.querySelector("select");
  const offered = !picker!.hidden;

  picker!.value = "/arm";
  picker!.dispatchEvent(new Event("change"));

  expect(offered).toBe(true);
  expect(app.setDefaultPanelTitle).toHaveBeenLastCalledWith("/arm");
  expect(app.saveState).toHaveBeenLastCalledWith(expect.objectContaining({ machine: "/arm" }));
});
