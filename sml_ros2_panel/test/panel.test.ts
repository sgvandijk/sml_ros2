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
  render(messages: [string, unknown][] = []): void {
    const topics = [
      { name: "/robot/state", schemaName: "sml_ros2_interfaces/msg/StateMachineStatus" },
      { name: "/robot/diagram", schemaName: "sml_ros2_interfaces/msg/StateMachineDiagram" },
    ];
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
