import type { DiagramState, DiagramTransition, StateMachineDiagram } from "../src/messages";

// A robot that delivers and charges, next to a region that watches for obstacles
export const diagram: StateMachineDiagram = {
  machine: "Robot",
  states: [
    state("Idle", { initial: true }),
    state("Delivering"),
    state("Manual"),
    state("Charging"),
    state("Clear", { region: 1, initial: true }),
    state("Halted", { region: 1 }),
    state("Delivering/Loading", { initial: true }),
    state("Delivering/Driving"),
  ],
  transitions: [
    transition("Idle", "Delivering", "OrderReceived", "Battery::is_ok", "accept_order"),
    transition("Idle", "", "OrderReceived", "!Battery::is_ok", "reject_order"),
    transition("Idle", "Manual", "TookOver"),
    transition("Delivering", "Manual", "TookOver"),
    transition("Charging", "Manual", "TookOver"),
    transition("Delivering", "Charging", "BatteryLow"),
    transition("Charging", "Idle", "BatteryFull"),
    transition("Manual", "Idle", "Released"),
    transition("Clear", "Halted", "ObstacleClose", "", "stop"),
    transition("Halted", "Clear", "PathClear"),
    transition("Delivering/Loading", "", "entry", "", "open_hatch"),
    transition("Delivering/Loading", "Delivering/Driving", "ParcelLoaded"),
  ],
};

function state(path: string, options: Partial<DiagramState> = {}): DiagramState {
  return { path, region: 0, initial: false, history: false, ...options };
}

function transition(
  source: string,
  target: string,
  event: string,
  guard = "",
  action = "",
): DiagramTransition {
  return { source, target, event, guard, action };
}
