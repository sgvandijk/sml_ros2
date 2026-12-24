// The messages of sml_ros2_interfaces, as the player hands them to a panel

export type Time = { sec: number; nsec: number };

export type StateEntry = {
  state: string;
  source: string;
  event: string;
  since: Time;
};

export type StateMachineStatus = {
  machine: string;
  active_states: string[];
  entries: StateEntry[];
  last_event: string;
};

export type DiagramState = {
  path: string;
  region: number;
  initial: boolean;
  history: boolean;
};

export type DiagramTransition = {
  source: string;
  target: string;
  event: string;
  guard: string;
  action: string;
};

export type StateMachineDiagram = {
  machine: string;
  states: DiagramState[];
  transitions: DiagramTransition[];
};

export type Topic = { name: string; schemaName: string };

export type MachineTopics = { name: string; status: string; diagram: string };

// Machines are found by message type. A machine publishes both of its topics
// in the same namespace.
export function findMachines(topics: readonly Topic[]): MachineTopics[] {
  const diagrams = topics.filter((topic) => isType(topic, "StateMachineDiagram"));
  return topics
    .filter((topic) => isType(topic, "StateMachineStatus"))
    .flatMap((status) => {
      const name = namespaceOf(status.name);
      const diagram = diagrams.find((topic) => namespaceOf(topic.name) === name);
      return diagram ? [{ name, status: status.name, diagram: diagram.name }] : [];
    })
    .sort((a, b) => a.name.localeCompare(b.name));
}

function isType(topic: Topic, type: string): boolean {
  return new RegExp(`^sml_ros2_interfaces/(msg/)?${type}$`).test(topic.schemaName);
}

function namespaceOf(topic: string): string {
  return topic.slice(0, topic.lastIndexOf("/")) || "/";
}
