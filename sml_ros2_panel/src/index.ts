import type { ExtensionContext } from "@foxglove/extension";

import { initPanel } from "./panel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "State Machine", initPanel });
}
