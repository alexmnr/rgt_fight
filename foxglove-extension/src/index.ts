import type { ExtensionContext, PanelExtensionContext } from "@foxglove/extension";
import { createRoot } from "react-dom/client";
import { createElement } from "react";
import { Panel } from "./panel";
export function activate(context: ExtensionContext): void {
  context.registerPanel({ name: "RGT Choreography", initPanel(panelContext: PanelExtensionContext) {
    const root = createRoot(panelContext.panelElement);
    root.render(createElement(Panel, { context: panelContext }));
    return () => root.unmount();
  } });
}
