// @vitest-environment jsdom
import type { PanelExtensionContext, RenderState } from "@foxglove/extension";
import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, expect, it, vi } from "vitest";
import { Panel } from "../src/panel";
import { copy, createState, initialProject } from "../src/model";
import type { Status } from "../src/model";
import { metadata } from "./fixtures";

afterEach(cleanup);
function harness(initialState: unknown = {}) {
  let project = initialProject(metadata);
  const status: Status = { ready: true, playing: false, playhead: 0, duration: 0,
    speed: 1, error: "", revision: 0,
    commanded: { name: Object.keys(project.keyframes[0]!.positions), position: Array(12).fill(0) as number[] } };
  const context = { initialState,
    watch: vi.fn(), subscribe: vi.fn(), unsubscribeAll: vi.fn(),
    saveState: vi.fn(), advertise: vi.fn(), publish: vi.fn(), unadvertise: vi.fn(),
    callService: vi.fn(async (path: string, request: { json?: string; command?: string; value?: number }) => {
      if (path.endsWith("get_metadata")) return { success: true, json: JSON.stringify(metadata) };
      if (path.endsWith("get_project")) return { success: true, json: JSON.stringify(project) };
      if (path.endsWith("load_project")) {
        project = JSON.parse(request.json!) as typeof project;
        status.duration = project.keyframes.at(-1)!.time;
        return { success: true, json: JSON.stringify(project) };
      }
      if (request.command === "pause") status.playing = false;
      if (request.command === "play") status.playing = true;
      if (request.command === "seek") status.playhead = request.value!;
      return { success: true, status: copy(status) };
    }), onRender: undefined,
  } as unknown as PanelExtensionContext;
  const push = () => act(() => context.onRender?.({ currentFrame: [
    { topic: "/rgt_choreography/status", message: copy(status) },
  ] } as unknown as RenderState, () => {}));
  render(<Panel context={context} />); push();
  return { context, status, push, getProject: () => project };
}
async function connect() {
  fireEvent.click(screen.getByText("Connect / restore project"));
  await screen.findByLabelText("ur20_j0 degrees");
  await waitFor(() => expect((screen.getByText("Add keyframe") as HTMLButtonElement).disabled).toBe(false));
}

it("renders 12 sliders, previews draft, saves keyframes and supports undo/redo", async () => {
  const h = harness(); await connect();
  expect(screen.getAllByRole("slider")).toHaveLength(13);
  fireEvent.change(screen.getByLabelText("ur20_j0 degrees"), { target: { value: "45" } });
  await waitFor(() => expect(vi.mocked(h.context.publish!).mock.calls.length).toBeGreaterThan(1));
  expect(h.getProject().keyframes[0]!.positions.ur20_j0).toBe(0);
  fireEvent.change(screen.getByLabelText("Keyframe time"), { target: { value: "1" } });
  await waitFor(() => expect((screen.getByLabelText("Keyframe time") as HTMLInputElement).value).toBe("1"));
  fireEvent.click(screen.getByText("Add keyframe"));
  await waitFor(() => expect(h.getProject().keyframes).toHaveLength(2));
  expect(h.getProject().keyframes[1]!.positions.ur20_j0).toBeCloseTo(Math.PI / 4);
  await waitFor(() => expect((screen.getByText("Undo") as HTMLButtonElement).disabled).toBe(false));
  fireEvent.click(screen.getByText("Undo"));
  await waitFor(() => expect(h.getProject().keyframes).toHaveLength(1));
  fireEvent.click(screen.getByText("Redo"));
  await waitFor(() => expect(h.getProject().keyframes).toHaveLength(2));
  expect(h.context.saveState).toHaveBeenCalled();
});

it("restores autosaved project and draft", async () => {
  const editor = createState(initialProject(metadata)); editor.draft.ur20_j0 = Math.PI / 2;
  harness({ editor }); await connect();
  expect((screen.getByLabelText("ur20_j0 degrees") as HTMLInputElement).value).toBe("90");
});

it("shows timestamp validation without replacing the saved project", async () => {
  const h = harness(); await connect();
  fireEvent.click(screen.getByText("Add keyframe"));
  expect(await screen.findByRole("alert")).toHaveProperty("textContent", "Duplicate timestamp");
  expect(h.getProject().keyframes).toHaveLength(1);
});

it("shows backend errors and keeps saved keys intact", async () => {
  const h = harness(); await connect();
  vi.mocked(h.context.callService!).mockResolvedValueOnce({ success: false, error: "controller unavailable" });
  fireEvent.click(screen.getByText("Update keyframe"));
  expect(await screen.findByRole("alert")).toHaveProperty("textContent", "controller unavailable");
  expect(h.getProject().keyframes).toHaveLength(1);
});

it("editing during playback pauses and uses the acknowledged current pose", async () => {
  const h = harness(); await connect();
  h.status.playing = true; h.status.playhead = 0.5;
  h.status.commanded.position = Array(12).fill(0.7) as number[]; h.push();
  fireEvent.change(screen.getByLabelText("ur20_j0 degrees"), { target: { value: "45" } });
  await waitFor(() => expect(h.context.callService).toHaveBeenCalledWith("/rgt_choreography/transport", { command: "pause", value: 0 }));
  await waitFor(() => expect(Number((screen.getByLabelText("nex10_j0 degrees") as HTMLInputElement).value)).toBeCloseTo(0.7 * 180 / Math.PI, 3));
});

it("propagates async file import and download, and calls backend for compiled export", async () => {
  const h = harness(); await connect();
  const project = initialProject(metadata); project.keyframes[0]!.label = "Imported";
  const file = { text: async () => JSON.stringify(project) };
  fireEvent.change(screen.getByLabelText("Import project"), { target: { files: [file] } });
  await screen.findByText("Imported");
  vi.stubGlobal("URL", { createObjectURL: vi.fn(() => "blob:project"), revokeObjectURL: vi.fn() });
  vi.spyOn(HTMLAnchorElement.prototype, "click").mockImplementation(() => {});
  fireEvent.click(screen.getByText("Download project"));
  expect(URL.createObjectURL).toHaveBeenCalled();
  fireEvent.click(screen.getByText("Export playback"));
  await waitFor(() => expect(h.context.callService).toHaveBeenCalledWith("/rgt_choreography/export_animation", { json: "" }));
});
