export type Pose = Record<string, number>;
export type Keyframe = { time: number; label: string; stop: boolean; positions: Pose };
export type Scene = {
  package: string; config: string; urdf: string;
  config_sha256: string; urdf_sha256: string; attachments: Record<string, string>;
};
export type Project = {
  format: "rgt-choreography-project"; version: 1;
  robots: { name: string; joints: string[] }[];
  scene: Scene; keyframes: Keyframe[];
};
export type Metadata = {
  robots: { name: string; joints: { name: string; lower: number; upper: number; initial: number }[] }[];
  scene: Scene;
};
export type EditorState = {
  project: Project; draft: Pose; selected: number; time: number; label: string; stop: boolean;
};
export type History = { current: EditorState; past: EditorState[]; future: EditorState[] };
export type Status = {
  ready: boolean; playing: boolean; playhead: number; duration: number; speed: number;
  error: string; revision: number;
  commanded: { name: string[]; position: number[] };
};

export const copy = <T,>(value: T): T => JSON.parse(JSON.stringify(value)) as T;
export function createState(project: Project): EditorState {
  const key = project.keyframes[0]!;
  return { project: copy(project), draft: copy(key.positions), selected: 0,
    time: key.time, label: key.label, stop: key.stop };
}
export function initialProject(metadata: Metadata): Project {
  return { format: "rgt-choreography-project", version: 1,
    robots: metadata.robots.map((r) => ({ name: r.name, joints: r.joints.map((j) => j.name) })),
    scene: copy(metadata.scene), keyframes: [{ time: 0, label: "Start", stop: true,
      positions: Object.fromEntries(metadata.robots.flatMap((r) => r.joints.map((j) => [j.name, j.initial]))) }] };
}
export function select(state: EditorState, index: number): EditorState {
  const key = state.project.keyframes[index];
  if (!key) throw new Error("Select a keyframe");
  return { ...state, selected: index, draft: copy(key.positions), time: key.time, label: key.label, stop: key.stop };
}
export function editKey(state: EditorState, action: "add" | "update" | "duplicate" | "delete"): EditorState {
  const project = copy(state.project);
  let selected = state.selected;
  if (action === "delete") {
    if (project.keyframes.length === 1) throw new Error("Keep at least one keyframe");
    project.keyframes.splice(selected, 1);
    return select({ ...state, project }, Math.min(selected, project.keyframes.length - 1));
  }
  let key: Keyframe = { time: state.time, label: state.label, stop: state.stop, positions: copy(state.draft) };
  if (action === "duplicate") {
    key = copy(project.keyframes[selected]!);
    key.time = Math.max(...project.keyframes.map((k) => k.time)) + 1;
    key.label = key.label ? `${key.label} copy` : "Copy";
  } else if (action === "update") {
    project.keyframes.splice(selected, 1);
  }
  if (!Number.isFinite(key.time) || key.time < 0) throw new Error("Time must be finite and nonnegative");
  if (project.keyframes.some((k) => k.time === key.time)) throw new Error("Duplicate timestamp");
  project.keyframes.push(key);
  project.keyframes.sort((a, b) => a.time - b.time);
  selected = project.keyframes.indexOf(key);
  return select({ ...state, project }, selected);
}
export function commit(history: History, next: EditorState): History {
  return { current: copy(next), past: [...history.past.slice(-99), copy(history.current)], future: [] };
}
export function undo(history: History): History {
  if (!history.past.length) return history;
  return { current: copy(history.past.at(-1)!), past: history.past.slice(0, -1),
    future: [copy(history.current), ...history.future] };
}
export function redo(history: History): History {
  if (!history.future.length) return history;
  return { current: copy(history.future[0]!), past: [...history.past, copy(history.current)],
    future: history.future.slice(1) };
}
export function validateProject(value: unknown, metadata: Metadata): Project {
  if (!value || typeof value !== "object") throw new Error("Invalid project object");
  const p = value as Project;
  const expected = initialProject(metadata);
  if (p.version !== 1 || p.format !== expected.format) throw new Error("Unsupported project format/version");
  // Compare scene fields independent of JSON object property order.
  const canonical = (v: unknown): string => {
    if (v && typeof v === "object" && !Array.isArray(v))
      return JSON.stringify(Object.fromEntries(Object.entries(v).sort(([a], [b]) => a.localeCompare(b))
        .map(([k, item]) => [k, JSON.parse(canonical(item)) as unknown])));
    return JSON.stringify(v);
  };
  if (canonical(p.robots) !== canonical(expected.robots)) throw new Error("Robot/joint mapping mismatch");
  if (canonical(p.scene) !== canonical(expected.scene)) throw new Error("Scene/attachment mismatch");
  if (!Array.isArray(p.keyframes) || !p.keyframes.length) throw new Error("At least one keyframe is required");
  let previous = -1;
  const joints = metadata.robots.flatMap((r) => r.joints);
  for (const key of p.keyframes) {
    if (!key || typeof key.time !== "number" || !Number.isFinite(key.time) || key.time <= previous || key.time < 0)
      throw new Error("Keyframe times must be nonnegative, ordered and unique");
    if (key.label === undefined) key.label = "";
    if (typeof key.stop !== "boolean" || typeof key.label !== "string") throw new Error("Invalid keyframe label/stop");
    if (!key.positions || Object.keys(key.positions).length !== joints.length) throw new Error("Complete poses required");
    for (const joint of joints) {
      const q = key.positions[joint.name];
      if (typeof q !== "number" || !Number.isFinite(q) || q < joint.lower || q > joint.upper)
        throw new Error(`${joint.name}: angle outside URDF limits`);
    }
    previous = key.time;
  }
  return copy(p);
}

export function restore(value: unknown, metadata: Metadata): EditorState | undefined {
  if (!value || typeof value !== "object" || !("editor" in value)) return undefined;
  const state = copy((value as { editor: EditorState }).editor);
  validateProject(state.project, metadata);
  if (!Number.isInteger(state.selected) || !state.project.keyframes[state.selected]) throw new Error("Invalid autosaved selection");
  if (!Number.isFinite(state.time) || state.time < 0 || typeof state.label !== "string" || typeof state.stop !== "boolean")
    throw new Error("Invalid autosaved draft");
  if (!state.draft || Object.keys(state.draft).length !== metadata.robots.flatMap((r) => r.joints).length)
    throw new Error("Invalid autosaved pose");
  for (const joint of metadata.robots.flatMap((r) => r.joints)) {
    const q = state.draft[joint.name];
    if (!Number.isFinite(q) || q < joint.lower || q > joint.upper) throw new Error("Invalid autosaved pose");
  }
  return state;
}
