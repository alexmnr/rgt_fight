import type { PanelExtensionContext } from "@foxglove/extension";
import { useEffect, useMemo, useRef, useState } from "react";
import { Connection, PREFIX } from "./connection";
import { commit, copy, createState, editKey, redo, restore, select, undo, validateProject } from "./model";
import type { EditorState, History, Metadata, Pose, Project, Status } from "./model";

function download(name: string, value: unknown): void {
  const url = URL.createObjectURL(new Blob([JSON.stringify(value, null, 2)], { type: "application/json" }));
  const link = document.createElement("a"); link.href = url; link.download = name; link.click();
  setTimeout(() => URL.revokeObjectURL(url), 0);
}

export function Panel({ context }: { context: PanelExtensionContext }): JSX.Element {
  const connection = useMemo(() => new Connection(context), [context]);
  const [metadata, setMetadata] = useState<Metadata>();
  const [history, setHistory] = useState<History>();
  const historyRef = useRef<History>();
  const [status, setStatus] = useState<Status>();
  const statusRef = useRef<Status>();
  const statusSeen = useRef(0);
  const [connected, setConnected] = useState(false);
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const [speed, setSpeed] = useState(1);
  const seekSequence = useRef(0);
  const mounted = useRef(true);
  const state = history?.current;
  const update = (next: History): void => {
    historyRef.current = next; setHistory(next);
    context.saveState({ editor: next.current });
  };
  const local = (next: EditorState): void => {
    const previous = historyRef.current!;
    update({ ...previous, current: next });
  };
  const report = (err: unknown): void => setError(err instanceof Error ? err.message : String(err));
  const act = async (action: () => Promise<void>): Promise<void> => {
    setBusy(true); setError("");
    try { await action(); } catch (err) { report(err); }
    finally { if (mounted.current) setBusy(false); }
  };

  useEffect(() => {
    mounted.current = true;
    context.watch("currentFrame");
    context.subscribe([{ topic: PREFIX + "status" }]);
    context.onRender = (render, done) => {
      try {
        for (const event of render.currentFrame ?? []) {
          if (event.topic === PREFIX + "status") {
            const current = event.message as Status;
            statusRef.current = current; statusSeen.current = Date.now();
            setStatus(current); setConnected(true);
          }
        }
      } finally { done(); }
    };
    const watchdog = setInterval(() => { if (Date.now() - statusSeen.current > 2000) setConnected(false); }, 500);
    return () => {
      mounted.current = false; clearInterval(watchdog);
      context.onRender = undefined; context.unsubscribeAll(); connection.dispose();
    };
  }, [context, connection]);

  const connect = async (): Promise<void> => {
    const meta = await connection.metadata();
    const active = await connection.project();
    let restored: EditorState | undefined;
    try { restored = historyRef.current?.current ?? restore(context.initialState, meta); }
    catch (err) { report(err); }
    const next = restored ?? createState(active);
    await connection.load(validateProject(next.project, meta));
    await connection.restorePreview(next.draft);
    setMetadata(meta); update({ current: next, past: [], future: [] });
  };

  // Reconnect is explicit so a newly opened panel cannot overwrite a running session.
  const pauseForEdit = async (): Promise<EditorState> => {
    const h = historyRef.current!;
    if (statusRef.current?.playing) {
      const current = await connection.transport("pause");
      statusRef.current = current; setStatus(current);
      return { ...h.current, draft: Object.fromEntries(current.commanded.name.map((n, i) => [n, current.commanded.position[i]!])),
        time: current.playhead };
    }
    return h.current;
  };
  const capture = (current: Status): void => {
    statusRef.current = current; setStatus(current);
    const base = historyRef.current!.current;
    local({ ...base, time: current.playhead,
      draft: Object.fromEntries(current.commanded.name.map((name, i) => [name, current.commanded.position[i]!])) as Pose });
  };
  const draftFields = async (fields: Partial<EditorState>): Promise<void> => {
    try { local({ ...await pauseForEdit(), ...fields }); } catch (err) { report(err); }
  };

  const changeJoint = async (name: string, degrees: number): Promise<void> => {
    if (!Number.isFinite(degrees)) return;
    try {
      const base = await pauseForEdit();
      const joint = metadata!.robots.flatMap((r) => r.joints).find((j) => j.name === name)!;
      const radians = degrees * Math.PI / 180;
      const q = Math.min(joint.upper, Math.max(joint.lower, radians));
      const next = { ...base, draft: { ...base.draft, [name]: q } };
      local(next); connection.preview(next.draft); setError("");
    } catch (err) { report(err); }
  };

  const saveKey = async (action: "add" | "update" | "duplicate" | "delete"): Promise<void> => {
    const before = historyRef.current!;
    const base = await pauseForEdit();
    const next = editKey(base, action);
    await connection.load(next.project);
    await connection.transport("seek", next.time);
    connection.preview(next.draft);
    update(commit(before, next));
  };
  const historyAction = async (direction: "undo" | "redo"): Promise<void> => {
    const next = direction === "undo" ? undo(historyRef.current!) : redo(historyRef.current!);
    await connection.load(next.current.project); connection.preview(next.current.draft); update(next);
  };
  const importProject = async (file: File): Promise<void> => {
    const project = validateProject(JSON.parse(await file.text()) as unknown, metadata!);
    const accepted = await connection.load(project);
    const next = createState(accepted); connection.preview(next.draft);
    update(commit(historyRef.current!, next));
  };
  const seek = async (time: number): Promise<void> => {
    const sequence = ++seekSequence.current;
    const current = await connection.transport("seek", time);
    if (sequence === seekSequence.current) capture(current);
  };
  const active = Boolean(metadata && state && connected);
  return <main style={{ font: "13px system-ui, sans-serif", color: "inherit", padding: 12, height: "100%", overflow: "auto", boxSizing: "border-box" }}>
    <style>{`
      .rgt-toolbar{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin:10px 0}
      .rgt-robots{display:grid;grid-template-columns:repeat(auto-fit,minmax(270px,1fr));gap:12px}
      .rgt-joint{display:grid;grid-template-columns:1fr 80px;gap:4px;margin:12px 0}.rgt-joint label{grid-column:1/-1}
      .rgt-joint input[type=range]{width:100%} .rgt-table{border-collapse:collapse;width:100%;margin-top:12px}
      .rgt-table th,.rgt-table td{padding:7px;text-align:left;border-bottom:1px solid #6666}
      .rgt-table tr[aria-selected=true]{background:#5688cc44}.rgt-table button{width:100%;text-align:left}
      .rgt-error{color:#ef7777;white-space:pre-wrap}.rgt-muted{opacity:.7} button,input{font:inherit}
      fieldset{border:1px solid #8886;border-radius:6px;min-width:0} input[type=number]{max-width:100px}
    `}</style>
    <strong>RGT · Joint choreography</strong>
    <p className="rgt-muted">Visual mock scene · degrees · position limits enforced</p>
    <div className="rgt-toolbar">
      <button disabled={busy} onClick={() => void act(connect)}>{state ? "Reconnect / restore" : "Connect / restore project"}</button>
      <span role="status">{!connected ? "Waiting for backend status" : status?.ready ? status.playing ? "Playing" : "Ready · paused" : "Scene not ready"}</span>
    </div>
    {(error || status?.error) && <p role="alert" className="rgt-error">{error || status?.error}</p>}
    {state && metadata && <>
      <fieldset disabled={!active || busy}>
        <legend>Transport</legend>
        <div className="rgt-toolbar">
          <button disabled={!status?.ready} onClick={() => void act(async () => {
            if (statusRef.current?.playing) capture(await connection.transport("pause"));
            else { const current = await connection.transport("play"); statusRef.current = current; setStatus(current); }
          })}>{status?.playing ? "Pause" : "Play"}</button>
          <button onClick={() => void act(async () => { capture(await connection.transport("reset")); })}>Reset to start</button>
          <label>Speed × <input aria-label="Playback speed" type="number" min="0" step="any" value={speed}
            onChange={(e) => setSpeed(e.currentTarget.valueAsNumber)} /></label>
          <button onClick={() => void act(async () => {
            if (!(speed > 0) || !Number.isFinite(speed)) throw new Error("Speed must be positive and finite");
            await connection.transport("speed", speed);
          })}>Set speed</button>
          <span>{(status?.playhead ?? 0).toFixed(3)} / {(status?.duration ?? 0).toFixed(3)} s</span>
        </div>
        <input aria-label="Timeline scrubber" type="range" min="0" max={status?.duration ?? 0} step="any"
          style={{ width: "100%" }} value={status?.playhead ?? 0} onChange={(e) => void seek(e.currentTarget.valueAsNumber).catch(report)} />
      </fieldset>
      <fieldset disabled={!active || busy}>
        <legend>Draft pose</legend>
        <div className="rgt-robots">{metadata.robots.map((robot) => <section key={robot.name}>
          <strong>{robot.name === "nex10" ? "NEX10 · blue saber" : "UR20 · red saber"}</strong>
          {robot.joints.map((joint) => <div key={joint.name} className="rgt-joint">
            <label htmlFor={`${joint.name}-number`}>{joint.name} <span className="rgt-muted">[{(joint.lower * 180 / Math.PI).toFixed(1)}°, {(joint.upper * 180 / Math.PI).toFixed(1)}°]</span></label>
            <input aria-label={`${joint.name} slider`} type="range" min={joint.lower * 180 / Math.PI} max={joint.upper * 180 / Math.PI}
              step="any" value={state.draft[joint.name]! * 180 / Math.PI}
              onChange={(e) => void changeJoint(joint.name, e.currentTarget.valueAsNumber)} />
            <input id={`${joint.name}-number`} aria-label={`${joint.name} degrees`} type="number" step="any"
              min={joint.lower * 180 / Math.PI} max={joint.upper * 180 / Math.PI} value={Number((state.draft[joint.name]! * 180 / Math.PI).toFixed(4))}
              onChange={(e) => void changeJoint(joint.name, e.currentTarget.valueAsNumber)} />
          </div>)}
        </section>)}</div>
        <div className="rgt-toolbar">
          <label>Time (s) <input aria-label="Keyframe time" type="number" min="0" step="any" value={state.time}
            onChange={(e) => void draftFields({ time: e.currentTarget.valueAsNumber })} /></label>
          <label>Label <input aria-label="Keyframe label" value={state.label} onChange={(e) => void draftFields({ label: e.currentTarget.value })} /></label>
          <label><input aria-label="Stop here" type="checkbox" checked={state.stop} onChange={(e) => void draftFields({ stop: e.currentTarget.checked })} /> Stop here</label>
        </div>
        <div className="rgt-toolbar">
          <button onClick={() => void act(() => saveKey("add"))}>Add keyframe</button>
          <button onClick={() => void act(() => saveKey("update"))}>Update keyframe</button>
          <button onClick={() => void act(() => saveKey("duplicate"))}>Duplicate</button>
          <button disabled={state.project.keyframes.length < 2} onClick={() => void act(() => saveKey("delete"))}>Delete</button>
          <button disabled={!history?.past.length} onClick={() => void act(() => historyAction("undo"))}>Undo</button>
          <button disabled={!history?.future.length} onClick={() => void act(() => historyAction("redo"))}>Redo</button>
        </div>
      </fieldset>
      <table className="rgt-table"><thead><tr><th>Time (s)</th><th>Label</th><th>Stop here</th></tr></thead>
        <tbody>{state.project.keyframes.map((key, i) => <tr key={key.time} aria-selected={state.selected === i}>
          <td><button disabled={!active || busy} onClick={() => void act(async () => {
            await connection.transport("seek", key.time); const next = select(historyRef.current!.current, i);
            connection.preview(next.draft); local(next);
          })}>{key.time.toFixed(3)}</button></td><td>{key.label || "—"}</td><td>{key.stop ? "✓" : ""}</td>
        </tr>)}</tbody></table>
      <div className="rgt-toolbar">
        <button onClick={() => download("choreography.project.json", state.project)}>Download project</button>
        <label>Import project <input aria-label="Import project" disabled={!active || busy} type="file" accept=".json,application/json"
          onChange={(e) => { const file = e.currentTarget.files?.[0]; e.currentTarget.value = ""; if (file) void act(() => importProject(file)); }} /></label>
        <button disabled={!active || busy} onClick={() => void act(async () => {
          // Acknowledged reload guarantees the exported coefficients match the saved keys.
          await connection.load(state.project);
          download("choreography.playback.json", await connection.service("export_animation", { json: "" }));
        })}>Export playback</button>
      </div>
      <p className="rgt-muted">Slider edits preview a draft. Add or update a keyframe to save it. Panel state autosaves the project and draft.</p>
    </>}
  </main>;
}
