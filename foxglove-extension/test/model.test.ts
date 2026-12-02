import { describe, expect, it } from "vitest";
import { commit, copy, createState, editKey, initialProject, redo, restore, select, undo, validateProject } from "../src/model";
import type { History } from "../src/model";
import { metadata } from "./fixtures";

describe("saved keys and draft", () => {
  it("keeps slider drafts separate until explicit add/update", () => {
    const s = createState(initialProject(metadata));
    const draft = { ...s, draft: { ...s.draft, ur20_j0: 2 } };
    expect(draft.project.keyframes[0]!.positions.ur20_j0).toBe(0);
    expect(editKey(draft, "update").project.keyframes[0]!.positions.ur20_j0).toBe(2);
  });
  it("adds, sorts, updates timestamps, duplicates and deletes", () => {
    const s = createState(initialProject(metadata));
    let next = editKey({ ...s, time: 2 }, "add");
    next = editKey({ ...next, time: 1 }, "update");
    expect(next.project.keyframes.map((k) => k.time)).toEqual([0, 1]);
    next = editKey(next, "duplicate");
    expect(next.project.keyframes.map((k) => k.time)).toEqual([0, 1, 2]);
    next = editKey(next, "delete");
    expect(next.project.keyframes.length).toBe(2);
    expect(select(next, 0).time).toBe(0);
  });
  it("rejects duplicates, invalid times and deleting the last pose", () => {
    const s = createState(initialProject(metadata));
    expect(() => editKey(s, "add")).toThrow("Duplicate");
    for (const time of [-1, NaN, Infinity]) expect(() => editKey({ ...s, time }, "add")).toThrow("finite");
    expect(() => editKey(s, "delete")).toThrow("at least one");
  });
  it("undoes and redoes with independent snapshots", () => {
    const s = createState(initialProject(metadata));
    const initial: History = { current: s, past: [], future: [] };
    const changed = commit(initial, editKey({ ...s, time: 1 }, "add"));
    const undone = undo(changed);
    expect(undone.current.project.keyframes).toHaveLength(1);
    expect(redo(undone).current.project.keyframes).toHaveLength(2);
    expect(commit(undone, { ...s, label: "new" }).future).toEqual([]);
    changed.current.draft.ur20_j0 = 3;
    expect(undone.current.draft.ur20_j0).toBe(0);
  });
  it("roundtrips downloads and restores panel autosave including draft", () => {
    const p = initialProject(metadata);
    expect(validateProject(JSON.parse(JSON.stringify(p)), metadata)).toEqual(p);
    const s = { ...createState(p), draft: { ...p.keyframes[0]!.positions, ur20_j0: 1.2 }, label: "unsaved" };
    expect(restore({ editor: s }, metadata)).toEqual(s);
    expect(restore({}, metadata)).toBeUndefined();
  });
  it("rejects version, incomplete pose, joint mapping, scene and limit mismatches", () => {
    const p = initialProject(metadata);
    const variants = [
      { ...p, version: 99 }, { ...p, robots: [] }, { ...p, scene: {} },
      { ...p, keyframes: [] },
      { ...p, keyframes: [{ ...p.keyframes[0], positions: {} }] },
      { ...p, keyframes: [{ ...p.keyframes[0], positions: { ...p.keyframes[0]!.positions, ur20_j0: 8 } }] },
    ];
    for (const variant of variants) expect(() => validateProject(variant, metadata)).toThrow();
    const unordered = copy(p); unordered.keyframes.push(copy(unordered.keyframes[0]!));
    expect(() => validateProject(unordered, metadata)).toThrow("unique");
  });
});
