// Load + validate body, cell and robot-model JSON. Pure functions over parsed JSON,
// so they run in Node (CLI) and the browser (viewer) alike. File reading lives in the CLI.

import { canonicalJson, sha256Hex } from "./hash";
import { norm, scale } from "./math";
import type { Body, Cell, RobotModel, Spot, Vec3 } from "./types";

export class ValidationError extends Error {
  constructor(public readonly file: string, public readonly problems: string[]) {
    super(`${file}: ${problems.length} problem(s)\n  - ${problems.join("\n  - ")}`);
    this.name = "ValidationError";
  }
}

export interface Loaded<T> { value: T; warnings: string[] }

const NORMAL_TOL = 0.01; // warn if |n| is off by more than 1%

const isNum = (x: unknown): x is number => typeof x === "number" && Number.isFinite(x);
const isVec3 = (x: unknown): x is Vec3 => Array.isArray(x) && x.length === 3 && x.every(isNum);
const isObj = (x: unknown): x is Record<string, unknown> => !!x && typeof x === "object" && !Array.isArray(x);

function needVec3(o: Record<string, unknown>, key: string, where: string, problems: string[]) {
  if (!isVec3(o[key])) problems.push(`${where}.${key} must be [x, y, z] of finite numbers`);
}
function needNum(o: Record<string, unknown>, key: string, where: string, problems: string[], min?: number) {
  const v = o[key];
  if (!isNum(v)) problems.push(`${where}.${key} must be a finite number`);
  else if (min !== undefined && v < min) problems.push(`${where}.${key} must be >= ${min} (got ${v})`);
}

// ---------------------------------------------------------------- body

export function loadBody(raw: unknown, file = "body"): Loaded<Body> {
  const problems: string[] = [];
  const warnings: string[] = [];
  if (!isObj(raw)) throw new ValidationError(file, ["top level must be an object"]);
  if (typeof raw.body_id !== "string") problems.push("body_id must be a string");
  if (!Array.isArray(raw.spots)) throw new ValidationError(file, [...problems, "spots must be an array"]);

  const seen = new Set<string>();
  const spots: Spot[] = [];
  raw.spots.forEach((s: unknown, i: number) => {
    const where = `spots[${i}]`;
    if (!isObj(s)) { problems.push(`${where} must be an object`); return; }
    const id = s.id;
    if (typeof id !== "string" || id.length === 0) problems.push(`${where}.id must be a non-empty string`);
    else if (seen.has(id)) problems.push(`${where}.id "${id}" is a duplicate`);
    else seen.add(id);
    needVec3(s, "p_m", where, problems);
    needVec3(s, "n", where, problems);
    if (!Array.isArray(s.sheet_stack) || s.sheet_stack.length < 2)
      problems.push(`${where}.sheet_stack must list at least 2 sheets`);
    else s.sheet_stack.forEach((l: unknown, j: number) => {
      if (!isObj(l)) { problems.push(`${where}.sheet_stack[${j}] must be an object`); return; }
      needNum(l, "thickness_mm", `${where}.sheet_stack[${j}]`, problems, 0.1);
    });
    if (isVec3(s.n)) {
      const len = norm(s.n);
      if (len < 1e-9) problems.push(`${where}.n is zero length`);
      else {
        if (Math.abs(len - 1) > NORMAL_TOL) warnings.push(`${where} (${String(id)}): normal length ${len.toFixed(4)}, re-normalized`);
        s.n = scale(s.n, 1 / len);
      }
    }
    spots.push(s as unknown as Spot);
  });
  if (raw.obstacles !== undefined) checkBoxes(raw.obstacles, "obstacles", problems);

  if (problems.length) throw new ValidationError(file, problems);
  return { value: { ...(raw as unknown as Body), spots }, warnings };
}

// ---------------------------------------------------------------- cell

export function loadCell(raw: unknown, file = "cell"): Loaded<Cell> {
  const problems: string[] = [];
  if (!isObj(raw)) throw new ValidationError(file, ["top level must be an object"]);
  if (typeof raw.cell_id !== "string") problems.push("cell_id must be a string");
  needNum(raw, "takt_s", "cell", problems, 0);
  needNum(raw, "transfer_s", "cell", problems, 0);
  needNum(raw, "utilization_target", "cell", problems, 0);
  needNum(raw, "clearance_margin_m", "cell", problems, 0);
  if (!Array.isArray(raw.robots) || raw.robots.length === 0) problems.push("robots must be a non-empty array");
  else {
    const ids = new Set<string>();
    raw.robots.forEach((r: unknown, i: number) => {
      const where = `robots[${i}]`;
      if (!isObj(r)) { problems.push(`${where} must be an object`); return; }
      if (typeof r.id !== "string") problems.push(`${where}.id must be a string`);
      else if (ids.has(r.id)) problems.push(`${where}.id "${r.id}" is a duplicate`);
      else ids.add(r.id);
      if (typeof r.model !== "string") problems.push(`${where}.model must be a robot model id`);
      if (!isObj(r.base)) problems.push(`${where}.base must be {p_m, rpy_rad}`);
      else { needVec3(r.base, "p_m", `${where}.base`, problems); needVec3(r.base, "rpy_rad", `${where}.base`, problems); }
      if (!Array.isArray(r.home_q_rad) || r.home_q_rad.length !== 6 || !r.home_q_rad.every(isNum))
        problems.push(`${where}.home_q_rad must be 6 numbers`);
      if (!isObj(r.tool) || !isObj(r.tool.tcp)) problems.push(`${where}.tool.tcp must be {p_m, rpy_rad}`);
      else {
        needVec3(r.tool.tcp, "p_m", `${where}.tool.tcp`, problems);
        needVec3(r.tool.tcp, "rpy_rad", `${where}.tool.tcp`, problems);
        for (const key of ["radius_m", "throat_m", "close_s", "open_s"]) needNum(r.tool, key, `${where}.tool`, problems, 0);
        if (r.tool.jaw !== undefined) {
          const j = r.tool.jaw as Record<string, unknown>;
          needNum(j, "radius_m", `${where}.tool.jaw`, problems, 0.005);
          needNum(j, "length_m", `${where}.tool.jaw`, problems, 0);
          if (j.offset_m !== undefined) needNum(j, "offset_m", `${where}.tool.jaw`, problems, 0);
          if (typeof j.radius_m === "number" && typeof j.length_m === "number" && j.length_m <= j.radius_m) problems.push(`${where}.tool.jaw.length_m must exceed jaw.radius_m`);
        }
      }
    });
  }
  if (raw.mains_hz !== undefined && raw.mains_hz !== 50 && raw.mains_hz !== 60) problems.push("mains_hz must be 50 or 60");
  if (raw.retract_m !== undefined) needNum(raw, "retract_m", "cell", problems, 0);
  if (raw.approach_tolerance_deg !== undefined) needNum(raw, "approach_tolerance_deg", "cell", problems, 0);
  if (raw.zone_grid_m !== undefined) needNum(raw, "zone_grid_m", "cell", problems, 0.05);
  if (raw.fixtures !== undefined) checkBoxes(raw.fixtures, "fixtures", problems);
  if (raw.zones !== undefined) {
    if (!Array.isArray(raw.zones)) problems.push("zones must be an array");
    else raw.zones.forEach((z: unknown, i: number) => {
      if (!isObj(z) || typeof z.id !== "string") problems.push(`zones[${i}].id must be a string`);
      else checkBoxes([z.box], `zones[${i}].box`, problems);
    });
  }
  if (problems.length) throw new ValidationError(file, problems);
  return { value: raw as unknown as Cell, warnings: [] };
}

// ---------------------------------------------------------------- robot model

export function loadRobotModel(raw: unknown, file = "robot"): Loaded<RobotModel> {
  const problems: string[] = [];
  if (!isObj(raw)) throw new ValidationError(file, ["top level must be an object"]);
  if (typeof raw.model_id !== "string") problems.push("model_id must be a string");
  const k = raw.kinematics;
  if (!isObj(k) || k.type !== "opw") problems.push('kinematics.type must be "opw"');
  else {
    for (const key of ["a1_m", "a2_m", "b_m", "c1_m", "c2_m", "c3_m", "c4_m"]) needNum(k, key, "kinematics", problems);
    if (!Array.isArray(k.offsets_rad) || k.offsets_rad.length !== 6 || !k.offsets_rad.every(isNum))
      problems.push("kinematics.offsets_rad must be 6 numbers");
    if (!Array.isArray(k.sign_corrections) || k.sign_corrections.length !== 6 || !k.sign_corrections.every((x: unknown) => x === 1 || x === -1))
      problems.push("kinematics.sign_corrections must be 6 values of +1 or -1");
  }
  if (!Array.isArray(raw.joints) || raw.joints.length !== 6) problems.push("joints must have 6 entries");
  else raw.joints.forEach((j: unknown, i: number) => {
    const where = `joints[${i}]`;
    if (!isObj(j)) { problems.push(`${where} must be an object`); return; }
    needNum(j, "min_rad", where, problems);
    needNum(j, "max_rad", where, problems);
    needNum(j, "vmax_rad_s", where, problems, 1e-9);
    if (isNum(j.min_rad) && isNum(j.max_rad) && !(j.min_rad < j.max_rad))
      problems.push(`${where}: min_rad (${j.min_rad}) must be below max_rad (${j.max_rad})`);
  });
  if (!isObj(raw.timing)) problems.push("timing must be {t_acc_s, settle_s, calibration}");
  else { needNum(raw.timing, "t_acc_s", "timing", problems, 1e-6); needNum(raw.timing, "settle_s", "timing", problems, 0); }
  if (problems.length) throw new ValidationError(file, problems);
  return { value: raw as unknown as RobotModel, warnings: [] };
}

function checkBoxes(boxes: unknown, where: string, problems: string[]) {
  if (!Array.isArray(boxes)) { problems.push(`${where} must be an array`); return; }
  boxes.forEach((b: unknown, i: number) => {
    const w = `${where}[${i}]`;
    if (!isObj(b)) { problems.push(`${w} must be an object`); return; }
    needVec3(b, "min_m", w, problems);
    needVec3(b, "max_m", w, problems);
    if (isVec3(b.min_m) && isVec3(b.max_m) && !b.min_m.every((v, k) => v < (b.max_m as Vec3)[k]))
      problems.push(`${w}: min_m must be below max_m on every axis`);
  });
}

// ---------------------------------------------------------------- hashing

/** SHA-256 of the spot's fields in a fixed (sorted) key order. Cache key per (robot, spot). */
export function spotHash(s: Spot): string {
  return sha256Hex(canonicalJson(s));
}
