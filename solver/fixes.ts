// Fix proposals: for spots no robot reaches, search one lever at a time for the smallest change
// that makes the spot reachable, re-verify it with the full reach solve, and measure side effects
// with a full pipeline run (spots lost, cycle change).
//
// Levers implemented:
//  - approach tolerance: tilt the gun axis off the surface normal. The plant's tolerance is a cell
//    input (`approach_tolerance_deg`); absent, a labelled default is used.
//  - jaw width (gun variant): a slimmer jaw over the last JAW_LENGTH_M before the throat; the search
//    finds the widest jaw (smallest narrowing) that reaches the spot, per robot.
// Not implemented: base offset, riser height.
//
// LABEL: fix proposals are valid within the model (box geometry, assumed gun G1).

import { placeRobot, type PlacedRobot } from "./kin";
import { cross, DEG, normalize, scale, add } from "./math";
import { run, type RunOptions } from "./pipeline";
import { DEFAULT_REACH, obstaclesOf, reach, reachOne, type ReachOptions } from "./reach";
import type { Body, Cell, RobotModel, Spot, Vec3 } from "./types";

export const FIX_LABEL = "Fix proposals are valid within the model (box geometry, assumed gun G1); confirm in the plant's simulation tool.";
/** ASSUMPTION: length of a C-gun jaw arm near the tip, used by the jaw-width lever. */
export const JAW_LENGTH_M = 0.25;
/** ASSUMPTION: the slim jaw arm is side-mounted, its surface tangent to the electrode axis (offset = radius). */
export const JAW_SIDE_MOUNTED = true;
/** ASSUMPTION: narrowest jaw the search will propose (a physically plausible servo-gun jaw). */
export const JAW_MIN_RADIUS_M = 0.04;

/** ASSUMPTION used when the cell gives no plant tolerance: a typical spot-weld approach tolerance. */
export const DEFAULT_APPROACH_TOLERANCE_DEG = 10;

export interface FixOptions {
  /** Tilt search step and azimuth samples around the normal. */
  tiltStep_deg: number;
  azimuthSteps: number;
  /** Search past the plant tolerance up to this tilt, so the report can say how far out of tolerance a fix is. */
  searchMax_deg: number;
  reach: ReachOptions;
}
export const DEFAULT_FIX: FixOptions = { tiltStep_deg: 1, azimuthSteps: 12, searchMax_deg: 20, reach: DEFAULT_REACH };

export interface TiltFix {
  spot: string;
  lever: "approach_tolerance";
  fixed: boolean;
  /** Smallest tilt of the gun axis off the normal that some robot reaches (deg), and its direction. */
  tilt_deg: number | null;
  azimuth_deg: number | null;
  robot: string | null;
  within_plant_tolerance: boolean;
  /** Re-verification of the proposed pose: full reach solve on the tilted spot. */
  clearance_mm: number | null;
  /** Normal to feed back to the plan (gun axis), when fixed. */
  n_tilted: Vec3 | null;
  note: string;
}

export interface JawFix {
  spot: string;
  lever: "jaw_width";
  fixed: boolean;
  robot: string | null;
  /** Widest jaw radius that reaches the spot, and the narrowing from the current gun radius, mm. */
  jaw_radius_mm: number | null;
  narrowing_mm: number | null;
  clearance_mm: number | null;
  /** Gun tilt combined with the jaw (0 = on the normal), and the gun axis normal it implies. */
  tilt_deg: number | null;
  azimuth_deg: number | null;
  n_used: Vec3 | null;
  note: string;
}

export interface FixReport {
  label: string;
  plant_tolerance_deg: number;
  tolerance_source: "cell" | "assumption";
  proposals: TiltFix[];
  side_effects: {
    applied: string[];
    makespan_before_s: number;
    makespan_after_s: number;
    available_s: number;
    meets_takt_after: boolean;
    spots_lost: string[];
    unreachable_after: string[];
    per_robot_cycle_change_s: Record<string, number>;
  } | null;
  /** Jaw-width lever: per-spot proposals, the jaw each robot would need, and side effects of fitting it. */
  jaw: {
    length_m: number;
    proposals: JawFix[];
    per_robot_jaw_radius_mm: Record<string, number>;
    side_effects: FixReport["side_effects"];
  };
}

const r4 = (x: number) => Math.round(x * 1e4) / 1e4;

/** Deterministic unit vectors perpendicular to n. */
function basis(n: Vec3): [Vec3, Vec3] {
  const e: Vec3 = Math.abs(n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const u = normalize(cross(n, e));
  return [u, cross(n, u)];
}

/** n tilted by `tilt` (rad) toward azimuth `az` (rad) in the plane perpendicular to n. */
export function tiltNormal(n: Vec3, tilt: number, az: number): Vec3 {
  const [u, v] = basis(n);
  return normalize(add(scale(n, Math.cos(tilt)), scale(add(scale(u, Math.cos(az)), scale(v, Math.sin(az))), Math.sin(tilt))));
}

/** Smallest tilt that makes `spot` reachable by any robot, searched in steps up to opt.searchMax_deg. */
export function minTilt(spot: Spot, robots: PlacedRobot[], body: Body, cell: Cell, tol_deg: number, opt: FixOptions = DEFAULT_FIX): TiltFix {
  const boxes = obstaclesOf(body, cell);
  for (let t = opt.tiltStep_deg; t <= opt.searchMax_deg + 1e-9; t += opt.tiltStep_deg) {
    let best: { az: number; robot: string; clr: number; n: Vec3 } | null = null;
    for (let k = 0; k < opt.azimuthSteps; k++) {
      const az = (360 * k) / opt.azimuthSteps;
      const n = tiltNormal(spot.n, t * DEG, az * DEG);
      for (const r of robots) {
        const c = reachOne(r, { ...spot, n }, boxes, cell.clearance_margin_m, opt.reach);
        if (c.best && (!best || c.best.clearance_m > best.clr + 1e-9)) best = { az, robot: r.inst.id, clr: c.best.clearance_m, n };
      }
    }
    if (best) {
      return {
        spot: spot.id, lever: "approach_tolerance", fixed: true, tilt_deg: r4(t), azimuth_deg: best.az, robot: best.robot,
        within_plant_tolerance: t <= tol_deg + 1e-9, clearance_mm: r4(best.clr * 1000), n_tilted: best.n.map(r4) as Vec3,
        note: t <= tol_deg + 1e-9
          ? `reachable by ${best.robot} with the gun tilted ${r4(t)} deg off the normal (plant tolerance ${tol_deg} deg)`
          : `needs ${r4(t)} deg, outside the plant tolerance of ${tol_deg} deg: ask whether this joint accepts it, or use another lever`,
      };
    }
  }
  return {
    spot: spot.id, lever: "approach_tolerance", fixed: false, tilt_deg: null, azimuth_deg: null, robot: null,
    within_plant_tolerance: false, clearance_mm: null, n_tilted: null,
    note: `not reachable with up to ${opt.searchMax_deg} deg of tilt: this lever cannot fix it (try base offset, riser or gun variant)`,
  };
}

/**
 * Widest jaw (radius stepped down from the gun body radius) with which some robot reaches `spot`,
 * optionally combined with a gun tilt within the plant tolerance (smallest tilt first, then widest jaw).
 */
export function minJaw(spot: Spot, cell: Cell, models: Record<string, RobotModel>, body: Body, opt: FixOptions = DEFAULT_FIX, step_m = 0.005, tol_deg = 0): JawFix {
  const boxes = obstaclesOf(body, cell);
  const tilts = [0];
  for (let t = 2; t <= tol_deg + 1e-9; t += 2) tilts.push(t);
  const azs = [0, 45, 90, 135, 180, 225, 270, 315];
  for (const t of tilts) {
    let best: { robot: string; r: number; clr: number; gunR: number; az: number } | null = null;
    for (const az of t === 0 ? [0] : azs) {
      const sp = t === 0 ? spot : { ...spot, n: tiltNormal(spot.n, t * DEG, az * DEG) };
      for (const ri of cell.robots) {
        const m = models[ri.model];
        const gunR = Math.max(m.link_radii_m.wrist, ri.tool.radius_m);
        for (let r = gunR - step_m; r >= JAW_MIN_RADIUS_M - 1e-9; r -= step_m) {
          if (best && r < best.r - 1e-9) break; // cannot beat the widest found at this tilt
          const pr = placeRobot({ ...ri, tool: { ...ri.tool, jaw: { radius_m: r4(r), length_m: JAW_LENGTH_M, offset_m: JAW_SIDE_MOUNTED ? r4(r) : 0 } } }, m);
          const c = reachOne(pr, sp, boxes, cell.clearance_margin_m, opt.reach);
          if (c.best) {
            if (!best || r > best.r + 1e-9 || (Math.abs(r - best.r) < 1e-9 && c.best.clearance_m > best.clr)) best = { robot: ri.id, r: r4(r), clr: c.best.clearance_m, gunR, az };
            break;
          }
        }
      }
    }
    if (best) {
      const tiltTxt = t === 0 ? "" : ` and the gun tilted ${t} deg off the normal (plant tolerance ${tol_deg} deg)`;
      return {
        spot: spot.id, lever: "jaw_width", fixed: true, robot: best.robot, jaw_radius_mm: r4(best.r * 1000), narrowing_mm: r4((best.gunR - best.r) * 1000),
        clearance_mm: r4(best.clr * 1000), tilt_deg: t, azimuth_deg: t === 0 ? null : best.az,
        n_used: (t === 0 ? spot.n : tiltNormal(spot.n, t * DEG, best.az * DEG)).map(r4) as Vec3,
        note: `reachable by ${best.robot} with a side-mounted jaw of ${r4(best.r * 1000)} mm radius over the last ${JAW_LENGTH_M * 1000} mm (gun body ${r4(best.gunR * 1000)} mm)${tiltTxt}`,
      };
    }
  }
  return { spot: spot.id, lever: "jaw_width", fixed: false, robot: null, jaw_radius_mm: null, narrowing_mm: null, clearance_mm: null, tilt_deg: null, azimuth_deg: null, n_used: null,
    note: `not reachable with a side-mounted jaw down to ${JAW_MIN_RADIUS_M * 1000} mm radius${tol_deg ? ` and up to ${tol_deg} deg of tilt` : ""}: this lever cannot fix it` };
}

async function sideEffects(body: Body, cell: Cell, body2: Body, cell2: Cell, models: Record<string, RobotModel>, applied: string[], runOpt: RunOptions): Promise<FixReport["side_effects"]> {
  const before = await run(body, cell, models, runOpt);
  const after = await run(body2, cell2, models, runOpt);
  const assignedBefore = new Set(before.results.robots.flatMap((r) => r.spots));
  const assignedAfter = new Set(after.results.robots.flatMap((r) => r.spots));
  return {
    applied,
    makespan_before_s: before.results.makespan_s,
    makespan_after_s: after.results.makespan_s,
    available_s: after.results.available_s ?? after.results.takt_s,
    meets_takt_after: !after.results.infeasible,
    spots_lost: [...assignedBefore].filter((id) => !assignedAfter.has(id)).sort(),
    unreachable_after: after.results.unreachable.map((u) => u.spot),
    per_robot_cycle_change_s: Object.fromEntries(after.results.robots.map((r) => {
      const b = before.results.robots.find((x) => x.robot === r.robot)!;
      return [r.robot, r4(r.cycle_s - b.cycle_s)];
    })),
  };
}

/**
 * Approach-tolerance lever for every unreachable spot, then side effects: apply the fixes that are
 * within plant tolerance and re-run the full pipeline (reach, allocation, sequencing, rebalancing).
 */
export async function proposeFixes(
  body: Body, cell: Cell, models: Record<string, RobotModel>, opt: FixOptions = DEFAULT_FIX, runOpt: RunOptions = {},
): Promise<FixReport> {
  const tol = cell.approach_tolerance_deg ?? DEFAULT_APPROACH_TOLERANCE_DEG;
  const robots = cell.robots.map((ri) => placeRobot(ri, models[ri.model]));
  const R = reach(body, cell, models, opt.reach);
  const proposals = R.unreachable.map((u) => minTilt(body.spots.find((s) => s.id === u.spot)!, robots, body, cell, tol, opt));

  const apply = proposals.filter((p) => p.fixed && p.within_plant_tolerance);
  let side_effects: FixReport["side_effects"] = null;
  if (apply.length) {
    const tilted = new Map(apply.map((p) => [p.spot, p.n_tilted!]));
    const body2: Body = { ...body, spots: body.spots.map((s) => (tilted.has(s.id) ? { ...s, n: tilted.get(s.id)! } : s)) };
    side_effects = await sideEffects(body, cell, body2, cell, models, apply.map((p) => p.spot), runOpt);
  }

  // jaw-width lever: each robot gets the jaw its hardest proposed spot needs
  const jawProps = R.unreachable.map((u) => minJaw(body.spots.find((s) => s.id === u.spot)!, cell, models, body, opt, 0.005, tol));
  const perRobot: Record<string, number> = {};
  for (const j of jawProps) if (j.fixed) perRobot[j.robot!] = Math.min(perRobot[j.robot!] ?? Infinity, j.jaw_radius_mm!);
  let jawSide: FixReport["side_effects"] = null;
  if (Object.keys(perRobot).length) {
    const cell2: Cell = { ...cell, robots: cell.robots.map((ri) => (perRobot[ri.id] !== undefined
      ? { ...ri, tool: { ...ri.tool, jaw: { radius_m: perRobot[ri.id] / 1000, length_m: JAW_LENGTH_M, offset_m: JAW_SIDE_MOUNTED ? perRobot[ri.id] / 1000 : 0 } } } : ri)) };
    const nUsed = new Map(jawProps.filter((j) => j.fixed && j.tilt_deg).map((j) => [j.spot, j.n_used!]));
    const body2: Body = { ...body, spots: body.spots.map((s) => (nUsed.has(s.id) ? { ...s, n: nUsed.get(s.id)! } : s)) };
    jawSide = await sideEffects(body, cell, body2, cell2, models, jawProps.filter((j) => j.fixed).map((j) => j.spot), runOpt);
  }
  const jaw = { length_m: JAW_LENGTH_M, proposals: jawProps, per_robot_jaw_radius_mm: perRobot, side_effects: jawSide };
  return { label: FIX_LABEL, plant_tolerance_deg: tol, tolerance_source: cell.approach_tolerance_deg === undefined ? "assumption" : "cell", proposals, side_effects, jaw };
}
