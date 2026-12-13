// Fix proposals (approach-tolerance lever): tiltNormal geometry, minTilt minimality and
// re-verification, proposeFixes bookkeeping and determinism. Uses coarse search options and a
// small slice of the reference station so the file runs in seconds.
import { describe, expect, it } from "vitest";
import bodyJson from "../fixtures/reference_station/body.json";
import cellJson from "../fixtures/reference_station/cell.json";
import robotJson from "../robots/fanuc_r2000ic_210f.json";
import { DEFAULT_APPROACH_TOLERANCE_DEG, FIX_LABEL, minTilt, proposeFixes, tiltNormal, type FixOptions } from "../solver/fixes";
import { canonicalJson } from "../solver/hash";
import { loadBody, loadCell, loadRobotModel } from "../solver/io";
import { placeRobot } from "../solver/kin";
import { DEG, dot, norm, normalize } from "../solver/math";
import { DEFAULT_REACH, obstaclesOf, reach, reachOne } from "../solver/reach";
import type { Body, Cell, Spot, Vec3 } from "../solver/types";

const body = loadBody(structuredClone(bodyJson)).value;
const cell = loadCell(structuredClone(cellJson)).value;
const model = loadRobotModel(structuredClone(robotJson)).value;
const models = { [model.model_id]: model };
const robots = cell.robots.map((ri) => placeRobot(ri, models[ri.model]));
const boxes = obstaclesOf(body, cell);

// coarse but self-consistent search: every check below re-runs reachOne with these same options
const OPT: FixOptions = { tiltStep_deg: 2, azimuthSteps: 8, searchMax_deg: 30, reach: { ...DEFAULT_REACH, psiSteps: 18 } };

const angleDeg = (a: Vec3, b: Vec3) => Math.acos(Math.max(-1, Math.min(1, dot(normalize(a), normalize(b))))) / DEG;
const spot = (id: string) => body.spots.find((s) => s.id === id)!;
const reachedByAny = (s: Spot) => robots.some((r) => reachOne(r, s, boxes, cell.clearance_margin_m, OPT.reach).best !== null);

// A reachable reference spot whose normal is tilted 30 deg: no robot reaches it on the tilted normal,
// but a smaller tilt (in another direction) recovers it.
const base = spot("FRR03");
const tilted: Spot = { ...base, id: "FRR03_T30", n: tiltNormal(base.n, 30 * DEG, 90 * DEG) };
// A tunnel spot: unfixable by this lever (reference fact: fixed=false even at 20 deg).
const tunnel = body.spots.find((s) => s.id.startsWith("TN"))!;

describe("tiltNormal", () => {
  const normals: Vec3[] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, -1], [0.3, -0.5, 0.8], [0.95, 0.1, 0.05], [-0.2, 0.9, -0.4]];
  it("returns a unit vector exactly `tilt` away from n, for every azimuth, including n parallel to x", () => {
    for (const n0 of normals) {
      const n = normalize(n0);
      for (const tilt of [0.5, 5, 10, 30, 60, 90]) {
        for (let k = 0; k < 12; k++) {
          const v = tiltNormal(n, tilt * DEG, (k * 30) * DEG);
          expect(norm(v)).toBeCloseTo(1, 12);
          expect(angleDeg(n, v)).toBeCloseTo(tilt, 6);
        }
      }
    }
  });

  it("gives n back at tilt 0", () => {
    for (const n0 of normals) {
      const n = normalize(n0);
      const v = tiltNormal(n, 0, 1.234);
      for (let i = 0; i < 3; i++) expect(v[i]).toBeCloseTo(n[i], 12);
    }
  });

  it("sweeps a cone: different azimuths give different directions", () => {
    const n: Vec3 = [1, 0, 0];
    const a = tiltNormal(n, 20 * DEG, 0), b = tiltNormal(n, 20 * DEG, Math.PI);
    expect(angleDeg(a, b)).toBeCloseTo(40, 6);
  });
});

describe("minTilt", () => {
  it("test setup: the base spot is reachable, its 30 deg tilted copy is not", () => {
    expect(reachedByAny(base)).toBe(true);
    expect(reachedByAny(tilted)).toBe(false);
  });

  const fix = minTilt(tilted, robots, body, cell, 10, OPT);

  it("finds a fix at the smallest tilt step that any robot reaches", () => {
    expect(fix.fixed).toBe(true);
    expect(fix.spot).toBe(tilted.id);
    expect(fix.lever).toBe("approach_tolerance");
    const t = fix.tilt_deg!;
    expect(t).toBeGreaterThan(0);
    expect(t).toBeLessThanOrEqual(OPT.searchMax_deg);
    expect((t / OPT.tiltStep_deg) % 1).toBeCloseTo(0, 9);
    expect(t).toBeLessThanOrEqual(30); // tilting straight back would do it, so the minimum is at most 30
    // minimality: no robot reaches the spot at any smaller step, across all azimuths
    for (let s = OPT.tiltStep_deg; s < t - 1e-9; s += OPT.tiltStep_deg) {
      for (let k = 0; k < OPT.azimuthSteps; k++) {
        const n = tiltNormal(tilted.n, s * DEG, ((360 * k) / OPT.azimuthSteps) * DEG);
        expect(reachedByAny({ ...tilted, n })).toBe(false);
      }
    }
  });

  it("returns a unit n_tilted at tilt_deg from n that re-verifies with the full reach solve", () => {
    const n = fix.n_tilted!;
    expect(norm(n)).toBeCloseTo(1, 3);            // n_tilted is rounded to 1e-4
    expect(angleDeg(tilted.n, n)).toBeCloseTo(fix.tilt_deg!, 1);
    const r = robots.find((x) => x.inst.id === fix.robot)!;
    expect(r).toBeDefined();
    const c = reachOne(r, { ...tilted, n }, boxes, cell.clearance_margin_m, OPT.reach);
    expect(c.best).not.toBeNull();
    expect(c.best!.clearance_m).toBeGreaterThanOrEqual(cell.clearance_margin_m);
    expect(fix.clearance_mm).toBeGreaterThanOrEqual(cell.clearance_margin_m * 1000 - 1e-6);
  });

  it("within_plant_tolerance is tilt_deg <= tolerance", () => {
    const t = fix.tilt_deg!;
    expect(fix.within_plant_tolerance).toBe(t <= 10);
    expect(minTilt(tilted, robots, body, cell, t, OPT).within_plant_tolerance).toBe(true);
    expect(minTilt(tilted, robots, body, cell, t - OPT.tiltStep_deg / 2, OPT).within_plant_tolerance).toBe(false);
  });

  it("reports fixed=false with nulls and a 'cannot fix' note when no tilt up to the limit works", () => {
    const f = minTilt(tunnel, robots, body, cell, 10, { ...OPT, searchMax_deg: 6 });
    expect(f.fixed).toBe(false);
    expect(f.tilt_deg).toBeNull();
    expect(f.robot).toBeNull();
    expect(f.n_tilted).toBeNull();
    expect(f.within_plant_tolerance).toBe(false);
    expect(f.note).toMatch(/cannot fix/);
  });
});

describe("proposeFixes on a small slice", async () => {
  // a few ordinary spots, the tilted spot, and two tunnel spots (unfixable)
  const tunnels = body.spots.filter((s) => s.id.startsWith("TN")).slice(0, 2);
  const slice: Body = {
    ...body,
    spots: [...body.spots.filter((s, i) => !s.id.startsWith("TN") && i % 12 === 0), tilted, ...tunnels],
  };
  const cellTol: Cell = { ...cell, approach_tolerance_deg: 15 };
  const R = reach(slice, cellTol, models, OPT.reach);
  const rep = await proposeFixes(slice, cellTol, models, OPT);

  it("test setup: the slice has the tilted spot and the tunnel spots unreachable", () => {
    const un = R.unreachable.map((u) => u.spot);
    expect(un).toContain(tilted.id);
    for (const t of tunnels) expect(un).toContain(t.id);
  });

  it("makes one proposal per unreachable spot, in reach() order, labelled", () => {
    expect(rep.proposals.map((p) => p.spot)).toEqual(R.unreachable.map((u) => u.spot));
    expect(rep.label).toBe(FIX_LABEL);
    expect(rep.tolerance_source).toBe("cell");
    expect(rep.plant_tolerance_deg).toBe(15);
    for (const p of rep.proposals.filter((x) => x.spot.startsWith("TN"))) expect(p.fixed).toBe(false);
  });

  it("applies the fixes within tolerance and re-runs: applied spots are no longer unreachable", () => {
    const within = rep.proposals.filter((p) => p.fixed && p.within_plant_tolerance).map((p) => p.spot);
    expect(within).toContain(tilted.id);
    const se = rep.side_effects!;
    expect(se).not.toBeNull();
    expect(se.applied).toEqual(within);
    for (const id of se.applied) expect(se.unreachable_after).not.toContain(id);
    for (const t of tunnels) expect(se.unreachable_after).toContain(t.id);
    expect(Object.keys(se.per_robot_cycle_change_s).sort()).toEqual(cell.robots.map((r) => r.id).sort());
    expect(se.meets_takt_after).toBe(se.makespan_after_s <= se.available_s + 1e-9);
  });

  it("uses the labelled 10 deg assumption when the cell gives no tolerance", async () => {
    const { approach_tolerance_deg: _, ...noTol } = cellTol;
    const r = await proposeFixes({ ...slice, spots: [...slice.spots.slice(0, 2), tunnels[0]] }, noTol as Cell, models, { ...OPT, searchMax_deg: 4 });
    expect(r.tolerance_source).toBe("assumption");
    expect(r.plant_tolerance_deg).toBe(DEFAULT_APPROACH_TOLERANCE_DEG);
    expect(r.label).toBe(FIX_LABEL);
  });

  it("has no side effects when no proposal is within tolerance", async () => {
    const r = await proposeFixes(slice, { ...cell, approach_tolerance_deg: 0.5 }, models, OPT);
    expect(r.proposals.some((p) => p.within_plant_tolerance)).toBe(false);
    expect(r.side_effects).toBeNull();
    expect(r.label).toBe(FIX_LABEL);
  });

  it("is deterministic", async () => {
    const again = await proposeFixes(slice, cellTol, models, OPT);
    expect(canonicalJson(again)).toBe(canonicalJson(rep));
  });
});
