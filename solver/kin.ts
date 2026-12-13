// OPW (ortho-parallel basis + spherical wrist) kinematics.
// Brandstötter, Angerer, Hofbaur, "An Analytical Solution of the Inverse Kinematics Problem of
// Industrial Serial Manipulators with an Ortho-parallel Basis and a Spherical Wrist", ARW 2014.
// Parameter and joint conventions follow ROS-Industrial's opw_kinematics, so the joint values
// here are the robot's (URDF) joint values and the end frame is ROS-I `tool0` (flange).

import {
  add, col, compose, cross, dist, fromCols, invert, matMul, matVec, normalize, poseFromSpec,
  rotAngle, rotAxis, scale, sub, wrapPi,
} from "./math";
import type { Mat3, OpwParams, Pose, RobotInstance, RobotModel, Vec3 } from "./types";

export type Q = number[]; // 6 joint values, rad

/** Joint values (robot convention) -> OPW internal angles. */
const toInternal = (k: OpwParams, q: Q) => q.map((v, i) => v * k.sign_corrections[i] - k.offsets_rad[i]);

interface Internal { wc: Vec3; R0c: Mat3; Rce: Mat3; shoulder: Vec3; elbow: Vec3 }

function chain(k: OpwParams, q: Q): Internal {
  const t = toInternal(k, q);
  const psi3 = Math.atan2(k.a2_m, k.c3_m);
  const kk = Math.hypot(k.a2_m, k.c3_m);
  const cx1 = k.c2_m * Math.sin(t[1]) + kk * Math.sin(t[1] + t[2] + psi3) + k.a1_m;
  const cy1 = k.b_m;
  const cz1 = k.c2_m * Math.cos(t[1]) + kk * Math.cos(t[1] + t[2] + psi3);
  const c0 = Math.cos(t[0]), s0 = Math.sin(t[0]);
  const wc: Vec3 = [cx1 * c0 - cy1 * s0, cx1 * s0 + cy1 * c0, cz1 + k.c1_m];

  const [s1, s2, s3, s4, s5, s6] = t.map(Math.sin);
  const [c1, c2, c3, c4, c5, c6] = t.map(Math.cos);
  const R0c: Mat3 = [
    [c1 * c2 * c3 - c1 * s2 * s3, -s1, c1 * c2 * s3 + c1 * s2 * c3],
    [s1 * c2 * c3 - s1 * s2 * s3, c1, s1 * c2 * s3 + s1 * s2 * c3],
    [-s2 * c3 - c2 * s3, 0, -s2 * s3 + c2 * c3],
  ];
  const Rce: Mat3 = [
    [c4 * c5 * c6 - s4 * s6, -c4 * c5 * s6 - s4 * c6, c4 * s5],
    [s4 * c5 * c6 + c4 * s6, -s4 * c5 * s6 + c4 * c6, s4 * s5],
    [-s5 * c6, s5 * s6, c5],
  ];
  const shoulder: Vec3 = [k.a1_m * c0 - k.b_m * s0, k.a1_m * s0 + k.b_m * c0, k.c1_m];
  const ex = k.a1_m + k.c2_m * s2;
  const elbow: Vec3 = [ex * c0 - k.b_m * s0, ex * s0 + k.b_m * c0, k.c1_m + k.c2_m * c2];
  return { wc, R0c, Rce, shoulder, elbow };
}

/** Forward kinematics of the bare arm: base_link -> tool0 (flange). */
export function opwFk(k: OpwParams, q: Q): Pose {
  const { wc, R0c, Rce } = chain(k, q);
  const R = matMul(R0c, Rce);
  return { p: add(wc, scale(col(R, 2), k.c4_m)), R };
}

/**
 * Closed-form IK: base_link -> tool0 pose. Returns up to 8 solutions in robot joint convention,
 * each joint wrapped to (-pi, pi]. Solutions with no real answer (target out of reach) are dropped.
 * Joint limits are NOT applied here; see withinLimits.
 */
export function opwIk(k: OpwParams, T: Pose): Q[] {
  const M = T.R;
  const z = col(M, 2);
  const c = [T.p[0] - k.c4_m * z[0], T.p[1] - k.c4_m * z[1], T.p[2] - k.c4_m * z[2]];

  const nx1 = Math.sqrt(c[0] * c[0] + c[1] * c[1] - k.b_m * k.b_m) - k.a1_m;
  const tmp1 = Math.atan2(c[1], c[0]);
  const tmp2 = Math.atan2(k.b_m, nx1 + k.a1_m);
  const th1i = tmp1 - tmp2;
  const th1ii = tmp1 + tmp2 - Math.PI;

  const tmp3 = c[2] - k.c1_m;
  const s1_2 = nx1 * nx1 + tmp3 * tmp3;
  const tmp4 = nx1 + 2 * k.a1_m;
  const s2_2 = tmp4 * tmp4 + tmp3 * tmp3;
  const kappa_2 = k.a2_m * k.a2_m + k.c3_m * k.c3_m;
  const c2_2 = k.c2_m * k.c2_m;

  const tmp5 = s1_2 + c2_2 - kappa_2;
  const s1 = Math.sqrt(s1_2), s2 = Math.sqrt(s2_2);
  const tmp13 = Math.acos(tmp5 / (2 * s1 * k.c2_m));
  const tmp14 = Math.atan2(nx1, tmp3);
  const th2i = -tmp13 + tmp14;
  const th2ii = tmp13 + tmp14;

  const tmp6 = s2_2 + c2_2 - kappa_2;
  const tmp15 = Math.acos(tmp6 / (2 * s2 * k.c2_m));
  const tmp16 = Math.atan2(nx1 + 2 * k.a1_m, tmp3);
  const th2iii = -tmp15 - tmp16;
  const th2iv = tmp15 - tmp16;

  const tmp7 = s1_2 - c2_2 - kappa_2;
  const tmp8 = s2_2 - c2_2 - kappa_2;
  const tmp9 = 2 * k.c2_m * Math.sqrt(kappa_2);
  const tmp10 = Math.atan2(k.a2_m, k.c3_m);
  const tmp11 = Math.acos(tmp7 / tmp9);
  const tmp12 = Math.acos(tmp8 / tmp9);
  const th3i = tmp11 - tmp10;
  const th3ii = -tmp11 - tmp10;
  const th3iii = tmp12 - tmp10;
  const th3iv = -tmp12 - tmp10;

  const arm: [number, number, number][] = [
    [th1i, th2i, th3i],
    [th1i, th2ii, th3ii],
    [th1ii, th2iii, th3iii],
    [th1ii, th2iv, th3iv],
  ];

  const out: Q[] = [];
  for (const flip of [false, true]) {
    for (const [t1, t2, t3] of arm) {
      const sn1 = Math.sin(t1), cs1 = Math.cos(t1);
      const s23 = Math.sin(t2 + t3), c23 = Math.cos(t2 + t3);
      const m = M[0][2] * s23 * cs1 + M[1][2] * s23 * sn1 + M[2][2] * c23;
      let t5 = Math.atan2(Math.sqrt(Math.max(0, 1 - m * m)), m);
      let t4 = Math.atan2(
        M[1][2] * cs1 - M[0][2] * sn1,
        M[0][2] * c23 * cs1 + M[1][2] * c23 * sn1 - M[2][2] * s23,
      );
      let t6 = Math.atan2(
        M[0][1] * s23 * cs1 + M[1][1] * s23 * sn1 + M[2][1] * c23,
        -M[0][0] * s23 * cs1 - M[1][0] * s23 * sn1 - M[2][0] * c23,
      );
      if (flip) { t4 += Math.PI; t5 = -t5; t6 -= Math.PI; }
      const internal = [t1, t2, t3, t4, t5, t6];
      if (!internal.every(Number.isFinite)) continue;
      out.push(internal.map((v, i) => wrapPi((v + k.offsets_rad[i]) * k.sign_corrections[i])));
    }
  }
  return out;
}

// ---------------------------------------------------------------- limits

/** Joints 4 and 6 have +/-360 deg travel; they are carried but never bind for wrapped IK output. */
export function withinLimits(model: RobotModel, q: Q, tol = 1e-9): boolean {
  return model.joints.every((j, i) => q[i] >= j.min_rad - tol && q[i] <= j.max_rad + tol);
}

/** Index of the first joint outside its limits, or -1. */
export function violatedJoint(model: RobotModel, q: Q, tol = 1e-9): number {
  return model.joints.findIndex((j, i) => q[i] < j.min_rad - tol || q[i] > j.max_rad + tol);
}

/** Bring each joint to the representative (q + 2*pi*n) closest to the reference, if still in limits. */
export function nearestBranch(model: RobotModel, q: Q, ref: Q): Q {
  return q.map((v, i) => {
    const j = model.joints[i];
    let best = v;
    for (const n of [-1, 1]) {
      const c = v + n * 2 * Math.PI;
      if (c >= j.min_rad && c <= j.max_rad && Math.abs(c - ref[i]) < Math.abs(best - ref[i])) best = c;
    }
    return best;
  });
}

// ---------------------------------------------------------------- robot in a cell

export interface PlacedRobot {
  inst: RobotInstance;
  model: RobotModel;
  base: Pose;      // world <- base_link
  baseInv: Pose;   // base_link <- world
  tool: Pose;      // tool0 <- TCP
  toolInv: Pose;
}

export function placeRobot(inst: RobotInstance, model: RobotModel): PlacedRobot {
  const base = poseFromSpec(inst.base);
  const tool = poseFromSpec(inst.tool.tcp);
  return { inst, model, base, baseInv: invert(base), tool, toolInv: invert(tool) };
}

export interface FkResult {
  /** World pose of the gun TCP. */
  tip: Pose;
  flange: Pose;
  wristCentre: Vec3;
  /** World points along the arm: base, shoulder, elbow, wrist centre, flange, TCP. */
  joints: Vec3[];
}

export function fk(r: PlacedRobot, q: Q): FkResult {
  const k = r.model.kinematics;
  const ch = chain(k, q);
  const R = matMul(ch.R0c, ch.Rce);
  const flangeB: Pose = { p: add(ch.wc, scale(col(R, 2), k.c4_m)), R };
  const flange = compose(r.base, flangeB);
  const tip = compose(flange, r.tool);
  const w = (p: Vec3) => add(r.base.p, matVec(r.base.R, p));
  return {
    tip,
    flange,
    wristCentre: w(ch.wc),
    joints: [r.base.p, w(ch.shoulder), w(ch.elbow), w(ch.wc), flange.p, tip.p],
  };
}

/** IK for a world-frame TCP target. Returns raw OPW solutions (no limit filtering). */
export function ik(r: PlacedRobot, target: Pose): Q[] {
  const flangeWorld = compose(target, r.toolInv);
  return opwIk(r.model.kinematics, compose(r.baseInv, flangeWorld));
}

/** Position error (m) and orientation error (rad) of FK(q) against a world TCP target. */
export function fkError(r: PlacedRobot, q: Q, target: Pose): { pos_m: number; rot_rad: number } {
  const { tip } = fk(r, q);
  return { pos_m: dist(tip.p, target.p), rot_rad: rotAngle(tip.R, target.R) };
}

export interface Capsule { name: string; a: Vec3; b: Vec3; r: number }

/** Collision capsules: base column, upper arm, forearm, gun. Radii from the robot library/tool. */
export function capsules(r: PlacedRobot, q: Q): Capsule[] {
  const f = fk(r, q);
  const j = f.joints;
  const rad = r.model.link_radii_m;
  // the gun capsule's surface stops `throat_m` back from the TCP along the approach axis: the throat
  // that straddles the sheet flange is not collision-checked (labelled simplification)
  const tool = r.inst.tool;
  const gunR = Math.max(rad.wrist, tool.radius_m);
  const z = col(f.tip.R, 2);
  const arm: Capsule[] = [
    { name: "base", a: j[0], b: j[1], r: rad.base },
    { name: "upper_arm", a: j[1], b: j[2], r: rad.upper_arm },
    { name: "forearm", a: j[2], b: j[3], r: rad.forearm },
  ];
  if (!tool.jaw) return [...arm, { name: "gun", a: j[3], b: sub(f.tip.p, scale(z, tool.throat_m + gunR)), r: gunR }];
  // gun body ends (surface) at throat + jaw length behind the TCP; the jaw runs from there to the throat
  const { radius_m: jr, length_m: jl } = tool.jaw;
  const off = scale(col(f.tip.R, 0), tool.jaw.offset_m ?? 0);
  return [
    ...arm,
    { name: "gun", a: j[3], b: sub(f.tip.p, scale(z, tool.throat_m + jl + gunR)), r: gunR },
    { name: "jaw", a: add(sub(f.tip.p, scale(z, tool.throat_m + jl)), off), b: add(sub(f.tip.p, scale(z, tool.throat_m + jr)), off), r: jr },
  ];
}

// ---------------------------------------------------------------- spot frames

/**
 * TCP target frame for a weld spot: z = -n (gun approaches into the surface), rotated by psi
 * about that axis. The reference x-axis is chosen deterministically from the world axes.
 */
export function spotFrame(p: Vec3, n: Vec3, psi: number): Pose {
  const z = normalize(scale(n, -1));
  const ref: Vec3 = Math.abs(z[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const x0 = normalize(cross(cross(z, ref), z));
  const x = matVec(rotAxis(z, psi), x0);
  const y = cross(z, x);
  return { p: [...p] as Vec3, R: fromCols(x, y, z) };
}

/** Manipulability proxy for this arm: |sin| of the elbow angle away from the stretched singularity. */
export function elbowConditioning(k: OpwParams, q: Q): number {
  const t = toInternal(k, q);
  const psi3 = Math.atan2(k.a2_m, k.c3_m);
  return Math.abs(Math.sin(t[2] + psi3)) * k.c2_m * Math.hypot(k.a2_m, k.c3_m);
}

/** Wrist conditioning: |sin q5| (0 at the wrist singularity). */
export const wristConditioning = (q: Q) => Math.abs(Math.sin(q[4]));
