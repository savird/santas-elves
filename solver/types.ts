// Contract types shared between the solver (Person A) and the viewer (Person B).
// Rule: only ever ADD fields. Units are in field names (_m, _rad, _s, _mm).

export type Vec3 = [number, number, number];
/** 3x3 rotation matrix, row-major: R[row][col]. */
export type Mat3 = [Vec3, Vec3, Vec3];
export interface Pose { p: Vec3; R: Mat3 }

/** Pose as written in files: position plus fixed-axis roll/pitch/yaw (URDF convention: R = Rz(yaw) Ry(pitch) Rx(roll)). */
export interface PoseSpec { p_m: Vec3; rpy_rad: Vec3 }

/** Axis-aligned box, world frame. */
export interface Box { id: string; min_m: Vec3; max_m: Vec3 }

// ---------------------------------------------------------------- robot library

export interface JointSpec {
  name: string;
  min_rad: number;
  max_rad: number;
  vmax_rad_s: number;
  source?: unknown;
}

export interface OpwParams {
  type: "opw";
  a1_m: number; a2_m: number; b_m: number;
  c1_m: number; c2_m: number; c3_m: number; c4_m: number;
  offsets_rad: number[];      // length 6
  sign_corrections: number[]; // length 6, each +1 or -1
  source?: string;
}

export interface RobotModel {
  schema_version: number;
  model_id: string;
  name: string;
  reach_m: number;
  kinematics: OpwParams;
  joints: JointSpec[];          // length 6
  /** Timing model: a_max_j = vmax_j / t_acc_s; settle_s is added once per stop at a weld spot. */
  timing: { t_acc_s: number; settle_s: number; calibration: string; source?: unknown };
  link_radii_m: { base: number; upper_arm: number; forearm: number; wrist: number; source?: string };
  [extra: string]: unknown;
}

// ---------------------------------------------------------------- body (input)

export interface SheetLayer { thickness_mm: number; material: string }

/** Plant weld schedule; when present it wins over the sheet-stack rule of thumb. */
export interface WeldSchedule {
  squeeze_cycles?: number;
  weld_cycles?: number;
  hold_cycles?: number;
  current_kA?: number;
  force_kN?: number;
  mains_hz?: number;
}

export interface Spot {
  id: string;
  p_m: Vec3;
  /** Surface normal; the gun approaches along -n. Re-normalized on load. */
  n: Vec3;
  sheet_stack: SheetLayer[];
  gun?: string;
  weld_schedule?: WeldSchedule;
}

export interface Body {
  schema_version: number;
  body_id: string;
  spots: Spot[];
  /** Coarse collision geometry for the body (boxes; SDF from mesh is a later upgrade). */
  obstacles?: Box[];
  mesh?: string;
}

// ---------------------------------------------------------------- cell (input)

export interface Tool {
  id: string;
  /** Flange -> TCP transform. TCP z-axis is the gun approach axis (points into the part). */
  tcp: PoseSpec;
  /** Capsule radius of the gun body, m. */
  radius_m: number;
  /** The gun capsule surface stops this far short of the TCP (the throat around the sheet flange is not collision-checked). */
  throat_m: number;
  /** Servo gun close time; overlaps the approach move. */
  close_s: number;
  /** Gun open time after hold; adds to dwell. */
  open_s: number;
  /** Free-text provenance, e.g. "ASSUMPTION: generic servo C-gun". */
  source?: string;
  /**
   * Optional slimmer jaw: the last `length_m` of the gun before the throat is a capsule of
   * `radius_m` instead of the gun-body radius, its axis shifted `offset_m` sideways (along the TCP
   * x-axis) from the electrode axis, as on a C-gun whose jaw arm runs beside the electrode.
   * Absent: the gun is one capsule (v1 behaviour).
   */
  jaw?: { radius_m: number; length_m: number; offset_m?: number };
}

export interface RobotInstance {
  id: string;
  model: string;          // RobotModel.model_id
  base: PoseSpec;         // world <- robot base_link
  home_q_rad: number[];   // length 6
  tool: Tool;
}

export interface Zone { id: string; box: Box }

export interface Cell {
  schema_version: number;
  cell_id: string;
  takt_s: number;
  transfer_s: number;
  utilization_target: number;
  clearance_margin_m: number;
  robots: RobotInstance[];
  fixtures?: Box[];
  zones?: Zone[];
  /** Mains frequency for weld-cycle counts. Default 60. */
  mains_hz?: number;
  /**
   * Optional work sectors: robot id -> box. A robot is only allocated spots inside its sector (when it
   * has one). A standard cell-design rule that keeps robots on opposite sides out of each other's way.
   */
  sectors?: Record<string, { min_m: Vec3; max_m: Vec3 }>;
  /**
   * Plant's accepted tilt of the gun axis off the surface normal, deg. Used by the fix proposals
   * (approach-tolerance lever); the base plan always welds on the normal. Absent: 10 (assumption).
   */
  approach_tolerance_deg?: number;
  /** Discretize shared zones into cubes of this size (m). Used when `zones` is absent. Default 0.5. */
  zone_grid_m?: number;
  /** Retract / approach distance along the spot normal between seams, m. Default 0.05. */
  retract_m?: number;
}

// ---------------------------------------------------------------- outputs (draft; additive only)

export interface CheckRecord {
  stage: "inputs" | "ik" | "clearance" | "allocation" | "zones" | "timing" | "takt";
  name: string;
  pass: boolean;
  value: number | string | null;
  limit: number | string | null;
  evidence: unknown;
}

export interface Waypoint { t_s: number; q_rad: number[] }

export interface RobotResult {
  robot: string;
  spots: string[];          // visit order, excluding HOME
  cycle_s: number;
  travel_s: number;
  weld_s: number;
  wait_s: number;
  waypoints?: Waypoint[];
  /** Gantt rows: what the robot does when. `at` is the move's destination, the spot welded, or where it waits. */
  timeline?: { kind: "move" | "weld" | "wait"; t0_s: number; t1_s: number; at: string }[];
}

export interface SpotResult {
  spot: string;
  robot: string | null;
  /** Gun rotation about its axis chosen by the reach sweep, rad. */
  psi_rad: number | null;
  q_rad: number[] | null;
  dwell_s: number;
  min_clearance_m: number | null;
}

export interface Results {
  schema_version: number;
  body_id: string;
  cell_id: string;
  takt_s: number;
  makespan_s: number;
  lower_bound_s: number;
  /** Human-readable statement of what is approximated, e.g. "trapezoidal profiles standing in for TOPP-RA". */
  model_note: string;
  /** Calibration tag of the timing model, e.g. "r2000ic-50mm-0.412s v1". */
  timing_calibration: string;
  robots: RobotResult[];
  spots: SpotResult[];
  unreachable: { spot: string; reason: "out_of_reach" | "joint_limit" | "singular" | "collision"; closest_miss_mm: number | null; detail: string }[];
  interlocks: { robot: string; zone: string; request_after: string; released_by: string; wait_s?: number; t_request_s?: number; cells?: string[] }[];
  /** The zones scheduled against (hand-drawn boxes from the cell, or generated grid cubes). */
  zones_used?: { id: string; min_m: Vec3; max_m: Vec3 }[];
  /** Zone occupancy chart rows. */
  occupancy?: { robot: string; zone: string; t0_s: number; t1_s: number }[];
  moves: { spot: string; from: string; to: string; makespan_before_s: number; makespan_after_s: number; kept: boolean }[];
  infeasible: boolean;
  /** takt_s - transfer_s: the time each robot actually has. */
  available_s?: number;
  transfer_s?: number;
  alloc?: { status: string; milp_estimate_s: number; lower_bound_note: string };
  /** Zone priority order (highest cycle time first). */
  zone_priority?: string[];
  /** What was solved, so `verify` can recompute every check from results.json + these inputs. */
  inputs?: { body_path: string | null; cell_path: string | null; body_sha256: string; cell_sha256: string; robot_models: string[] };
}
