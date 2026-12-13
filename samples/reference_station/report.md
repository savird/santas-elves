# Cell plan: ref_underbody_respot_4r / ref_sedan_underbody_v1

**Verdict:** meets takt. Makespan 36.5721 s vs 42 s available (takt 52 s - transfer 10 s). Lower bound 31.6053 s.

**Checks:** 30/33 pass.

> Estimates within the model: body and fixtures as boxes; generic servo C-gun (assumption) with throat not collision-checked; synchronized trapezoidal joint profiles standing in for TOPP-RA, settle calibrated to FANUC's 0.412 s / 50 mm figure; robots kept 50 mm apart on capsule models by prioritized waits; transfers routed through a fixed family of joint vias, not a general motion planner (moves it cannot clear are flagged by the path-clearance check). Confirm in the plant's simulation tool before use on the floor.

## Robots

| robot | spots | cycle s | travel s | weld s | wait s |
|---|---:|---:|---:|---:|---:|
| R1 | 31 | 36.4073 | 11.0863 | 24.721 | 0.6 |
| R2 | 32 | 36.5721 | 12.4058 | 24.1663 | 0 |
| R3 | 31 | 35.8073 | 11.0863 | 24.721 | 0 |
| R4 | 32 | 36.5721 | 12.4058 | 24.1663 | 0 |

## Unreachable spots (10)

| spot | reason | closest miss mm | detail |
|---|---|---:|---|
| TNL01 | collision | 66.0577 | R4: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNL02 | collision | 66.0577 | R1: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNL03 | collision | 66.0577 | R1: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNL04 | collision | 66.0577 | R2: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNL05 | collision | 66.0577 | R2: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNR01 | collision | 66.0577 | R3: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNR02 | collision | 66.0577 | R4: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNR03 | collision | 66.0577 | R3: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNR04 | collision | 66.0577 | R4: gun vs tunnel: 66 mm short of the 20 mm clearance margin |
| TNR05 | collision | 66.0577 | R4: gun vs tunnel: 66 mm short of the 20 mm clearance margin |

## Interlocks (1)

| robot | waits after | for | wait s |
|---|---|---|---:|
| R1 | RKL19 | R2 beyond 50 mm | 0.6 |

## Rebalancing

16 moves tried, 2 kept.

- (reverse R2 sequence): R2 -> R2, makespan 53.8073 -> 48.6073 s
- (reverse R3 sequence): R3 -> R3, makespan 48.6073 -> 36.5721 s

## Failing checks (3)

- **clearance** R2 path clearance (conservative advancement, min step 0.1 deg): 2 (limit 0)
- **clearance** R4 path clearance (conservative advancement, min step 0.1 deg): 2 (limit 0)
- **allocation** all spots reachable: 10 (limit 0)

## Warnings

- R2: 2 transfer leg(s) with no clear via (into RLU04, RRL11); kept direct, path-clearance check will fail
- R4: 2 transfer leg(s) with no clear via (into RRU01, RKR08); kept direct, path-clearance check will fail

Inputs: body sha256 `c2199ba77cf0a25bdd79d3691691dba07b052cd6ea644056871653970889b66a`, cell sha256 `869fcf4345b8dd27164dad6163c2e10fcff6d95cd92baf672f092644d47904be`.
