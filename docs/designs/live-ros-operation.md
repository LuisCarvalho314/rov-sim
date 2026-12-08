# Live ROS 2 Operation of the Isaac Sim ROV

*   **Author:** Luis Carvalho
*   **Status:** Implemented (Stages −1 to 2 passed, 2026-12-07)
*   **Date:** 2026-12-04; outcome added 2026-12-07
*   **Predecessor:** concepts brief from the EGM brainstorm, 2026-12-04 (not
    committed; its risks are restated in Risks and Mitigations)
*   **Location:** this file is the canonical design (decision D-7). The body below
    is the reviewed plan as approved; the outcome section records what was
    built and decided, and the evidence is in `rov_ws/docs/validation.md`.

Path conventions: `rov-sim/...` is this repository (`/mnt/c/rov-sim/...` from
WSL). Every other path is in the ROS workspace `rov_ws`, except these bare
names, which are files under `rov-sim/rov_sim/` wherever they appear:
`application.py`, `cli.py`, `contract.py`, `deps.py`, `writer.py`, `live.py`.

## Outcome (2026-12-07)

Every stage passed and the author accepted Stage 2. Evidence for each line below
is in `docs/validation.md` (rov_ws), sections "Live ROS operation" and
"Localisation investigation", 2026-12-07.

**Settled decisions.**

| Decision | Outcome |
| --- | --- |
| D-2a | Wall-tied stepping on monotonic elapsed time; no fixed step, no step-rate cap. |
| D-4 | Zenoh router in the WSL container, WSL NAT mode. Kit runs in client mode with `ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/[::1]:7447"]'`, because WSL forwards ports to Windows on `::1` only. The Foxglove bridge binds `127.0.0.1`; Windows reaches it at `localhost:8765` (a TCP connect to `localhost` and `127.0.0.1` succeeds, `::1` is refused). |
| D-5 | `docker/nvblox.Dockerfile` installs `rmw_zenoh_cpp` and `zenoh_cpp_vendor` 0.2.13 and `teleop_twist_keyboard` 2.4.1, pinned. Kit keeps its bundled 0.2.9; the two interoperate. Replay is unaffected. |
| D-9 | Stereo keyframe stride 3. |
| D-10 | `COMMAND_TIMEOUT_S = 0.5`, provisional until a real keyboard's autorepeat is measured. The stop tests used emulated autorepeat at Windows' settings (500 ms delay, about 30/s). |
| D-13 | Existing contract QoS (reliable, depth 10 for images). |

**Operating procedure.** In each container shell, set `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and
the simulation `ROS_DOMAIN_ID`. Then, in this order:

1. Start the router: `ros2 run rmw_zenoh_cpp rmw_zenohd`.
2. Start Isaac with `--frames 0 --live` (Windows environment as in `rov-sim/README.md`).
3. Start the perception graph: `ros2 launch rov_bringup live.launch.yaml`.
4. Start teleop: `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p turn:=0.3`.
5. Optionally record:
   `ros2 bag record -s mcap --use-sim-time -o <bag> --topics <sensor, /tf, /tf_static, /cmd_vel, depth, /clock>`.

`turn:=0.3` is a provisional operator setting; it is not a fix for the cuVSLAM drift.
`--use-sim-time` is required on this machine: WSL's wall clock runs about 8 % fast and
is stepped back about 2.4 s every 32 s, so wall-clock log times put about 2.4 s of
messages out of order after each step. The same steps cause the periodic Zenoh
"timestamp … exceeding delta 500ms is rejected" errors, which are harmless here.
Command expiry does not depend on these clocks: Kit times each `/cmd_vel` with its own
monotonic clock.

**Measured operation (Stage 2).**
- Kit published 12.4 pairs/s on average with the full graph.
- Keys took effect 0.07–0.12 s after a key press.
- `k` stopped the vehicle on the next step; release stopped it about 0.52 s after the
  last command.
- Killing teleop and stopping the router also stopped the vehicle through the
  timeout (Stage 1).
- The regression checks pass.
- `live.launch.yaml` brings up the same nodes and topics as the manual commands. The only
  difference is the stereo node's name: `stereo_reconstruction` instead of the executable's
  default; its parameters apply either way, because `stereo.yaml` is keyed `/**:`.
- `/clock` has one publisher, the simulator, and `/tf` has none from the simulator.
- `/tf_static` lists two registered publisher endpoints (`rov_sim_live`, `cuvslam`). Only
  the simulator publishes a transform: a late transient-local subscriber received only its
  left → right transform, so there is one transform authority.

**Known limitations (out of scope; each needs its own investigation).**
- **cuVSLAM rotational drift.** In-place yaw at 0.1–0.6 rad/s gives errors of metres
  and tens of degrees, and a full turn gives tens to over a hundred metres, while
  `vo_state` reports success. Straight translation is accurate to about 2.5 % of the
  path. The failure reproduces offline from the identical recorded images through the
  existing replay pipeline, deterministically, so it is not caused by live operation.
  The cuVSLAM trajectory, and any map built on it, is not reliable after in-place
  turns. Live mapping is not validated.
- **Reflective depth artefacts.** About 15 % of valid stereo depth pixels lie beyond
  the tank. Most are correct triangulations of mirror images: the vehicle seen in the
  glossy walls and floor, and the tank seen in the underside of the water surface.
  They are not stereo matching faults. They appear as far points in depth and in the
  nvblox map. No depth threshold is applied.
- **Real-keyboard autorepeat** has not been measured (D-10 above).

--------------------------------------------------------------------------------

## Overview

Today the project has two halves that only meet through files.

*   **Windows, `rov-sim`.** Isaac Sim with OceanSim renders an underwater stereo
    pair for a kinematic BlueROV2 model. It can write those frames into an MCAP
    bag (`--record-mcap`) after a bounded run.
*   **WSL2, `rov_ws`.** An Isaac ROS container replays such bags into cuVSLAM
    (visual odometry), the `stereo_reconstruction` node (SGBM stereo depth),
    nvblox (GPU 3D reconstruction) and the Foxglove bridge.

This design connects the two halves live. The simulator publishes its processed
stereo images, camera calibration, the static stereo transform and a clock over
ROS 2, using the `rmw_zenoh_cpp` middleware. The existing perception stack in
the container consumes them unchanged. An operator drives the simulated vehicle
by publishing `geometry_msgs/Twist` on `/cmd_vel`, first with `ros2 topic pub`
and then with `teleop_twist_keyboard`.

The project-specific code is one new simulator module (`rov_sim/live.py`),
edits to four existing simulator files (`application.py`, `cli.py`, `deps.py`,
`writer.py`), and on the ROS side environment settings, one launch file and,
depending on D-5, one Dockerfile line. The real uncertainty is whether the pieces work together at all: the Kit process has
never started a ROS node, the Isaac ROS components have never run on Zenoh, and
nobody has measured the rate when Isaac Sim, cuVSLAM, SGBM and nvblox share one
GPU. The design is therefore organised as a sequence of go/no-go feasibility
stages. Each stage either produces recorded evidence or stops the work for a
re-decision.

The document separates three kinds of content, and labels each:

1.  **Settled decisions.** Nine author decisions (D-1, D-2, D-3, D-6, D-7, D-8,
    D-10, D-11, D-12). These are not reopened unless a stage produces a
    concrete technical contradiction.
2.  **Experimental procedures.** The commands, environments and evidence for
    Stages −1, 0a, 0b, 1 and 2. They use existing ROS 2, Zenoh and NVIDIA tools
    plus the code under test, and leave no permanent artefacts until a stage
    passes.
3.  **Contingent decisions.** Five decisions (D-2a, D-4, D-5, D-9, D-13) that stay
    open until a named measurement exists. The design states which stage feeds
    each one and does not pre-empt the answer.

## The Problem

The perception stack has only ever seen recorded input. That leaves the
questions that matter for the physical ROV trials unanswered:

*   **Nothing proves the stack works on live input.** Every validated run in
    `docs/validation.md` is a bag replay with simulation time from
    `ros2 bag play`. A bag cannot show what happens when frames arrive late,
    unevenly or not at all, and it cannot react to a command.
*   **The vehicle cannot be driven.** Motion in the simulator comes only from a
    scripted experiment path, which runs in bounded, two-pass experiment mode
    and resets simulation time to zero each pass (`rov-sim/rov_sim/application.py:179,239`).
    `--frames 0` (unbounded preview) is refused together with `--experiment`
    (`rov-sim/rov_sim/cli.py:51`). There is no way to move the vehicle in
    response to what the operator sees, which is the basic loop a physical
    trial needs.
*   **The real rate is unknown.** With nothing else on the GPU, full OceanSim
    processing sustains 11.82 stereo pairs/s, with mean acquisition 84 ms and
    maximum 145 ms (`rov-sim/docs/ISAAC_SIM_6_1_VALIDATION.md:86`). The replay
    baseline (commit 254aec1) used about 30% of the GPU and 4.3 GB with cuVSLAM
    and nvblox (`docs/validation.md:18-20`). Running both at once on the same
    RTX GPU will lower the simulator rate by an unknown amount, and with
    `keyframe_stride: 3` nvblox may receive only 3–4 depth frames/s or fewer.
    Whether that is usable for tracking and mapping is the central measurement.
*   **The transport has never been exercised.** The Kit process imports `rclpy`
    and `rosbag2_py` only to serialise messages into a bag
    (`rov-sim/rov_sim/rosbag/deps.py:1,141-144`). It never calls `rclpy.init`
    or publishes. The container has no Zenoh packages
    (`docker/nvblox.Dockerfile:6`), and neither does the WSL host ROS
    installation. The only Zenoh measurement on record used version 0.2.9 on
    both ends on one host; the container's apt repository may offer a different
    version. A missing router or a version mismatch most likely shows up as
    "no subscribers" with no error.
*   **Existing documents exclude this work.** Four documents declare the
    simulator read-only or live transport out of scope
    (`docs/designs/fresh-isaac-capture-replay.md:28`,
    `docs/designs/unified-ros2-bringup.md:29`,
    `docs/designs/wsl-capture-concept.md:20,25`, `docs/architecture.md:30`).
    Until a decision supersedes them, ownership between the two repositories is
    undefined.

**Proposed solution in one paragraph.** Add a `--live` flag to the existing
unbounded loop in `rov-sim`. With it, the loop starts one ROS node in the Kit
process, reads the latest `/cmd_vel` before each render, moves the kinematic
vehicle over the measured elapsed wall time, and publishes the processed stereo
pair it already computes, with one shared stamp per step. On the ROS side, the
operator selects `rmw_zenoh_cpp` through environment variables and starts the
existing cuVSLAM, stereo depth, nvblox and Foxglove commands. Each step is
proven in a feasibility stage before the next is built.

## Goals

Each goal is met only when the evidence named for it is recorded in
`docs/validation.md`.

*   **G1. The existing perception stack runs on Zenoh (Stage −1).** The 640 s
    `bags/full` bag replayed on `rmw_zenoh_cpp`, with no code changes to
    cuVSLAM, SGBM, nvblox or Foxglove, gives depth and nvblox integrated counts
    recorded alongside the 254aec1 baseline (6,113 of about 6,395); the author
    judges whether any gap has a named cause. This comparison applies only to the Stage −1
    replay graph, which includes the CPU mapper. Installed package versions and
    the router configuration are recorded.
*   **G2. Windows and the WSL2 container exchange messages both ways (Stage 0a).**
    A `String` from the Kit process reaches the container, `String` and `Twist`
    travel in both directions, and a dummy 752×480 `bgr8` image at about 12 Hz
    reaches the real number of subscriber processes. Rate is measured with
    `ros2 topic hz`; drops are the difference between the count Kit published
    and the count a `ros2 bag record` in the container received over the same
    window. The loaded `rmw_zenoh_cpp` DLL path and
    version, router endpoint and WSL networking mode are recorded.
*   **G3. The integrated system is measured (Stage 0b).** With
    `--frames 0 --live`, Isaac Sim, cuVSLAM, SGBM and nvblox run together on one
    GPU, with motion from `ros2 topic pub /cmd_vel`. Recorded: stereo
    acquisition rate; inter-frame interval and its spread; cuVSLAM tracking
    losses and resets; `ros2 topic hz` at each hop; GPU use and memory; and
    simulator pairs/s with the ROS graph idle and active. These numbers settle
    D-2a and D-9 and give the worst step interval used for the D-10 timeout.
*   **G4. The operator can drive, and the vehicle stops on a zero command and
    on command loss (Stage 1).** With `teleop_twist_keyboard` in the container,
    the key autorepeat initial delay and repeat interval are measured; the
    command timeout is set to the initial delay plus one loop period plus a
    stated margin (D-10); stops on a zero command and on publisher loss are
    observed; stop latency is
    measured; and motion stays body-relative after a yaw.
*   **G5. One measured drive and no regressions (Stage 2).** A stationary
    period, then 60–120 s of manual driving including a stop and a turn,
    recorded with `ros2 bag record -s mcap` in WSL. The cuVSLAM trajectory and
    nvblox map are inspected in Foxglove. All pre-existing `rov-sim` tests (the
    test list and count recorded before any code change) and one bounded `--record-mcap` capture that passes `check_pass` still pass, and
    `./bin/rov replay latest` still works.
*   **G6. Ownership and documentation are explicit.** `docs/architecture.md`
    records the lifted read-only rule and the ownership split (D-7). The
    canonical design lives in `rov-sim/docs/designs/live-ros-operation.md`, and
    `rov_ws` documents point to it instead of repeating it.

## Non-Goals

*   **Autonomy and vehicle dynamics.** No physics or thruster model,
    `ros2_control`, Nav2, 3D planning or ESDF planning. Motion stays kinematic.
*   **New infrastructure.** No GUI or dashboard, no mode framework, scene
    manager or transport abstraction, no custom middleware supervision or
    reconnection logic (D-11), no supervisor launch, and no new orchestration
    tooling.
*   **A DDS path for live operation.** No Windows-to-WSL2 Fast DDS and no
    parallel DDS fallback (D-1). If Stage 0a fails, the work stops and D-1 is
    re-decided.
*   **Changes to existing recording, experiment and replay behaviour.** Bounded
    capture, `--record-mcap`, experiment mode and `./bin/rov replay` behave as
    before. The fixed-step `index / fps` clock stays for those modes (D-2).
*   **Live recording inside the simulator.** `--live` rejects `--record-mcap`;
    recording uses `ros2 bag record` in WSL (D-8).
*   **Permanent Zenoh installation before D-5 is settled.** No change to
    `docker/nvblox.Dockerfile`, no Zenoh packages in the WSL host ROS
    installation, and no committed experimental image definition until D-5
    is settled. Stage −1 uses a disposable container.
*   **ROS-side additions that duplicate the simulator.** No `base_link` or body
    TF on the ROS side, and no ROS-side `static_transform_publisher` for the
    stereo baseline unless Stage 0a shows transient-local delivery fails across
    Zenoh versions.
*   **Speculative launch changes.** No new launch arguments
    (no `run_estimated`, no `use_sim_time` argument). The single operational
    launch file is written only after the manual procedure works end to end
    (D-6).
*   **Throughput targets before measurement.** No Hz pass/fail thresholds are
    set before Stage 0b. The only thresholds used are those with a baseline:
    the 11.82 pairs/s idle-GPU simulator rate as a reference, the 254aec1
    replay counts (Stage −1 only), and a timeout derived from the measured
    autorepeat initial delay plus one loop period plus a margin.
*   **Neural depth.** No ESS or LAS2 in the first runs. SGBM is the baseline.
*   **Claims beyond the evidence.** The stages do not establish repeatability,
    dynamics or collisions, cuVSLAM robustness to uneven intervals beyond one
    run, long-run memory or queue growth, or sustained 30 pairs/s operation.
    Documentation must not claim them.

## Open Questions

Five decisions stay open until a named stage produces evidence. Each entry
gives the options, the inputs, the stage that settles it, and the default used
until then. None is answered in advance.

*   **D-2a. Live clock refinement (settled by Stages 0a and 0b).** Keep the simplest
    wall-tied clock as decided in D-2, add a per-step cap or pause/retry
    handling, or use fixed-step time with `simulation.fps` near the measured
    rate. Inputs: acquisition rate, interval spread, cuVSLAM tracking
    reliability and GPU contention (Stage 0b), and publish-call duration
    (Stage 0a). Constraint from the author: fixed-step must not win only
    because it is simpler or gives cuVSLAM even intervals, since the physical
    ROV will not. Only one live clock mode is built. Default: D-2 as written,
    no cap.
*   **D-4. Router placement and WSL networking (settled by Stage 0a).** Router
    on Windows (`pixi run zenoh`), a second router in WSL, or both; WSL NAT or
    mirrored networking; the connect endpoint and the firewall rule. Each
    option needs a written rollback, because switching WSL to mirrored
    networking is a machine-wide change. The choice also decides whether the
    Foxglove bridge, which binds `127.0.0.1` (`src/rov_bringup/launch/perception.launch.yaml:32`), is
    reachable from Windows. Stage −1 uses the router shipped with the
    installed Jazzy package (`ros2 run rmw_zenoh_cpp rmw_zenohd`); which router
    serves live operation is part of D-4. Default: router inside the WSL
    container for Stage −1; Stage 0a tries the candidates in Technical Plan §6.
*   **D-5. Zenoh version pairing and image (settled by Stages −1 and 0a).**
    Run the container on the version apt offers (expected to be 0.2.13; Stage −1
    records the `apt-cache policy` output), or
    pin to 0.2.9 to match the Kit-side Pixi build. Then: add one line to
    `docker/nvblox.Dockerfile`, or keep a separate image (see the D-5
    correction in Technical Plan §1). Default: disposable container with apt
    packages; nothing committed.
*   **D-9. Live keyframe stride (settled by Stage 0b).** Keep
    `keyframe_stride: 3` or use 1, given a live rate of about 12 pairs/s or
    fewer. Input: measured depth rate reaching nvblox and the resulting map.
    Default: 3 (unchanged `stereo.yaml`).
*   **D-13. Image QoS (settled by Stage 0a).** Keep reliable, keep-last 10
    (what `ros2 bag play` offered), or use best-effort, which every perception
    subscriber also accepts (`qos_profile_sensor_data`, nvblox `SENSOR_DATA`).
    Input: whether the installed `rmw_zenoh_cpp` blocks `publish` for a slow
    subscriber (risk M10); live publishing runs on the render thread, unlike
    bag play. Default: reliable, keep-last 10.

## Technical Plan (Architecture)

### 1. Decision register

This section is the register of settled decisions and corrections. Later sections refer to these IDs.

**Settled decisions (not reopened without a concrete technical contradiction):**

| ID | Decision |
| --- | --- |
| D-1 | `rmw_zenoh_cpp` on both sides. No Windows-to-WSL2 Fast DDS and no DDS fallback. If Stage 0a fails, stop and re-decide D-1. |
| D-2 | Live simulation time is tied to monotonic wall time; when a render is slow, simulation time skips forward by the elapsed wall time. One stamp per step, shared by both images, both CameraInfos and `/clock`. Kinematic motion is integrated over measured elapsed time. The fixed-step `index / fps` clock stays unchanged for recording and experiments. |
| D-3 | BlueROV2 Heavy target. Full `geometry_msgs/Twist` on `/cmd_vel` in the body frame (+X forward, +Y left, +Z up). Surge, sway, heave and yaw act; roll and pitch are held, and non-zero `angular.x/y` is logged once. Stop on wall-clock timeout. `teleop_twist_keyboard` first. |
| D-6 | Live runs start `stereo_reconstruction` directly next to cuVSLAM, nvblox and Foxglove. No CPU mapper (the Python `estimated_mapper` node that `dual_reconstruction.launch.yaml` starts) in live runs. `dual_reconstruction.launch.yaml` is unchanged. One minimal operational launch file is written only from proven commands. |
| D-7 | `rov-sim` owns simulation, sensor publishing, simulation time and executing vehicle commands. `rov_ws` owns localisation, depth, reconstruction, visualisation and producing commands. The ROS 2 interface (section 3) is the contract. The read-only lift is recorded in `rov_ws/docs/architecture.md`; the canonical design is `rov-sim/docs/designs/live-ros-operation.md`. No third repository, shared configuration package or duplicate design. |
| D-8 | `--live` is valid only with `--frames 0`. `PoseRecorder` is off in live mode. Recording, experiment, benchmark and diagnostic options are rejected. External `ros2 bag record` stays available. |
| D-10 | Movement and command expiry use monotonic elapsed time. An expired command means zero velocity. The timeout value comes from the Stage 1 autorepeat measurement with a stated margin. Teleop starts at its defaults (0.5 m/s, 1.0 rad/s), lowered with its `z`/`x` keys until speed × (timeout + one loop period) stays below the 0.5 m minimum stereo depth. Stage 1 records the speeds used. |
| D-11 | Rely on Zenoh's own connection and reconnection behaviour. Report failures plainly. No custom middleware supervision. Lost commands stop the vehicle through the timeout. |
| D-12 | The simulation uses a dedicated `ROS_DOMAIN_ID`, with Zenoh routing configured to match. Isolation is verified before the simulator runs next to physical hardware. |

**Corrections (the decision stands; a detail differs from the original proposal):**

| Applies to | Correction |
| --- | --- |
| D-6 | The command `ros2 run rov_mapping stereo_reconstruction --ros-args --params-file .../stereo.yaml` does not apply `stereo.yaml`. The node's default name is `rov_stereo_reconstruction` (`src/rov_mapping/rov_mapping/reconstruction.py:34`), while the file is keyed `stereo_reconstruction:` (`src/rov_mapping/config/stereo.yaml:1`). Only `dual_reconstruction.launch.yaml:87` renames it. Without the rename the node silently uses its code defaults: `keyframe_stride` 5, `max_keyframes` 30, `use_sim_time` false, so depth stops after about 150 frames. `stereo.yaml` is re-keyed `/**:` so it applies under any node name; only `dual_reconstruction.launch.yaml:92` loads it, so replay is unchanged. |
| D-3 / Stage 1 | `teleop_twist_keyboard` is not installed in `rov_isaac_nvblox:latest` (checked with `ls /opt/ros/jazzy/share` in a throwaway container). It is installed in the disposable container with the Zenoh packages, and becomes part of the D-5 image question. |
| Stage −1 | The image's ROS packages are a 2026-09/10 snapshot (`ros-jazzy-ros-base 0.11.0-1noble.20261006`). Installing Zenoh from today's apt index may upgrade core `rcl`/`rmw` packages under the Isaac ROS binaries. A simulated install (`apt-get install -s`) comes first. |
| D-8 | The flags to reject are `--record-mcap`, `--record`, `--preview-mp4`, `--experiment`, `--benchmark`, `--stereo-diagnostics`, `--photometric-diagnostics`, `--profile-python`, `--profile-tracy` and `--profile-warp-gpu` (`rov-sim/rov_sim/cli.py:14-46`). |
| D-5 | `src/rov_bringup/rov_bringup/replay.py:14,115` uses `cached_isaac_run_dev_image_local:latest` unless `ROV_ISAAC_ROS_IMAGE` is set; `rov_isaac_nvblox:latest` is built on top of it. Whether a Dockerfile line affects replay depends on that variable, which is checked before D-5 closes. |
| Status line (M7) | Under D-2 the real-time factor of simulation time is 1 by construction, so it carries no information. The status line reports achieved pairs/s and step intervals instead. |

**Contingent decisions** (D-2a, D-4, D-5, D-9, D-13) are listed under Open
Questions, each with the stage that settles it and the default used until then.

### 2. System view

```text
 Windows (native)                               WSL2 (Ubuntu 24.04)
 ┌──────────────────────────────────────┐      ┌───────────────────────────────────────────┐
 │ kit.exe  (Isaac Sim 6.1 + OceanSim)  │      │ Isaac ROS container (rov_isaac_nvblox,    │
 │                                      │      │  --network=host, --gpus=all)              │
 │ application.py  ── owns the loop     │      │                                           │
 │   │ 1. live.spin + live.step         │      │  cuVSLAM ─────────► /tf (cuvslam_odom →   │
 │   │    → set_pose, timeline, water   │      │    ▲                 left_camera_optical) │
 │   │    render (existing retries)     │      │    │                                      │
 │   │ 2. live.publish  3. live.report  │      │  stereo_reconstruction ─► /stereo/depth   │
 │   ▼                                  │      │    ▲                        │             │
 │ live.py  (plain functions)           │      │    │                        ▼             │
 │   rclpy node "rov_sim_live"          │ Zenoh│  nvblox ─► TSDF mesh / markers            │
 │   pub: /stereo/{left,right}/image_raw│◄────►│    ▲                                      │
 │        /stereo/{left,right}/camera_  │router│  foxglove bridge (view:=estimated)        │
 │        info, /clock, /tf_static      │ (D-4)│                                           │
 │   sub: /cmd_vel                      │      │  teleop_twist_keyboard ─► /cmd_vel        │
 │                                      │      │  ros2 bag record -s mcap (Stage 2)        │
 │ rmw_zenoh_cpp 0.2.9 (Kit bundle)     │      │  rmw_zenoh_cpp (apt; version = D-5)       │
 │ rcl/rmw from Pixi overlay (deps.py)  │      │                                           │
 └──────────────────────────────────────┘      └───────────────────────────────────────────┘
                 one RTX GPU shared by Isaac Sim rendering and the container's CUDA work
```

Data flows one way for sensors (Windows → WSL2) and one way for commands
(WSL2 → Windows). There is no other cross-repository channel.

### 3. ROS 2 interface contract

This is the D-7 contract. The topic names, frames, encoding and calibration
fields come from `rov-sim/rov_sim/rosbag/contract.py`, so live input has the
same topics, frames, encoding and calibration as the bags the perception stack
is already validated on (live stamps start near 0; the bags use the `EPOCH_NS`
base).

| Topic | Type | Publisher | QoS | Stamp | Frame |
| --- | --- | --- | --- | --- | --- |
| `/stereo/left/image_raw`, `/stereo/right/image_raw` | `sensor_msgs/Image`, `bgr8`, 752×480 | rov-sim | reliable, volatile, keep-last 10 (`contract.QOS`) | step stamp | `left_` / `right_camera_optical_frame` |
| `/stereo/left/camera_info`, `/stereo/right/camera_info` | `sensor_msgs/CameraInfo` (`camera_info_fields`: pixel-centre shift, `P[3] = -fx·b`, `D = 0`, `R = I`) | rov-sim | as images | step stamp | as images |
| `/clock` | `rosgraph_msgs/Clock` | rov-sim (only publisher) | reliable, volatile, keep-last 1 | step stamp | — |
| `/tf_static` | `tf2_msgs/TFMessage`, one transform `left → right_camera_optical_frame` (`tf_static_fields`) | rov-sim, once at start; the only node that publishes a transform (cuVSLAM registers a `/tf_static` publisher endpoint but sends nothing) | reliable, transient-local, keep-last 1 (`contract.QOS`) | start stamp | — |
| `/cmd_vel` | `geometry_msgs/Twist`, body frame | rov_ws (teleop or `ros2 topic pub`) | reliable; publisher default; **simulator subscribes keep-last 1** (section 4.1) | — | body (+X fwd, +Y left, +Z up) |
| `/tf` | `tf2_msgs/TFMessage` | rov_ws only (cuVSLAM). **The simulator never publishes `/tf`.** | — | — | — |

Rules that keep ground truth out of the live graph (risk M5):

*   `live.py` uses only `camera_info_fields`, `tf_static_fields`,
    `rgba_to_bgr8` and the topic/frame/QoS constants from `contract.py`.
*   It does not use `stamp_ns` or `expected_stamps` (fixed-step recording time),
    and does not publish `/ground_truth/pose` or `/tf`.
*   Images come from the processed `pair` returned by `stereo.render_pair()`,
    never from `stereo.inputs` (the raw RTX buffer the MCAP writer copies at
    `application.py:329`).

The QoS choice reuses what `ros2 bag play` already offered in every validated
replay. All perception subscribers (`qos_profile_sensor_data` in
`src/rov_mapping/rov_mapping/reconstruction.py:48-52`, `input_qos: SENSOR_DATA`
in nvblox) accept a reliable publisher. Stage 0b checks each pairing with
`ros2 topic info -v`. Reliability is contingent decision D-13.

### 4. Simulator side (`rov-sim`)

#### 4.1 Responsibilities and limits of `rov_sim/live.py`

`live.py` is a module of plain functions plus one small state record. It
covers exactly these responsibilities, as decided by the author:

1.  ROS node, publisher and subscriber initialisation.
2.  Receiving and keeping the latest velocity command.
3.  Command expiry and kinematic pose integration.
4.  Publishing the synchronised stereo images, camera information and clock.
5.  Reporting live operation status.

Limits:

*   **No loop, threads, executor, timers, state machine or framework.**
    `application.py` calls it at three fixed points per step. ROS callbacks run
    only inside `rclpy.spin_once(node, timeout_sec=0)` on the loop's own thread.
*   **`/cmd_vel` subscription depth is 1.** With one `spin_once` per step, a
    deeper queue would hand the loop old commands one per step and reset the
    timeout with each. Depth 1 means the newest command is always the one
    applied. This is a correctness requirement, not a tuning choice.
*   **Kit-free core.** The integration and expiry functions take and return
    plain numbers or tuples and import neither Kit nor ROS, so the existing
    `unittest` suite covers them on CPU.
*   **No ROS imports at module level.** ROS classes come from the loader
    (section 4.3), following `writer.py`'s pattern, so CPU tests can pass fakes.

State is one record (pseudocode, not implementation):

```text
LiveState
  node, publishers, messages        # from start(); messages = prebuilt CameraInfo x2
  command      : (vx, vy, vz, wz)   # latest accepted /cmd_vel, body frame
  received_s   : float | None       # monotonic time of last accepted command
  pose         : (x, y, z, yaw_rad) # starts at cfg robot.position_m / rotation_xyz_deg
  start_s, previous_s : float       # monotonic
  report       : counters since last status line (steps, retries, max interval)
```

Functions (signatures are illustrative):

| Function | Kit/ROS? | Behaviour |
| --- | --- | --- |
| `start(ros, calibration, robot_cfg, now_s) -> LiveState` | ROS | `rclpy.init()`, create node `rov_sim_live`, create the six publishers (two Images, two CameraInfos, `/clock`, `/tf_static`) and the depth-1 `/cmd_vel` subscription, publish `/tf_static` once, prebuild the two CameraInfo messages. |
| `spin(state)` | ROS | `rclpy.spin_once(state.node, timeout_sec=0)`. With depth 1 it delivers at most the newest `/cmd_vel`. |
| `on_command(state, twist, now_s)` | no | Subscription callback body. Rejects non-finite values (logged, ignored). Logs once if `angular.x` or `angular.y` is non-zero. Stores `(linear.x, linear.y, linear.z, angular.z)` and `received_s = now_s`. |
| `active_velocity(command, received_s, now_s, timeout_s) -> (vx, vy, vz, wz)` | no | Returns the command if `received_s` is set and `now_s - received_s <= timeout_s`, otherwise zeros. Zero at startup because `received_s` is `None`. |
| `integrate(pose, velocity, dt_s) -> pose` | no | Rotates the body-frame velocity by the current yaw into world X/Y, adds `vz·dt` to Z, adds `wz·dt` to yaw. Explicit Euler over the measured step. Roll and pitch are not represented and stay 0. |
| `step(state, now_s) -> (position_m, rotation_xyz_deg, stamp_s)` | no | Calls `active_velocity` and `integrate` with `dt = now_s - previous_s`, updates `previous_s`, returns the pose for `set_pose` and `stamp_s = now_s - start_s`. |
| `publish(state, pair, stamp_s)` | ROS | Builds two Images from `pair` with the shared builder (section 4.4), stamps both Images, both CameraInfos and one `Clock` with the same `stamp_s`, publishes `/clock` first, then the images and infos. |
| `report(state, now_s, retries)` | no | Accumulates counters. Once per wall second, prints one line: pairs/s, mean and max step interval, readiness retries, command age, `moving` / `stopped (expired)` / `stopped (no command)`, and the time spent in `publish`. |
| `stop(state)` | ROS | Destroys the node and calls `rclpy.shutdown()`. Called from the loop's existing `finally`. |

`COMMAND_TIMEOUT_S` is a module constant. It is provisional at 0.5 s for
Stage 0b, where `ros2 topic pub -r 10` sends a command every 100 ms. Stage 1
replaces it with the measured autorepeat initial delay plus one worst-case loop
period (the maximum step interval measured in Stage 0b; the idle-GPU 145 ms is
a lower bound) plus a stated margin (D-10). It is not a CLI option or a config
key.

#### 4.2 Loop integration in `application.py`

`application.py` keeps the loop, rendering, scene updates and lifecycle. Live
mode touches it at three points inside the existing `while frames == 0 or
index < frames` loop (`application.py:271`), plus setup and teardown:

```text
setup (once, after scene export and warmup, immediately before the step loop):
    if live: ros = deps.load(); state = live.start(ros, calibration, cfg["robot"], monotonic())

per step:
    if live:                                    # point 1 — before scene update
        live.spin(state)                        # runs on_command for the newest /cmd_vel
        position, rotation, time_s = live.step(state, monotonic())
        set_pose(stage, position, rotation)
    else:
        time_s = index / fps                    # unchanged fixed-step path
        (experiment trajectory unchanged)
    timeline.set_current_time(time_s); water.update(time_s)   # existing lines
    render with readiness retries               # existing; time is held during retries
    if live: live.publish(state, pair, time_s)  # point 2 — after pair is acquired
    if live: live.report(state, monotonic(), retries)          # point 3

teardown (existing finally): if live: live.stop(state)
```

Other required edits:

*   `PoseRecorder` is not created in live mode (`application.py:254-255`
    condition gains `and not live`). This removes the growing per-frame disk
    writes (risk M3).
*   The camera-follows-vehicle check (`application.py:320-322`) stays. It
    checks the kinematic carrier, which live mode moves through the same
    `set_pose`.
*   Annotator not-ready still raises and ends the session (`:307-308`). Live
    mode does not add retry or pause handling (D-2a).
*   The water phase uses live `time_s`, so waves advance with wall time.

Restart behaviour (risk M4): each simulator start resets the stamp origin to 0
(`start_s` is the moment `live.start` runs). Time therefore goes backwards for
long-lived ROS nodes when the simulator restarts. The operator procedure says:
restart the container's perception commands, the Foxglove bridge and any
`ros2 bag record` whenever the simulator restarts.
No stamp offset is added.

#### 4.3 ROS loading: reuse `deps.load()` (`rov_sim/rosbag/deps.py`)

Live mode calls the existing `deps.load()`. The only change is that
`MESSAGE_TYPES` gains `rosgraph_msgs/Clock` and `geometry_msgs/Twist`. Kit's
only source of `rclpy` is the NVIDIA Pixi environment that `--record-mcap`
already uses. That environment always contains the MCAP plugin and the
`rosbag2_py` 0.26.10 that `load()` checks (`deps.py:117-119,159-161`), so a
separate live loader would guard a case that does not occur (A22).

`RMW_IMPLEMENTATION` is not set by code. NVIDIA's `setup_ros_env.bat` sets it
to `rmw_zenoh_cpp` when `ROS_DISTRO` is unset
(`rov-sim/docs/designs/isaac-stereo-mcap.md:262-265`). The Isaac ROS 2 bridge
extension stays disabled, and the existing foreign-`rclpy` refusal enforces
this.

The Windows shell that starts Isaac sets `ROS_DOMAIN_ID`, and any D-4 Zenoh
setting, before `kit.exe` starts. Nothing in code sets them. `live.start`
refuses to start unless `ROS_DOMAIN_ID` is set (D-12) and
`RMW_IMPLEMENTATION` is `rmw_zenoh_cpp` (D-1). A shell prepared differently
therefore fails loudly instead of showing silent "no subscribers".

#### 4.4 Shared message builders (`rov_sim/rosbag/writer.py`)

The CameraInfo, static-transform and Image construction now lives in private
`PassBagWriter` methods (`writer.py:76-115`). Their semantics match live use
exactly: same fields, same encoding, same frames. They become three
module-level functions that take the message classes as an argument (so
`writer.py` still imports nothing from ROS):

```text
camera_info_message(messages, calibration, side) -> CameraInfo
static_transform_message(messages, calibration) -> TFMessage
image_message(messages, side, rgba, width, height) -> Image   # includes the uint8/shape check
```

`PassBagWriter` calls them instead of its methods. Its output bytes do not
change, which `tests/test_rosbag_writer.py` and one bounded `--record-mcap`
capture passing `check_pass` confirm. Stamping stays with each caller: the
writer uses `stamp_ns(index, fps)`, live uses the step stamp.

#### 4.5 CLI rules (`rov_sim/cli.py`)

*   New `--live` (store-true): "Publish processed stereo over ROS 2 and accept
    `/cmd_vel`; requires `--frames 0`."
*   `--live` without `--frames 0` is a parser error.
*   `--live` together with any flag in the D-8 list (section 1) is a parser
    error naming the flag.
*   `--frames 0` already excludes headless mode, experiments and benchmarks
    (`cli.py:51`), so live mode is always the interactive window.

### 5. ROS side (`rov_ws`)

No ROS node or launch argument changes; `stereo.yaml` is re-keyed `/**:`
(D-6 correction).

*   **Middleware selection is environment only.** The operator sets
    `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and the dedicated `ROS_DOMAIN_ID`
    (D-12) in each container shell. Nothing in a launch file selects the RMW.
    The existing `FASTRTPS_DEFAULT_PROFILES_FILE` `set_env` in
    `perception.launch.yaml:9-11` stays: replay still needs it, and
    `rmw_zenoh_cpp` ignores it.
*   **All perception nodes already use simulation time** (`use_sim_time: true`
    in `src/rov_bringup/launch/cuvslam.launch.yaml`, `nvblox.launch.yaml` and `stereo.yaml`). The
    simulator's `/clock` drives them. No bag player runs in live mode, so
    there is exactly one `/clock` publisher.
*   **Image size already matches.** `cuvslam.launch.yaml:22-25,46-49` expects
    752×480, and `rov-sim/configs/tank.yaml` `stereo.resolution` is `[752, 480]`.
*   **Live graph (D-6, corrected):**

    ```text
    ros2 launch rov_bringup cuvslam.launch.yaml
    ros2 run rov_mapping stereo_reconstruction --ros-args \
        --params-file $(ros2 pkg prefix rov_mapping)/share/rov_mapping/config/stereo.yaml
    ros2 launch rov_bringup nvblox.launch.yaml
    ros2 launch rov_mapping dual_foxglove.launch.py view:=estimated address:=<D-4>
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p turn:=0.3   # Stage 1 onwards
    ```

    `turn:=0.3` (rad/s, teleop's default 1.0) is a provisional operator setting
    after Stage 1: cuVSLAM lost track at 1.0 rad/s. It is not a fix for the
    cuVSLAM drift during in-place yaw, which is investigated separately.

    `perception.launch.yaml` is not used live, because it starts the CPU
    mapper, which D-6 excludes.
*   **Operational launch file (after Stage 2 only).** Once the manual procedure
    has passed Stage 2, the proven commands become
    `src/rov_bringup/launch/live.launch.yaml`: three includes (cuVSLAM, nvblox,
    Foxglove with `view: estimated`) and one `node` block for
    `stereo_reconstruction` with `name: stereo_reconstruction` and the
    `stereo.yaml` param file. It declares no arguments, sets no RMW and starts
    no teleop (teleop needs its own terminal).

### 6. Experimental environment (Stages −1 to 2)

Nothing here is committed until the stage it serves passes, and no Zenoh
installation becomes permanent until D-5 is settled. Machine-level changes made
by D-4 candidates (firewall rule, mirrored networking) are reverted with the
Rollback column.

**Disposable container.** One named container from the existing image,
removed at the end of each session with `docker rm -f` on that name only:

```text
docker run -d --name rov-live-probe --gpus=all --network=host --ipc=host \
  --env ROS_DOMAIN_ID=<sim domain> \
  --mount <rov_ws/src → /src, read-only> --mount <rov_ws/bags → /bags, read-only> \
  --mount <rov_ws/bags/live → /bags_out, read-write> \
  rov_isaac_nvblox:latest sleep infinity
docker exec -it rov-live-probe bash        # one shell per window
```

The ROS packages are built inside the container (`colcon build --base-paths
/src` into the container's own directory). This does not touch
`build_isaac_replay/`, so the replay cache fingerprint is unaffected.

**Package inspection and install (inside the container, as root):**

```text
apt-get update
apt-cache policy ros-jazzy-rmw-zenoh-cpp ros-jazzy-zenoh-cpp-vendor \
                 ros-jazzy-teleop-twist-keyboard
apt-get install -s --no-install-recommends ros-jazzy-rmw-zenoh-cpp \
                 ros-jazzy-teleop-twist-keyboard          # simulated: record every Inst/upgrade line
```

*   If the simulated install upgrades any `ros-jazzy-rcl*`, `ros-jazzy-rmw*`,
    `ros-jazzy-rclcpp*` or Isaac ROS package, stop. Investigate the cause (for
    example, whether a matching older `rmw_zenoh_cpp` build exists in the
    repository or the Isaac ROS apt mirror) before any workaround.
*   If the only candidate is newer than 0.2.9 and no 0.2.9 build is published,
    record that. It is direct evidence for D-5.
*   Otherwise install with the same command without `-s`.

**Router.** The upstream router executable shipped with the installed
package, `ros2 run rmw_zenoh_cpp rmw_zenohd`, with its default configuration
(listens on TCP port 7447). No router configuration file is written for
Stage −1.

**Evidence recorded for every stage:** `dpkg -l | grep -E 'zenoh|rmw'`;
`printenv | grep -E 'RMW|ZENOH|ROS_DOMAIN'`; the router's startup lines; the
WSL networking mode (`wslinfo --networking-mode`); on Windows, the
`rmw_zenoh_cpp.dll` path actually loaded by `kit.exe`, using the same
DLL-listing method as `isaac-stereo-mcap.md:250-265`.

**D-4 candidates tried in Stage 0a (not decided here).** This machine
currently runs WSL in NAT mode (`wslinfo --networking-mode` → `nat`,
2026-12-04).

| Candidate | Mechanism | Rollback | Fails when |
| --- | --- | --- | --- |
| Router in WSL, Kit session in client mode, WSL NAT mode | Kit's session runs in `client` mode connected to `tcp/localhost:7447` (`ZENOH_CONFIG_OVERRIDE='mode="client"'`, or a session config file if the Kit bundle ignores the override). All Kit traffic goes through the router, so one copy crosses the link and the router fans it out inside WSL. No peer locators. Kit no longer uses the default session config, which is recorded. | Unset the variable. | The Kit bundle honours neither override, or the extra hop and router CPU cost more than the link saves. |
| Router in WSL, WSL NAT mode | Container router listens on WSL's 7447. Kit's default session connects to `tcp/localhost:7447`, which WSL forwards from Windows to WSL. | Stop the router. Nothing on Windows changes. | Data between peers uses locators that Windows cannot reach in NAT mode, or localhost forwarding does not carry the traffic. |
| Router on Windows (`pixi run zenoh`), WSL NAT mode | Container sessions connect to the Windows host IP on 7447 through a session config endpoint. | Delete the Windows firewall rule; unset the endpoint. | The Windows host IP changes per boot, the firewall blocks it, or 0.2.9/apt version mismatch. |
| Either router, WSL mirrored mode | Windows and WSL share `localhost`; both sides use the default endpoint. | Restore `networkingMode` in `%UserProfile%\.wslconfig` and `wsl --shutdown`. | It is a machine-wide change that affects other WSL work, or Docker host networking behaves differently in mirrored mode. |

The first candidate that meets the Stage 0a go condition is the D-4 decision;
its endpoint and any configuration are recorded in `docs/validation.md`.

### 7. Feasibility stages

Each stage is a go/no-go. Observations go into `docs/validation.md`. The author
makes the go decision from the recorded evidence; the minimum condition for go
is listed below the table. Work stops at the first unresolved blocker; there is
no fallback path built in advance.

| Stage | Purpose | Procedure | Exit evidence | Feeds | On failure |
| --- | --- | --- | --- | --- | --- |
| **−1** Perception on Zenoh, no simulator | Separate the Isaac-ROS-on-Zenoh risk (M2) from the Windows link. | Disposable container (section 6). Local `rmw_zenohd`. The 2026-12-04 baseline graph: `src/rov_bringup/launch/perception.launch.yaml` + `nvblox.launch.yaml` + `ros2 bag play` of `bags/full` at 1.0× with no ground truth, nvblox timing and rate logs enabled (the 2026-12-04 run did not record how; Stage −1 records the exact setting it uses). | Installed versions and simulated-install output recorded. Depth and nvblox integrated counts, GPU use and memory, and `ros2 topic hz` per hop, recorded alongside the baseline (6,113 integrated of about 6,395; GPU 30%, 4.3 GB). The author judges any gap. | D-5 | Investigate the component that fails (NITROS converter, cuVSLAM, nvblox) before any workaround. Stop. If the failure is Zenoh-specific, re-decide D-1, starting with A28. |
| **0a** Windows ↔ WSL2 transport | Prove Kit can run a ROS node and that messages cross the link both ways. | (1) Kit: a scratch script (not committed) run in `kit.exe` calls the existing `deps.load()`, then `rclpy.init`, and publishes `std_msgs/String`, observed with `ros2 topic echo` from a separate Windows shell in NVIDIA's Pixi `jazzy_ws` workspace (whether that workspace provides the `ros2` CLI is recorded). Closing the Kit window and Ctrl+C still end the process as they did before `rclpy.init`. With the router stopped, the expected silent "no subscribers" symptom is observed (B1). (2) `String` and `Twist` both directions between Kit and the container (`ros2 topic pub` / `echo`), and one transient-local `String` published once from Kit, received by a container subscriber started afterwards (`ros2 topic echo --qos-durability transient_local`). (3) A dummy 752×480 `bgr8` Image at about 12 Hz from Kit, with the real subscriber count in the container (cuVSLAM's two converters, the stereo node, Foxglove, one recorder). Try the D-4 candidates in order. | DLL path and version, router endpoint, networking mode recorded. `ros2 topic hz` per subscriber, and drops (count published by Kit minus count received by a `ros2 bag record` in the container). Bandwidth across the link with the real subscriber count (risk M1). Late-subscriber transient-local delivery observed (yes/no). Time spent in `publish` per step with the real subscriber count, and the installed `rmw_zenoh_cpp`'s behaviour toward a slow subscriber (blocks or drops; risk M10). | D-4, D-5, D-13, D-2a | Stop and re-decide D-1. |
| **0b** Integrated live run | Measure the real system on one GPU. | `--frames 0 --live`. Perception graph from section 5 (no teleop). Motion from `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist ...`: surge only, then yaw only, then stop. | One received left image, saved from Foxglove, is compared visually by the author with the Isaac viewport for the same view: colour order, orientation and underwater processing present. `ros2 topic info -v`: one publisher on `/clock`, no simulator publisher on `/tf`, and `rov_sim_live` among the `/tf_static` publishers. A late transient-local `/tf_static` subscriber receives exactly one transform, the simulator's `left → right_camera_optical_frame` (registered endpoints are not transform publication). Surge-only makes the image expand (heading check, M8). **Measured:** acquisition rate; inter-frame interval and spread (published stamps and the status line); cuVSLAM tracking losses and resets; `ros2 topic hz` at each hop; GPU model, total memory, use and memory headroom over the run (`nvidia-smi -l 1`); simulator pairs/s with the ROS graph idle vs active. | D-2a, D-9, D-10 (loop period) | Report the bottleneck; the author decides go or no-go. Do not tune without that decision. |
| **1** Teleop and stopping | Set the command timeout from evidence. | `teleop_twist_keyboard` in the container (`docker exec -it`). Hold a key; release; press `k`; end teleop with `kill -9` (a normal exit publishes a zero Twist first, so it only repeats the zero-command case); stop the router while moving. | Measured autorepeat initial delay and repeat interval (arrival times of `/cmd_vel` in a `ros2 bag record` in the container, so the loop rate does not affect them). Timeout set to delay + one loop period + stated margin (D-10). Stops observed for zero command (`k`), and for publisher loss (`kill -9`, router stopped) through the timeout. Teleop speeds used recorded. Stop latency measured. Motion stays body-relative after a yaw. | D-10 value | Re-measure; do not add a repeater node or queue. |
| **2** Measured drive and regression | One end-to-end run and proof that nothing else changed. | Stationary period, then 60–120 s of manual driving with a stop and a turn. `ros2 bag record -s mcap --use-sim-time -o /bags_out/<run>` in the container on the sensor, `/tf`, `/cmd_vel` and depth topics (no accumulated maps). Then the `rov-sim` test suite, one bounded `--record-mcap` capture, `colcon test` for `rov_bringup` and `rov_mapping`, and `./bin/rov replay latest`. | Pairs/s, command and stop latency, tracking losses, depth and nvblox counts, GPU use and memory. Foxglove trajectory and map inspected. Every test in the pre-change test list passes; new live tests are reported separately. Depth rate stays non-zero for the whole run. Bounded capture passes `check_pass`. Replay completes. | Operational launch file | Fix the regression before any further work. |

Go conditions (qualitative; no rate thresholds before Stage 0b):

*   **−1:** every perception node runs on Zenoh for the whole bag and nvblox
    integrates depth throughout; the count is recorded alongside 6,113 and the
    author judges any gap.
*   **0a:** both directions work, and every subscriber receives the dummy image
    stream for a 5-minute window without a sustained gap; per-step `publish`
    time stays well below the step interval.
*   **0b:** cuVSLAM tracks through the surge/yaw/stop script without an
    unrecovered loss, and depth reaches nvblox for the whole run.
*   **1:** the vehicle stops on a zero command, and on publisher loss through
    the timeout.
*   **2:** the regression checks pass.

What the stages do not prove is listed under Non-Goals ("Claims beyond the
evidence").

### 8. Documentation ownership

*   **`rov-sim/docs/designs/live-ros-operation.md`** becomes the canonical
    design after review and approval (this document, moved). It covers the
    whole interface in section 3.
*   **`rov_ws/docs/architecture.md`** records the D-7 decision: the lifted
    read-only rule, its limits, and the ownership split.
*   **Three historical design docs** in `rov_ws/docs/designs/` get a one-line
    pointer to that decision; their original scope text stays.
*   **`rov_ws` operational docs** (`live-perception.md`, `validation.md`, and
    the Fast DDS export notes) point to the canonical design instead of
    repeating it, and are updated only with observed results.
*   **`rov-sim/docs/designs/isaac-stereo-mcap.md`** notes that its Zenoh
    "measured and rejected" verdict applied to recording, not live transport.

The full file list is in the Detailed Implementation Plan.

## Risks and Mitigations

B-risks block the first live run; M-risks degrade it or its evidence.

| ID | Risk | Mitigation | Checked in |
| --- | --- | --- | --- |
| B1 | The Kit-side ROS runtime has never run a node; a missing router or a Zenoh version mismatch is expected to show up as "no subscribers" with no error. | Stage 0a proves `rclpy.init`, a publisher and both directions before any live code is relied on; versions and DLL path are recorded; Stage 0a observes the symptom with the router stopped. | 0a |
| B2 | `deps.load()`'s `MESSAGE_TYPES` lacks `Clock` and `Twist`. | Section 4.3: add them; live mode reuses `load()`. | 0b |
| B3 | The container has no Zenoh, and the network path (router location, NAT or mirrored networking, endpoint, firewall) is undefined. | Disposable container (section 6); D-4 candidates, each with a rollback. | −1, 0a |
| B4 | The live rate on a shared GPU is below the 11.82 pairs/s idle figure, and stride 3 may leave nvblox 3–4 depth frames/s. | Measured before any target is set; settles D-2a and D-9. | 0b |
| M1 | In peer mode each subscriber process pulls its own ~26 MB/s copy across the WSL link. | Measured with the real subscriber count; the client-mode D-4 candidate sends one copy. | 0a |
| M2 | Isaac ROS NITROS components (`ImageFormatConverterNode`, `VisualSlamNode`) have only run on DDS. | Stage −1 replays `bags/full` on Zenoh without the simulator. | −1 |
| M3 | The loop already has many mode branches; `PoseRecorder` writes every frame, which grows without bound in an unbounded run. | Three fixed entry points; `PoseRecorder` off in live mode; D-8 flag rejection. | tests (Technical Plan §4.1), 0b |
| M4 | Each simulator start resets the stamp origin, so time goes backwards for long-lived ROS nodes. | The operator restarts the perception commands, Foxglove bridge and any recorder whenever the simulator restarts (Technical Plan §4.2). | procedure only |
| M5 | Reusing `contract.py` could leak ground truth (`/tf`, fixed-step stamps) into the live graph. | Section 3 reuse rules; `ros2 topic info -v` shows no simulator publisher on `/tf`. | 0b |
| M6 | Depth is thinned silently: the exact `TimeSynchronizer` drops whole sets, and `max_keyframes` stops production without a log. | `ros2 topic hz` at each hop; D-9; depth rate non-zero for the whole Stage 2 run. | 0b, 2 |
| M7 | The operator cannot see lag, command expiry or tracking loss. | One status line per second (section 4.1); `TwistStamped` deferred (A25). | 0b, 1 |
| M8 | The model's heading and the frame conventions are unconfirmed. | Surge-only motion must make scene features move outward from the image centre. | 0b |
| M9 | There is no operator procedure for the roughly seven windows. | Start order in CUJ 2; operational launch file after Stage 2. | 2 (procedure used for the run) |
| M10 | Reliable publishing on the render thread can block if a subscriber is slow, stalling command intake; after a stall the active command is integrated over the whole gap. | Stage 0a records publish time per step and the RMW's slow-subscriber behaviour; an input to D-2a and D-13. | 0a, 0b |
| M11 | Isaac Sim, cuVSLAM and nvblox together exhaust GPU memory; under WSL2 this can show up as paging stalls that look like rate loss. | Stage 0b records the GPU model and total memory, and memory headroom over the whole run (`nvidia-smi -l 1`); a run that reaches the memory limit is reported as such, not as a rate result. | 0b |
| M12 | Known limitation (2026-12-07): WSL's clocks run 3–5% fast on this machine (TSC calibrated at 4199.9 MHz) and step back about 1 s every 32 s, so WSL and Windows wall clocks differ by up to about ±1 s. Zenoh logs timestamp errors, and any comparison of a WSL timestamp with a Kit stamp is wrong by that offset. | Not fixed now. Simulation-dependent nodes use Kit's `/clock` (`use_sim_time: true`) for stamps, TF lookups and stamp comparisons; elapsed times and timeouts use steady clocks (D-2, D-10). Exception: `tf2_ros` Python waits out lookup timeouts on the system clock, so a step can lengthen the mapper's 0.5 s TF wait to about 1.5 s. Stage 0a showed no effect on delivery or message stamps. | 0a |

## Alternatives Considered

The first group is the 19 alternatives rejected during the brainstorm, unchanged in
substance. The second group is the deferred fixed-step clock. The third group
was decided while drafting this document. Each reason ends with a tag:
`[D-x]` is an author decision in the register; `[author decision]` is an
author decision without a register ID; `[review]` was eliminated by the brainstorm
reviewers and kept by the author.

### Rejected during the brainstorm

#### A1. Windows-to-WSL2 Fast DDS

*   **Pros:** The rov_ws container already runs Fast DDS with a tuned
    large-image profile.
*   **Cons:** The Kit-side ROS runtime comes from NVIDIA's Pixi installation,
    which uses `rmw_zenoh_cpp`. Fast DDS does not apply there, and Zenoh and
    DDS participants do not discover each other.
*   **Reason for rejection:** Kit's only ROS 2 runtime is NVIDIA's Pixi workspace, set
    up for `rmw_zenoh_cpp`; using a DDS RMW there is unverified and adds DDS
    discovery across WSL NAT. Zenoh on both sides needs one router and no DDS
    network setup. [D-1]

#### A2. Parallel DDS fallback

*   **Pros:** A second path if Zenoh fails.
*   **Cons:** Two transports to build, configure and test, for a failure that
    has not happened.
*   **Reason for rejection:** A second transport to build and test for a
    failure that has not occurred. If Stage 0a fails, the work stops and D-1 is
    re-decided. [D-1]

#### A3. Two live clock modes (wall-tied and fixed-step)

*   **Pros:** Both options available for comparison.
*   **Cons:** Speculative. Doubles the live time code and its tests.
*   **Reason for rejection:** See Cons. [author decision]

#### A4. Stock Isaac camera OmniGraph ROS 2 publisher

*   **Pros:** NVIDIA-maintained; no project publishing code.
*   **Cons:** It is gated on timeline play, but the loop renders with
    `pause_timeline=True` (`application.py:214`). It needs stamp injection and
    BGR conversion, may bypass OceanSim's underwater processing, and its
    `rclpy` conflicts with the Pixi overlay (`deps.py:124-129`).
*   **Reason for rejection:** See Cons. [review]

#### A5. External ROS process with custom IPC

*   **Pros:** Keeps ROS out of the Kit process.
*   **Cons:** Adds a process and a second transport. `rov_ws/AGENTS.md` rule 7 forbids
    that without a demonstrated need. The in-process route reuses the existing
    overlay.
*   **Reason for rejection:** See Cons. [review]

#### A6. Custom TCP/HTTP image bridge or compression

*   **Pros:** Full control over bandwidth.
*   **Cons:** Reimplements what the middleware provides. No measured failure
    justifies it.
*   **Reason for rejection:** See Cons. [review]

#### A7. Replaying another Isaac bag as the "live" test

*   **Pros:** No simulator changes.
*   **Cons:** Proves neither live transport nor command input.
*   **Reason for rejection:** Proves neither live transport nor command input.
    Kept only as Stage −1, a middleware check without the simulator. [review]

#### A8. Physics or thruster model, `ros2_control`

*   **Pros:** Closer to the physical vehicle.
*   **Cons:** Large scope. Kinematic motion is enough for a perception baseline.
*   **Reason for rejection:** Large scope that a perception baseline does not
    need; kinematic motion is enough. [review]

#### A9. Nav2, 3D planner, ESDF planning

*   **Pros:** A path towards autonomy.
*   **Cons:** Not a perception or teleoperation need.
*   **Reason for rejection:** See Cons. [review]

#### A10. ESS or other neural depth now

*   **Pros:** Possibly better depth.
*   **Cons:** Changes two variables at once. SGBM is the measured baseline.
*   **Reason for rejection:** See Cons. [review]

#### A11. Rewriting the launch architecture or a supervisor launch

*   **Pros:** One command for everything.
*   **Cons:** Undoes the simplification recorded in `live-perception.md`. The
    existing launches are enough.
*   **Reason for rejection:** See Cons. [review]

#### A12. Scripted trajectory as the live motion source

*   **Pros:** Repeatable motion without an operator.
*   **Cons:** Experiment mode cannot run unbounded (`cli.py:51`) and resets time
    each pass (`application.py:239`). `/cmd_vel` through `ros2 topic pub` is
    cheaper and also tests command input.
*   **Reason for rejection:** See Cons. [review]

#### A13. ROS-side `static_transform_publisher` for the stereo baseline

*   **Pros:** Static TF available without the simulator.
*   **Cons:** Copies the baseline into a second repository where it can drift.
*   **Reason for rejection:** Duplicates the baseline in a second repository.
    Used only if Stage 0a shows late subscribers miss transient-local
    `/tf_static` across Zenoh versions. [review]

#### A14. `run_estimated` argument in `dual_reconstruction.launch.yaml`

*   **Pros:** Reuses the dual launch's tested node block.
*   **Cons:** A launch argument that exists only to switch the CPU mapper off.
    Starting `stereo_reconstruction` directly needs no launch change.
*   **Reason for rejection:** See Cons. [D-6]

#### A15. Keep the CPU mapper running in live runs

*   **Pros:** Both maps visible, as in replay.
*   **Cons:** Not needed for live GPU reconstruction. It uses about 109% CPU
    (`docs/validation.md:16`) and would skew the Stage 0b measurements.
*   **Reason for rejection:** See Cons. [D-6]

#### A16. Custom middleware supervision or reconnection logic

*   **Pros:** Explicit handling of link loss.
*   **Cons:** Duplicates Zenoh's own behaviour. The command timeout already
    stops the vehicle when commands stop arriving, including on link loss.
*   **Reason for rejection:** See Cons. [D-11]

#### A17. `mouse_teleop`, a command repeater node, or a command queue

*   **Pros:** Steadier command stream than keyboard autorepeat.
*   **Cons:** Extra nodes or state for a problem not yet observed.
*   **Reason for rejection:** Extra nodes or state for a problem not yet
    observed; Stage 1 verifies that OS autorepeat plus the measured timeout is
    sufficient. [review]

#### A18. A separate `rov-ros` design doc, or keeping the brief as a standing document

*   **Pros:** Each repository documents its own side.
*   **Cons:** Two documents describing one interface drift apart. `rov_ws/AGENTS.md`
    forbids redundant documentation.
*   **Reason for rejection:** Two documents describing one interface drift
    apart. One canonical design in `rov-sim/docs/designs/live-ros-operation.md`;
    rov_ws docs point to it. [D-7]

#### A19. A third repository or shared configuration package for the interface

*   **Pros:** One place for topic names and frames.
*   **Cons:** Adds a layer and a dependency without a demonstrated need. The
    ROS 2 interface itself is the contract.
*   **Reason for rejection:** See Cons. [D-7]

### Deferred, not rejected

#### F1. Fixed-step `index / fps` clock for live runs (D-2a)

*   **Pros:** With `simulation.fps` near 11.8, gives roughly real-time motion,
    even frame intervals for cuVSLAM, repeatable stamps, and needs no cap or
    pause logic because retries already hold time (`application.py:289-306`).
*   **Cons:** The physical ROV will not deliver even intervals. Choosing
    fixed-step for simplicity or friendlier cuVSLAM input would hide the
    behaviour the trials need to see.
*   **Status:** Deferred. Decided only after Stage 0b measures integrated
    performance. Only one live clock mode is ever built. [author decision]

### Decided while drafting this document

#### A20. Live code inline in `application.py`

*   **Pros:** No new file; everything in one place.
*   **Cons:** Grows an already 469-line function with many mode branches
    (risk M3). Integration and timeout logic could only be tested inside Kit.
*   **Reason for rejection:** See Cons. [author decision]

#### A21. Live code inside `rov_sim/rosbag/`

*   **Pros:** Closest to `deps.py` and `contract.py`.
*   **Cons:** The package name and purpose become wrong. It puts the
    ground-truth-writing recording code next to live publishing, the leak path
    in risk M5.
*   **Reason for rejection:** See Cons. [author decision]

#### A22. A separate live loader (`load_ros()` with a shared `_overlay()`)

*   **Pros:** Live mode would not depend on the MCAP plugin or the
    `rosbag2_py` pin.
*   **Cons:** No supported setup provides `rclpy` without them (section 4.3).
    The split adds two functions, a message-type list and tests for a case
    that does not occur.
*   **Reason for rejection:** See Cons. [author decision]

#### A23. Duplicating the message builders in `live.py`

*   **Pros:** No change to the MCAP writer.
*   **Cons:** About 20 duplicated lines that must produce byte-identical
    CameraInfo and static TF to what the validated bags contain. Two copies
    can drift.
*   **Reason for rejection:** See Cons. [author decision]

#### A24. Using `perception.launch.yaml` as the live entry point

*   **Pros:** One existing command.
*   **Cons:** It includes `dual_reconstruction.launch.yaml`, which starts the
    CPU mapper that D-6 excludes from live runs.
*   **Reason for rejection:** Would start the CPU mapper in live runs. The live
    graph starts the four components separately (Technical Plan, section 5).
    [D-6]

#### A25. Publishing the applied command as `TwistStamped` for Foxglove (from risk M7)

*   **Pros:** The applied command becomes plottable in Foxglove.
*   **Cons:** One more publisher outside the five responsibilities the author
    set for `live.py`. The status line already reports command age and the
    moving/stopped state.
*   **Reason for rejection:** See Cons. [author decision]

#### A26. A CLI option or config key for the command timeout

*   **Pros:** Tunable without editing code.
*   **Cons:** A configuration option for a value that is set once from a Stage 1
    measurement (`rov_ws/AGENTS.md` rule 4).
*   **Reason for rejection:** See Cons. [author decision]

#### A27. Offset live stamps from `EPOCH_NS`

*   **Pros:** Time moves forward across simulator restarts, and live stamps
    share the bags' time base.
*   **Cons:** A forward jump after a restart still likely resets cuVSLAM, and
    the restart rule is still needed for TF and Foxglove buffers.
*   **Reason for rejection:** See Cons. [author decision]

#### A28. Perception stays on Fast DDS, bridged to Zenoh at the container edge

*   **Pros:** Keeps the tuned Fast DDS profile and avoids risk M2.
*   **Cons:** Adds a bridge process with its own configuration and version
    pairing, for a failure that has not been observed. Whether rmw_zenoh
    traffic can be bridged to a DDS graph without custom code is unverified.
*   **Reason for rejection:** Stage −1 tests M2 first; this is the first
    alternative to evaluate if Stage −1 fails because of Zenoh. [author decision]

## Critical User Journeys (CUJs)

### CUJ 1: Developer checks the perception stack on Zenoh (Stage −1)

*   **Given**: `rov_isaac_nvblox:latest` exists, `bags/full` is on disk, and no
    Zenoh package is installed in the container image or the WSL host ROS
    installation.
*   **When**: The developer starts the disposable container, runs the simulated
    install, installs the Zenoh packages, starts `rmw_zenohd`, and runs the
    2026-12-04 baseline graph with `RMW_IMPLEMENTATION=rmw_zenoh_cpp`.
*   **Then**: Package versions, simulated-install output and router lines are
    recorded. Depth and nvblox counts are compared with 6,113 of about 6,395.
    Removing the container leaves the host and image unchanged.

### CUJ 2: Operator drives the simulated ROV and watches the map grow (Stages 0b–2)

*   **Given**: Stages −1 and 0a have passed, the router runs at the D-4
    location, and both sides use the simulation `ROS_DOMAIN_ID`.
*   **When**: The operator starts, in this order, the router, Isaac with
    `--frames 0 --live`, the four perception commands (including the Foxglove
    bridge), teleop in the container, the Foxglove app on Windows and, if
    recording, `ros2 bag record`, then drives with the keyboard.
*   **Then**: The simulator prints one status line per second. The Foxglove app shows
    the cuVSLAM trajectory and the nvblox map in `cuvslam_odom`. Releasing the
    keys or pressing `k` stops the vehicle at once; losing teleop or the link
    stops it within `COMMAND_TIMEOUT_S` plus one loop period.

### CUJ 3: Developer confirms nothing else changed (Stage 2)

*   **Given**: The live changes are in place in both repositories.
*   **When**: The developer runs the `rov-sim` test suite, one bounded
    `--record-mcap` capture, `colcon test` for `rov_bringup` and `rov_mapping`,
    and `./bin/rov replay latest`.
*   **Then**: Every pre-existing test passes, the capture passes
    `check_pass`, and replay completes as before.

## Non-Functional Requirements

*   **Safety and isolation.** The simulator uses a dedicated `ROS_DOMAIN_ID`
    (D-12). Before any run next to physical hardware, `ros2 topic list` is run once
    with each RMW in use: with the hardware's RMW on the hardware domain, and
    with `rmw_zenoh_cpp` on the simulation domain. Neither shows the other's
    topics. If the hardware uses DDS, the check also confirms the Zenoh router
    is not reachable from the hardware's network. Any expired
    or missing command means zero velocity (D-10, D-11).
*   **Network exposure.** The Zenoh router listens on TCP 7447. A firewall rule
    or mirrored networking (D-4) widens what can reach it; each D-4 option
    records its rollback. D-4 records the router's listen endpoint and uses the
    narrowest one that works (WSL loopback before all interfaces); any Windows
    firewall rule is limited to the WSL subnet. Foxglove keeps binding
    `127.0.0.1` unless D-4 requires otherwise.
*   **Performance.** No throughput targets before Stage 0b. Reference: 11.82
    pairs/s sustained with an idle GPU; the shared-GPU live rate is expected to
    be lower. Risks M1 (link bandwidth) and M6 (silent depth
    thinning) apply; see Risks and Mitigations. `stereo.yaml` `max_keyframes:
    30000` stops depth production, without a log line, after about 90,000 pairs
    at stride 3 (about 2 h at 12 pairs/s), or about 30,000 pairs (about 42 min)
    if D-9 chooses stride 1.
*   **Rollout and rollback.** `--live` is opt-in; without it, every code path
    in `rov-sim` behaves as now. On the ROS side, nothing changes until the
    D-5 Dockerfile line and `live.launch.yaml`, each of which is one revert.
    The disposable container is removed with `docker rm -f rov-live-probe`.

## Additional Resources

*   `rov-sim/docs/ISAAC_SIM_6_1_VALIDATION.md` (render rate).
*   `rov-sim/docs/designs/isaac-stereo-mcap.md` (Pixi overlay, message contract).
*   `rov-sim/native_ros2_recording_research.md` (Zenoh 0.2.9 measurement).
*   `rov_ws/docs/validation.md` (254aec1 nvblox baseline).

## Future Improvements

*   **Applied command in Foxglove.** Publish the applied command as
    `TwistStamped` if Stage 1 or 2 shows the status line is not enough (A25).
*   **Physical-camera input.** The live contract in section 3 is the target the
    RGU camera driver must meet; differences (rectification, sim time,
    resolution) are handled when the hardware facts arrive.

--------------------------------------------------------------------------------

## Detailed Implementation Plan

The work is ordered by stage gate. A file changes only when the stage that
needs it is reached. Every stage writes its evidence into `docs/validation.md`
(file 18).

### Phase 0: Baselines (before any change)

No files change. Record in `docs/validation.md`:

*   The `rov-sim` test result with its existing runner
    (`python -m unittest discover -s tests -q`, `rov-sim/README.md:113`). This
    run is the regression baseline.
*   The `colcon test --packages-select rov_bringup rov_mapping` result.
*   The current WSL networking mode.

### Phase 1: Stage −1 (no repository changes)

Run section 6 and Stage −1 of section 7. Only `docs/validation.md` changes.
If Stage −1 fails, stop.

### Phase 2: Stage 0a (no repository changes)

Stage 0a's Kit-side steps use a temporary probe script, kept in the session
scratch directory and not committed. It runs inside `kit.exe`, not under Kit's
`python.bat`, because the existing `kit.exe` check in `deps.load()` refuses any
other process. It calls the unchanged `deps.load()` and plain `rclpy`. Results
go to `docs/validation.md`. If Stage 0a fails, stop and re-decide D-1.

### Phase 3: Resolve D-5 (after Stages −1 and 0a, before Stage 0b)

#### 1. `docker/nvblox.Dockerfile` (Modify, conditional on D-5)

*   **Type / Scope:** Container image.
*   **Proposed Changes:** Make this change only if D-5 chooses the shared
    image.
    *   Add `ros-jazzy-rmw-zenoh-cpp`, at the version recorded in
        `docs/validation.md`, and `ros-jazzy-teleop-twist-keyboard` to the
        existing `apt-get install` line. Update the header comment.
    *   If apt cannot provide the recorded version, record what it does
        provide and reopen D-5.
    *   Before D-5 closes, confirm how operators set `ROV_ISAAC_ROS_IMAGE` for
        replay (`src/rov_bringup/rov_bringup/replay.py:14,115`). That setting
        decides whether replay sees the change.

    If D-5 chooses a separate image instead, this file does not change. The
    separate image is designed at that point.
*   **Why:** Makes the proven disposable-container setup reproducible.

### Phase 4: Stage 0b

#### 2. `rov-sim/rov_sim/rosbag/deps.py` (Modify)

*   **Type / Scope:** Python, Kit-process ROS loader.
*   **Proposed Changes:** Add `rosgraph_msgs/msg/Clock` and
    `geometry_msgs/msg/Twist` to `MESSAGE_TYPES`. `load()` is otherwise
    unchanged (section 4.3). Where wording says "MCAP recording" and would
    mislead a live-mode user, make it mode-neutral. This includes the module
    docstring.
*   **Why:** Live mode reuses the existing loader (section 4.3, risk B2).

#### 3. `rov-sim/tests/test_rosbag_deps.py` (Modify)

*   **Type / Scope:** Unit tests.
*   **Proposed Changes:** The existing fakes cover the two added message
    types. The existing cases pass.
*   **Why:** Keeps the loader tests valid.

#### 4. `rov-sim/rov_sim/rosbag/writer.py` (Modify)

*   **Type / Scope:** Python, MCAP writer.
*   **Proposed Changes:**
    *   Expose the CameraInfo, static-transform and Image construction as
        module-level builders that take the message classes, and have
        `PassBagWriter` use them.
    *   The transform builder stays shared with `write_frame`'s ground-truth
        `/tf` (`writer.py:141`).
    *   Stamping stays with each caller.
*   **Why:** One way of building messages for both recorded and live input
    (section 4.4). The recorded message content must not change. The
    existing `tests/test_rosbag_writer.py` and a bounded `--record-mcap`
    capture that passes `check_pass` check this.

#### 5. `rov-sim/rov_sim/live.py` (Create)

*   **Type / Scope:** Python, live ROS 2 operation.
*   **Proposed Changes:** Implement section 4.1, including `spin`. These
    contract points must hold:
    *   node `rov_sim_live`;
    *   the six publishers, with the QoS from section 3;
    *   the `/cmd_vel` subscription at depth 1;
    *   one shared stamp per step on both Images, both CameraInfos and
        `/clock`, with `/clock` published first;
    *   `COMMAND_TIMEOUT_S = 0.5`, provisional until file 10;
    *   no ROS imports at module level;
    *   the initial pose read from `cfg["robot"]`: `position_m`, and yaw from
        `rotation_xyz_deg`.
*   **Why:** Covers the five responsibilities in section 4.1, with no loop,
    thread or framework.

#### 6. `rov-sim/tests/test_live.py` (Create)

*   **Type / Scope:** Unit tests (`unittest`, CPU only, no Kit or ROS).
*   **Proposed Changes:**
    *   `active_velocity`, `on_command`, `integrate`, `step` and `report`:
        the behaviour in section 4.1. That covers expiry at the timeout
        boundary, rejection of non-finite commands, body-frame rotation, use
        of the measured `dt`, and the status states.
    *   With the existing fakes (`tests/rosbag_fakes.py`):
        *   `start` subscribes to `/cmd_vel` at depth 1;
        *   `publish` gives all five per-step messages the same stamp and
            publishes `/clock` first.
    *   CLI:
        *   `--live --frames 0` is accepted;
        *   `--live` without `--frames 0` fails;
        *   each rejected flag fails, with an error that names the flag.
*   **Why:** Covers the Kit-free logic, plus the contract points that a live
    run would show only as silent misbehaviour.

#### 7. `rov-sim/rov_sim/cli.py` (Modify)

*   **Type / Scope:** Python, argument parsing.
*   **Proposed Changes:**
    *   Add `--live` (store-true), with the help text from section 4.5.
    *   `--live` requires `--frames 0`.
    *   `--live` together with any D-8 flag, `--startup-only` or
        `--validate-only` is an error that names the flag.
    *   The live checks run before the existing `--frames 0` rules
        (`cli.py:51-72`), so the error reports the live conflict.
*   **Why:** D-8, checked only where input enters.

#### 8. `rov-sim/rov_sim/application.py` (Modify)

*   **Type / Scope:** Python, simulation loop.
*   **Proposed Changes (section 4.2):**
    *   **Setup:** with `--live`, load ROS through `deps.load()` and add its
        report to the status output. Call `live.start` after scene export
        and warmup, immediately before the step loop. Then the first step
        covers one step's worth of time, not the whole setup.
    *   **Recorder:** skip `PoseRecorder` creation in live mode
        (`:254-255`).
    *   **Per step:** `live.spin`, `live.step` and `set_pose` replace the
        fixed-step time and the experiment lines (`:276-280`). `live.publish`
        and `live.report` run after the pair is acquired.
    *   **Teardown:** the existing `finally` (`:452`) calls `live.stop`
        whenever live state exists. That includes the case where
        `live.start` failed after `rclpy.init()`.
    *   **Camera backend:** any backend is accepted. Stage 0b records which
        one ran.
*   **Why:** `application.py` keeps the loop and the lifecycle. Live mode
    enters the loop body at three fixed points, plus setup and teardown
    (risk M3).

#### 9. `src/rov_mapping/config/stereo.yaml` (Modify)

*   **Type / Scope:** Parameters.
*   **Proposed Changes:**
    *   Key the file with `/**:` instead of `stereo_reconstruction:`, so it
        applies under any node name (D-6 correction). Only
        `src/rov_mapping/launch/dual_reconstruction.launch.yaml:92` loads
        this file, so replay is unaffected.
    *   Only if D-9 chooses stride 1: set `keyframe_stride: 1`. That also
        changes replay, and the D-9 entry in `docs/validation.md` says so.
*   **Why:** Fixes the node-name mismatch at its root. Also carries D-9.

Then run Stage 0b. Its numbers settle D-2a and D-9, and give the worst step
interval for D-10. If the author sets D-2a to anything other than "keep",
that is a new design change and is reviewed before implementation.

### Phase 5: Stage 1

#### 10. `rov-sim/rov_sim/live.py` (Modify)

*   **Type / Scope:** Constant update.
*   **Proposed Changes:** Set `COMMAND_TIMEOUT_S` to the sum of three values,
    all recorded in `docs/validation.md`:
    *   the measured autorepeat initial delay;
    *   the maximum step interval recorded for Stage 0b;
    *   the stated margin.

    Cite that entry in the constant's comment.
*   **Why:** D-10.

### Phase 6: Stage 2 and operational launch

#### 11. `src/rov_bringup/launch/live.launch.yaml` (Create)

*   **Type / Scope:** ROS 2 launch (YAML frontend).
*   **Proposed Changes:**
    *   **Includes:** `cuvslam.launch.yaml`, `nvblox.launch.yaml` and
        `rov_mapping/dual_foxglove.launch.py`, with `view: estimated` and the
        Foxglove bind address chosen under D-4.
    *   **Node:** one `node` for `rov_mapping/stereo_reconstruction`, named
        `stereo_reconstruction`, using
        `$(find-pkg-share rov_mapping)/config/stereo.yaml`.
    *   **Header comment:** it needs `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and
        the simulation `ROS_DOMAIN_ID` in the environment, its input is the
        live simulator, and it points to the canonical design.
    *   **Left out:** no arguments, no `set_env`, no teleop.
*   **Why:** D-6 calls for one minimal operational launch file built from the
    proven commands. It is written only after Stage 2 passes with the manual
    commands.

#### 12. `src/rov_bringup/launch/perception.launch.yaml` (Modify, comment only)

*   **Type / Scope:** Comment.
*   **Proposed Changes:** Replace lines 2–5 so that they say three things:
    *   the input is the stereo topics plus `/tf_static` from a bag;
    *   live simulator runs use `live.launch.yaml` instead, which has no CPU
        mapper;
    *   physical cameras would still need their sim-time, size and
        rectification settings checked.

    Leave the `set_env` unchanged.
*   **Why:** The current comment becomes wrong once the simulator publishes
    `/clock` and rectified 752×480 frames.

### Phase 7: Documentation (after the observed runs)

#### 13. `rov-sim/docs/designs/live-ros-operation.md` (Create)

*   **Type / Scope:** Canonical design.
*   **Proposed Changes:** This document, moved after formal review and
    approval, with its links adjusted for `rov-sim`. The worktree review copy
    `live-ros-operation.md` is then deleted.
*   **Why:** D-7.

#### 14. `docs/architecture.md` (Modify)

*   **Type / Scope:** Architecture documentation.
*   **Proposed Changes:** Next to the scope sentence at line 30, add the D-7
    decision:
    *   `rov-sim` changes are allowed for live ROS 2 communication,
        underwater stereo publishing, external vehicle control and their
        validation, and for nothing else;
    *   the ownership split;
    *   the ROS 2 interface as the contract;
    *   a link to `rov-sim/docs/designs/live-ros-operation.md`.
*   **Why:** D-7 records the lifted read-only rule here.

#### 15. `docs/designs/fresh-isaac-capture-replay.md`, `docs/designs/unified-ros2-bringup.md`, `docs/designs/wsl-capture-concept.md` (Modify)

*   **Type / Scope:** Historical designs.
*   **Proposed Changes:** Add one line under each non-goal that excludes
    simulator changes or live transport (`:28`, `:29`, `:20`): "Superseded
    for live operation by the decision in `docs/architecture.md`." Leave the
    original text unchanged.
*   **Why:** D-7: add pointers, not rewrites.

#### 16. `docs/designs/live-perception/live-perception.md` (Modify)

*   **Type / Scope:** Component design.
*   **Proposed Changes:** Add a short "Live simulator input" paragraph
    covering:
    *   the live graph (`live.launch.yaml`);
    *   why the CPU mapper is excluded (D-6);
    *   a link to the canonical design.

    The stale "nvblox deferred" line (`:64`) is reported separately, not
    fixed here.
*   **Why:** D-7: `rov_ws` docs extend and point to the design rather than
    repeat it.

#### 17. Operator docs with Fast DDS exports (Modify)

*   **Type / Scope:** Operator docs.
*   **Proposed Changes:** Add one sentence next to each
    `FASTRTPS_DEFAULT_PROFILES_FILE` export and the related note: "this
    applies to replay on Fast DDS; live simulator operation uses
    `rmw_zenoh_cpp`", with a link to the canonical design. The places are:
    *   `docs/getting-started.md:52`
    *   `docs/cli-reference.md:30`
    *   `docs/workflows/data-playback.md:50,95`
    *   `docs/workflows/data-recording.md:113`
    *   `docs/workflows/slam.md:23`
    *   `docs/troubleshooting.md:94`
*   **Why:** Operators must not think the Fast DDS export configures live
    runs.

#### 18. `docs/validation.md` (Modify, every stage)

*   **Type / Scope:** Validation history.
*   **Proposed Changes:** Add one dated entry for the Phase 0 baselines and
    one for each of Stages −1, 0a, 0b, 1 and 2. Each entry records:
    *   the evidence listed in section 7;
    *   the installed versions and configuration;
    *   the decisions it settled (D-2a, D-4, D-5, D-9, D-13, and the D-10
        value).

    Failures are recorded the same way.
*   **Why:** Every validation claim in this design must trace back to an
    entry.

#### 19. `rov-sim/README.md` (Modify)

*   **Type / Scope:** Usage documentation.
*   **Proposed Changes:**
    *   Update the Pixi workspace note (`:37-42`) to say that both
        `--record-mcap` and `--live` need it.
    *   Update the `deps.py` row (`:309`), which currently says
        "`--record-mcap` only".
    *   Add a short `--live` usage entry, covering the rejected-flag rule and
        a link to `docs/designs/live-ros-operation.md`.
*   **Why:** Users of `rov-sim` need to know the flag exists and what it
    requires.

#### 20. `rov-sim/docs/designs/isaac-stereo-mcap.md` (Modify)

*   **Type / Scope:** Existing design.
*   **Proposed Changes:** Add one sentence after the non-goals at `:166` and
    `:168`: the "measured and rejected" verdict and the "no live preview or
    `/clock`" non-goal apply to recording, and `live-ros-operation.md` covers
    live transport.
*   **Why:** Prevents the two designs from appearing to contradict each
    other.

**Files explicitly not changed:**
*   `src/rov_mapping/launch/dual_reconstruction.launch.yaml`
*   `src/rov_bringup/launch/cuvslam.launch.yaml`
*   `src/rov_bringup/launch/nvblox.launch.yaml`
*   `src/rov_bringup/rov_bringup/replay.py`
*   `src/rov_mapping/rov_mapping/reconstruction.py`
*   `rov-sim/rov_sim/rosbag/contract.py`
*   `rov-sim/rov_sim/robots/bluerov.py`
*   `rov-sim/configs/tank.yaml`

### Verification Plan

*   **Build:** `colcon build --packages-select rov_bringup rov_mapping` in the
    disposable container.
*   **Unit tests:**
    *   `rov-sim`: run the existing `unittest` runner. Every test in the
        Phase 0 baseline passes, plus the new cases in files 3 and 6.
    *   `rov_ws`: `colcon test --packages-select rov_bringup rov_mapping`
        passes as it did at the baseline.
*   **Static analysis:** no new checks are added.
*   **Coverage:**
    *   Every Kit-free and ROS-free function in `live.py` has a test:
        `on_command`, `active_velocity`, `integrate`, `step` and `report`.
    *   The depth-1 subscription and the shared stamp have tests that use
        the fakes.
    *   Every rejected flag has a test.
*   **E2E/Integration:**
    *   Starting Kit with `--frames 0 --live` reaches the first status line.
    *   Stages −1, 0a, 0b, 1 and 2 run as specified in section 7, with their
        evidence in `docs/validation.md`.
    *   Regression checks:
        *   one bounded `--record-mcap` capture passes `check_pass`;
        *   `./bin/rov replay latest` completes;
        *   after Stage 2, `ros2 launch rov_bringup live.launch.yaml` brings
            up the same graph as the manual commands;
        *   in a live run, `ros2 topic info -v` shows one publisher on
            `/clock` and no simulator publisher on `/tf`;
        *   on `/tf_static`, registered publisher endpoints and actual
            transform publication are checked separately: `ros2 topic info -v`
            lists `rov_sim_live` (cuVSLAM also registers an endpoint), and a
            late transient-local subscriber, such as `ros2 bag record`,
            receives exactly one transform, the simulator's
            `left → right_camera_optical_frame`. Observed 2026-12-07.
