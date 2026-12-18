# RoboRacer operational command reference

## 1. How to use this document

Use this guide to observe a run, record a benchmark, or analyze an existing
dataset. Start with the workflow below and follow the linked terminal commands.
The [development environment](DEVELOPMENT_ENVIRONMENT.md) covers the host and
containers, the [evaluation guide](LOCALIZATION_SIMULATION.md) defines the
metrics, and the [project record](PROJECT_RECORD.md) records validation status.

### Current operator workflow

**Review existing IFAC results first.** The clean and deformed five-lap
comparisons are already recorded. On the development checkout with those
artifacts, open `temporary_reports/028_ifac_deformation_readable_report.md` in
VS Code Markdown Preview for the findings and figures. The report and run data
are local and Git-ignored. Use [Open run deliverables](#9-open-run-deliverables)
to find individual scorecards, plots and recordings.

| What you want to do | Where to start | What you get |
| --- | --- | --- |
| **Observe clean IFAC** | [PF with RViz](#persistent-rviz-baseline) or [GT primary-only with RViz](#observe-gt-primary-only-in-rviz) | Choose the PF baseline for the full PnC stack or the GT research profile for the primary controller alone. Both run without recording. |
| **Record a clean IFAC reference** | [Recorded five-lap baseline](#recorded-five-lap-baseline) | Headless benchmark with the selected speed profile, lap result, bag, scorecard and plots. |
| **Inspect or compare a deformed IFAC track** | [Create or reopen a session](#ifac-boundary-deformation), then [clean versus deformed IFAC](#clean-versus-deformed-ifac) | Live RViz observation or a recorded pair. Gym uses the deformation and PF keeps the original map. The recorded pair adds regional error and command plots. |
| **Run the Tempo Coffee experiment in simulation** | [A1 interactive](#13-a1--interactive-tempo-simulation-in-three-terminals) or [A2 timed and recorded](#12-tempo-coffee-experimental-pfpnc-and-low-speed-comparison) | Choose A1 for live observation and A2 for a dataset ready for offline analysis. Both use the experimental Tempo raceline. |
| **Operate or review Tempo onboard** | [B1–B4 onboard bringup and logging](#5-onboard-stack-and-passive-measurement), then [B5 transfer and analysis](#b5-dataset-transfer-and-offline-analysis) and [offline comparison](#10-compare-two-analyzed-runs) | Human-controlled experimental run or review of a preserved bag. Use A2 for comparable simulation evidence. Historical raw bags may lack deployment provenance. |

For simulation, start in the [canonical Foxy container](#2-open-the-canonical-container).
The IFAC launcher and the timed Tempo runner start their own simulator, PF and
PnC. Stop another stack in the same ROS domain before launching either.
Use the [regression checks](#6-essential-regression-checks) or
[short closed-loop smoke](#7-closed-loop-localization-smoke-check) when you need
an integration check before recording laps.

<!-- table-of-contents:start -->
**Table of contents**

- [1. How to use this document](#1-how-to-use-this-document)
  - [Current operator workflow](#current-operator-workflow)
- [2. Open the canonical container](#2-open-the-canonical-container)
- [3. Perfect-localization simulator and full stack](#3-perfect-localization-simulator-and-full-stack)
- [4. IFAC PF speed benchmarks](#4-ifac-pf-speed-benchmarks)
  - [Persistent RViz baseline](#persistent-rviz-baseline)
  - [Recorded five-lap baseline](#recorded-five-lap-baseline)
  - [Clean versus deformed IFAC](#clean-versus-deformed-ifac)
  - [IFAC GT primary-only feasibility check](#ifac-gt-primary-only-feasibility-check)
    - [Observe GT primary-only in RViz](#observe-gt-primary-only-in-rviz)
    - [Run the recorded GT feasibility pair](#run-the-recorded-gt-feasibility-pair)
- [5. Onboard stack and passive measurement](#5-onboard-stack-and-passive-measurement)
  - [B1. Terminal 1 — established vehicle bringup](#b1-terminal-1--established-vehicle-bringup)
  - [B2. Terminal 2 — explicitly selected Tempo PF and RViz](#b2-terminal-2--explicitly-selected-tempo-pf-and-rviz)
  - [B3. Terminal 3 — current experimental Tempo PnC](#b3-terminal-3--current-experimental-tempo-pnc)
  - [B4. Terminal 4 — simple passive logging](#b4-terminal-4--simple-passive-logging)
  - [B5. Dataset transfer and offline analysis](#b5-dataset-transfer-and-offline-analysis)
- [6. Essential regression checks](#6-essential-regression-checks)
- [7. Closed-loop localization smoke check](#7-closed-loop-localization-smoke-check)
- [8. Record and analyze an evaluation run](#8-record-and-analyze-an-evaluation-run)
- [9. Open run deliverables](#9-open-run-deliverables)
  - [Preserve originals when reanalyzing recorded runs](#preserve-originals-when-reanalyzing-recorded-runs)
- [10. Compare two analyzed runs](#10-compare-two-analyzed-runs)
  - [Matched reference-section review](#matched-reference-section-review)
- [11. Offline raceline workbench](#11-offline-raceline-workbench)
  - [IFAC boundary deformation](#ifac-boundary-deformation)
  - [Open GUI and generate](#open-gui-and-generate)
  - [Reopen a session](#reopen-a-session)
  - [Headless generation and explicit export](#headless-generation-and-explicit-export)
  - [Verify selection and hand off to existing interfaces](#verify-selection-and-hand-off-to-existing-interfaces)
  - [Deliverables and essential checks](#deliverables-and-essential-checks)
- [12. Tempo Coffee experimental PF/PnC and low-speed comparison](#12-tempo-coffee-experimental-pfpnc-and-low-speed-comparison)
  - [Goal and prerequisites](#goal-and-prerequisites)
  - [Host terminal: verify and enter the existing container](#host-terminal-verify-and-enter-the-existing-container)
  - [Simulation container: build, choose assets and verify selection](#simulation-container-build-choose-assets-and-verify-selection)
  - [A2 — timed run, stop and offline analysis](#a2--timed-run-stop-and-offline-analysis)
  - [Optional monitoring terminal](#optional-monitoring-terminal)
  - [Troubleshooting and evidence to retain](#troubleshooting-and-evidence-to-retain)
- [13. A1 — interactive Tempo simulation in three terminals](#13-a1--interactive-tempo-simulation-in-three-terminals)
  - [Goal and preconditions](#goal-and-preconditions)
  - [A1 Terminal 1 — persistent Tempo simulator and RViz](#a1-terminal-1--persistent-tempo-simulator-and-rviz)
  - [A1 Terminal 2 — PF with the explicit Tempo map](#a1-terminal-2--pf-with-the-explicit-tempo-map)
  - [A1 Terminal 3 — persistent full PnC with the selected experimental raceline](#a1-terminal-3--persistent-full-pnc-with-the-selected-experimental-raceline)
  - [A1 verification and troubleshooting](#a1-verification-and-troubleshooting)
  - [A1 stop and cleanup](#a1-stop-and-cleanup)
  - [A1 data outputs and optional diagnostic recording](#a1-data-outputs-and-optional-diagnostic-recording)

<!-- table-of-contents:end -->

## 2. Open the canonical container

On the dev laptop host:

```bash
cd /home/mzhou/f1tenth_dev
./scripts/rr_container.sh status
./scripts/rr_container.sh shell
```

Inside each container terminal, source the ROS installation and workspace:

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
source install/local_setup.bash
```

Open a second container shell with `./scripts/rr_container.sh shell` when a
workflow calls for another terminal. Stop a launch with Ctrl-C in its terminal;
do not stop the container.

## 3. Perfect-localization simulator and full stack

Use two sourced container terminals. Build each package group before launching.

Terminal 1 — simulator:

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-select f1tenth_gym_ros
source install/local_setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

Terminal 2 — existing full PnC stack:

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-select centerline_tools path_following_v2 reactive_control_v2 drive_arbitration_v2 oudtra_driver_bringup
source install/local_setup.bash
ros2 launch oudtra_driver_bringup full_stack_sim_launch.py
```

This is the perfect-localization reference workflow. It uses the normal simulator
profile and is not a PF localization evaluation.

<a id="4-pf-localization-simulator-and-manual-full-stack"></a>

<a id="4-slow-ifac-pf-baseline"></a>

## 4. IFAC PF speed benchmarks

The profiles use the same clean IFAC map, optimized raceline and PF/PnC
configuration. Choose `slow` (0.5–2.0 m/s), `moderate` (0.5–3.0 m/s), or
`high` (0.5–4.5 m/s). These are command limits. Actual speed also depends
on curvature, control and safety.

### Persistent RViz baseline

Paste this entire block into one terminal **inside the running
`f1tenth_gym_ros_rocker` container**. The last line starts the simulator, PF,
planning and control, and opens RViz.

```bash
cd /sim_ws &&
source /opt/ros/foxy/setup.bash &&
colcon build --packages-select f1tenth_gym_ros particle_filter centerline_tools \
  path_following_v2 reactive_control_v2 drive_arbitration_v2 oudtra_driver_bringup &&
source install/local_setup.bash &&
bash src/oudtra_driver_bringup/scripts/run_ifac_baseline.sh moderate --interactive
```

Change `moderate` on the last line to `high` or `slow`.
Wait for `Interactive simulation running`, then watch the car in RViz. Press
**Ctrl-C once in the same terminal** to stop the stack. The session runs
without recording.

The [launcher](../oudtra_driver_bringup/scripts/run_ifac_baseline.sh) lists the
paths and ROS domain (106). Stop any other simulation in that domain first.
If RViz cannot connect to the display, check the `DISPLAY` and `XAUTHORITY`
settings in the running Rocker container and inspect `sim.log` in the log
directory printed by the runner. A display failure can leave the simulator
running. Use Ctrl-C to stop it.

### Recorded five-lap baseline

Paste into a terminal inside the container after the targeted build above.
Stop any existing IFAC session first. This block does not start RViz.

```bash
cd /sim_ws
source /opt/ros/foxy/setup.bash
source install/local_setup.bash
PROFILE=moderate  # use high or slow for the other profiles
RUNS=/sim_ws/src/oudtra_driver_bringup/runs
RUN_DIR="$RUNS/ifac_${PROFILE}_five_laps_$(date -u +%Y%m%dT%H%M%SZ)"
echo "Run directory: $RUN_DIR"
bash src/oudtra_driver_bringup/scripts/run_ifac_baseline.sh "$PROFILE" \
  --laps 5 --run-duration-sec 360 --record-dir "$RUN_DIR" \
  --result-json "$RUN_DIR/result.json" \
  --source-revision "${ROBORACER_MAIN_REV:-}" --pf-revision "${ROBORACER_PF_REV:-}" \
  --source-state "${ROBORACER_SOURCE_STATE:-unknown}"
ros2 run oudtra_driver_bringup analyze_localization_run.py "$RUN_DIR"
```

The runner captures the selected configuration and asset hashes. Set
`ROBORACER_MAIN_REV`, `ROBORACER_PF_REV` and `ROBORACER_SOURCE_STATE` before
recording if source provenance is required. Leave them unset when unknown.

The observer starts at the evaluation-start station and counts each complete
reference length of signed forward progress. Backtracking subtracts progress.
The observer rejects large projection jumps, gaps in truth, poses more than
1 m from the reference, and reported collisions. Loss of motion or arrival of
the 360 s evaluation deadline before lap five fails the run. Each validated
lap prints to the terminal. Ctrl-C aborts and finalizes the partial recording.

On the host, open the timestamped directory under `oudtra_driver_bringup/runs/`
and select `report.md` for plots and measurements. The local
`IFAC_SPEED_BENCHMARKS.md` index links to the three speed comparison runs, and
`IFAC_SLOW_BASELINE.md` links to the original slow reference. Each
dated run keeps `report.md`, `metrics.json`, `plots/`, `rosbag/`,
`smoke_result.json`, `metadata.yaml`, `config/` and `logs/`. For a failed run,
open its printed directory and inspect `smoke_result.json` and `logs/`. If
the bag has an evaluation interval, the analyzer can report that partial run.
Check the lap result separately from the analyzer status.

### Clean versus deformed IFAC

Run inside the built and sourced Rocker workspace. Generate the fixed reference
scenario once. The command creates a new directory and refuses to overwrite an
existing export. Leave all files in the bundle together.

```bash
cd /sim_ws
source /opt/ros/foxy/setup.bash
source install/local_setup.bash
SCENARIO=/sim_ws/src/centerline_tools/centerline_output/deformations/ifac_outer_inward_1m
python3 src/centerline_tools/boundary_deformation_workbench.py --generate-ifac-example "$SCENARIO"
```

Reopen the example or substitute your own exported `session.yaml`.

```bash
python3 src/centerline_tools/boundary_deformation_workbench.py \
  --open-session "$SCENARIO/session.yaml"
```

Start an interactive run using one of these commands. Stop with Ctrl-C before
starting another run. RViz's occupancy display comes from PF's original map.
The Gym-generated scan reflects the actual simulated wall. Open the scenario's
`preview.png` to see the deformation directly.

```bash
bash src/oudtra_driver_bringup/scripts/run_ifac_baseline.sh slow --interactive
bash src/oudtra_driver_bringup/scripts/run_ifac_baseline.sh slow --interactive \
  --deformation-session "$SCENARIO/session.yaml"
```

The recorded pair uses the same selected profile, configured start, raceline,
five-lap goal and timeout. The simulator uses the specified deformation only
for the second run. Keep both output folders, including partial results. The
comparator expects the clean run first and the deformed run second.

```bash
PROFILE=slow  # or moderate or high
# Optional: select your own workbench export.
# SCENARIO=/sim_ws/src/centerline_tools/centerline_output/deformations/ifac_20261213T204005273040Z
RUNS=/sim_ws/src/oudtra_driver_bringup/runs
PAIR="$RUNS/ifac_deformation_${PROFILE}_$(date -u +%Y%m%dT%H%M%SZ)"

run_ifac_trial() {
  local output=$1
  shift
  bash src/oudtra_driver_bringup/scripts/run_ifac_baseline.sh "$PROFILE" \
    --laps 5 --run-duration-sec 360 --record-dir "$output" \
    --result-json "$output/result.json" \
    --source-revision "${ROBORACER_MAIN_REV:-}" --pf-revision "${ROBORACER_PF_REV:-}" \
    --source-state "${ROBORACER_SOURCE_STATE:-unknown}" "$@"
  ros2 run oudtra_driver_bringup analyze_localization_run.py "$output"
}
run_ifac_trial "${PAIR}_clean"
run_ifac_trial "${PAIR}_deformed" --deformation-session "$SCENARIO/session.yaml"
ros2 run oudtra_driver_bringup compare_localization_runs.py "${PAIR}_clean" "${PAIR}_deformed" \
  --output-dir "${PAIR}_comparison" --deformation-region
```

In the host file tree, open `oudtra_driver_bringup/runs/IFAC_DEFORMATION_COMPARISON.md`
for the one-section example or
`oudtra_driver_bringup/runs/ifac_manual_four_sections_20261213T204005Z/INDEX.md`
for the manual four-section experiment at all three speeds. Future runs have their own `report.md`, plots,
`smoke_result.json`, bag and captured configuration. The comparison has a
regional localization plot and a steering/speed-command figure per edit.
Command plots use time-aligned GT to locate final `/drive` demand on the
reference raceline. The horizontal axis is signed distance from the projected
wall peak, with a window of 1.5 m either side. Five-lap bags can take several minutes
to analyze offline. Check lap completion in each runner
result even when analysis succeeds. Different map identities suppress formal
deltas. A partial run can inform debugging, but it does not replace a matched
five-lap benchmark.

### IFAC GT primary-only feasibility check

Run this research check inside the built and sourced simulation container.
It uses the moderate 3.0 m/s-cap profile, Gym truth and the existing primary
planner and follower. The runner isolates discovery to loopback in ROS domain
117 and uses a dedicated Gym command topic. External arbitration, reactive
control and lower safety are absent. Planner yielding and feasibility stops
remain enabled. This procedure is for simulation.

#### Observe GT primary-only in RViz

From the development host, run this in a terminal attached to the existing
simulation desktop. The container needs the built Foxy workspace and GUI access.

```bash
docker exec -it f1tenth_gym_ros_rocker bash -lc '
  source /opt/ros/foxy/setup.bash &&
  source /sim_ws/install/local_setup.bash &&
  cd /sim_ws/src &&
  python3 oudtra_driver_bringup/scripts/run_ifac_gt_primary.py --sim-only --interactive
'
```

Wait for `RViz running`. The car drives on clean IFAC with the moderate
profile. This mode starts no rosbag and has no lap limit or evaluation timeout.
Press **Ctrl-C** in that terminal or close RViz to shut down this session.
A collision or loss of the primary command path also ends the run.
Diagnostic logs are in the temporary container directory printed at startup.

To observe an existing verified deformation, append
`--deformation-session /sim_ws/src/centerline_tools/centerline_output/deformations/<session>/session.yaml`
to the Python command. RViz displays the original planner map in either case.
For deformed runs, the live scan reflects the actual Gym walls.

#### Run the recorded GT feasibility pair

```bash
cd /sim_ws/src
OUT="oudtra_driver_bringup/runs/ifac_gt_primary_$(date -u +%Y%m%dT%H%M%SZ)"
python3 oudtra_driver_bringup/scripts/run_ifac_gt_primary.py --sim-only --output "${OUT}_clean"
python3 oudtra_driver_bringup/scripts/run_ifac_gt_primary.py --sim-only --output "${OUT}_deformed" \
  --deformation-session centerline_tools/centerline_output/deformations/ifac_20261213T204005273040Z/session.yaml
```

Each arm attempts three laps with a 110 s evaluation deadline. Ctrl-C ends
the current arm and finalizes its evidence. Open each new directory's
`result.json` for the terminal outcome, lap events, graph, limits and bag
counts. The bag retains truth, commands, planner diagnostics, active path,
scans and TF. Preserve the directory even if the check terminates early.

## 5. Onboard stack and passive measurement

Run these four terminals on the onboard computer. Assume the repository, PF
submodule and curated Tempo assets are already deployed and built, and the existing
bringup works. Use your normal vehicle control/stop procedure.

### B1. Terminal 1 — established vehicle bringup

On the **onboard host**, use your existing startup sequence unchanged:

```bash
~/start_gui_host.sh
~/f1tenth_ws/src/f1tenth_system/scripts/run_container_loc.sh
```

Then **inside the onboard container**:

```bash
source /opt/ros/foxy/setup.bash
source /f1tenth_ws/install/setup.bash
ros2 launch f1tenth_stack bringup_launch.py
```

Leave running. This starts the normal sensor, odometry, hardware and mux path.

### B2. Terminal 2 — explicitly selected Tempo PF and RViz

Enter the container from another **onboard-host terminal**:

```bash
docker exec -it f1tenth_onboard /bin/bash
```

Then run **inside the container**:

```bash
source /opt/ros/foxy/setup.bash
source /f1tenth_ws/install/setup.bash
ros2 launch particle_filter localize_onboard_rviz_launch.py \
  map_yaml:=/f1tenth_ws/src/f1tenth_dev/centerline_tools/tempo_coffee_scanned_20261002_00.yaml
```

Use RViz **2D Pose Estimate** once at the car's actual position and heading on the
Tempo map. Leave PF/RViz running. The launch uses its installed onboard PF config;
`map_yaml` explicitly replaces the old implicit IFAC selection. A missing map/image
fails rather than choosing another track. No simulator parameters are involved.

### B3. Terminal 3 — current experimental Tempo PnC

Enter the container from another **onboard-host terminal**:

```bash
docker exec -it f1tenth_onboard /bin/bash
```

Then run **inside the container**:

```bash
source /opt/ros/foxy/setup.bash
source /f1tenth_ws/install/setup.bash
ros2 launch oudtra_driver_bringup full_stack_localization_onboard_launch.py \
  track:=tempo_coffee allow_experimental:=true
```

Leave running. Enable/control autonomy with your existing vehicle procedure after
PF initialization. The adapter applies the existing comparison-speed profile: **0.5–2.0 m/s**
ordinary forward-command range and **2.0 m/s absolute final-command cap** across
path following and safety. No configuration arguments or generated files need
operator management. The startup banner shows the exact installed CSV, map,
status, direction and speed limits. Safety can still slow/stop/reverse. Everything
else retains onboard defaults; the experimental path is not relabelled validated.
Autonomy `/drive` passes through the mux to `/ackermann_cmd` toward the VESC.

### B4. Terminal 4 — simple passive logging

> **Current status (2026-11-20):** low-speed closed-loop integration has been
> demonstrated in simulation and a human-operated onboard session. The standardized
> onboard acquisition-and-comparison procedure is **not yet established**. The raw
> logger below is usable, and offline comparison is exploratory; the structured
> alternative still needs real-car workflow qualification. See the
> [milestone record](PROJECT_RECORD.md#2026-11-20--ai-assisted-workflow-and-low-speed-localization-integration-milestone).

> **Recording choice for serious future comparisons — human-confirmed requirement (2026-11-12).**
> The simple raw logger below is supported historical/diagnostic evidence (including
> Session 3); B5 can import it, but deployed configuration identity can remain unknown.
> Prefer a **simple structured, provenance-aware operator workflow** for future
> comparison datasets: exact deployed source/effective configurations, map/raceline
> hashes, speed profile, explicit evaluation start/end, sensor/command evidence,
> clean finalization and transfer-ready metadata. The existing passive structured
> alternative below is software/mock validated, **not hardware-qualified**. Improving
> its operator usability and capture completeness is an explicit open requirement;
> it is not implemented or deployed by this comparison task. Do not infer deployed
> settings merely from the config paths passed to a recorder.


Enter the container from another **onboard-host terminal**:

```bash
docker exec -it f1tenth_onboard /bin/bash
```

Then run **inside the container**:

```bash
source /opt/ros/foxy/setup.bash
source /f1tenth_ws/install/setup.bash
ros2 bag record -o "/f1tenth_ws/onboard_runs/tempo_raw_$(date -u +%Y%m%dT%H%M%SZ)" \
  /pf/pose/odom /pf/health /odom /scan \
  /raceline_path /drive /ackermann_cmd \
  /drive_arbitration_v2/status /drive_arbitration_v2/selected_mode \
  /reactive_control_v2/status /reactive_control_v2/lower_safety_status \
  /sensors/core /sensors/imu/raw /sensors/servo_position_command \
  /tf /tf_static /initialpose
```

This is an ordinary passive rosbag, extending your earlier status/drive recording
with pose, reference and sensor evidence. No separate preflight, interval marking
or metadata setup. It does not launch/control/reset anything. Start another bag
with the same command for the next attempt; the timestamp creates a new directory.
Only messages published during recording are captured; late-started recording
may miss an earlier initial-pose event or latched reference/static TF.

**Stop:** use your normal vehicle stop/manual override first. Ctrl-C T4 to finalize
the bag, then stop T3, T2 and T1 as usual. Stopping recording does not stop the car;
releasing the latched auto button alone is not a disarm.

**Output:** `/f1tenth_ws/onboard_runs/tempo_raw_<UTC>/` contains the bag's
`metadata.yaml` and database files. This is raw diagnostic evidence, **not** the
shared analyzer's run `metadata.yaml`/interval contract. Follow B5 to import this
raw bag before analysis. To capture an explicit evaluation interval and deployed
provenance at recording time, use the structured recorder **instead**:

<details>
<summary>Optional Terminal 4 alternative — structured dataset for offline analysis</summary>

In the same sourced onboard container shell:

```bash
REPO=/f1tenth_ws/src/f1tenth_dev
RACELINE="$REPO/centerline_tools/tracks/tempo_coffee/raceline_points_experimental.csv"
RUN_DIR="/f1tenth_ws/onboard_runs/tempo_structured_$(date -u +%Y%m%dT%H%M%SZ)"
ros2 run oudtra_driver_bringup record_onboard_localization.py "$RUN_DIR" \
  --map-yaml "$REPO/centerline_tools/tempo_coffee_scanned_20261002_00.yaml" \
  --map-image "$REPO/centerline_tools/tempo_coffee_scanned_20261002_00.pgm" \
  --raceline-csv "$RACELINE" \
  --config pf="$REPO/particle_filter/config/localize.yaml" \
  --config pnc="$REPO/oudtra_driver_bringup/config/full_stack.yaml" \
  --config path="$REPO/path_following_v2/config/path_following_v2.yaml" \
  --config reactive="$REPO/reactive_control_v2/config/reactive_control_v2.yaml" \
  --config arbitration="$REPO/drive_arbitration_v2/config/drive_arbitration_v2.yaml" \
  --config speed="$REPO/oudtra_driver_bringup/config/comparison_speed_limits.yaml"
```

No separate preflight command: the recorder checks its own required evidence on
startup and reports any missing signals. Press **Enter** when you want the evaluated
interval to begin; Ctrl-C ends/finalizes it after the human stops the car. The
recorder never enables autonomy. It produces run `metadata.yaml`, `rosbag/`,
`config/` and `logs/`, with source/asset/config hashes and the explicit interval.
Keep a short operator note of the activity, interventions and stop reason; direction
here is `csv`. Inputs named by `--config` are hashed, not all copied automatically.
Preserve the deployed files alongside the dataset when retaining comparison evidence.
Missing evidence remains missing; no physical-car recorder validation is claimed.

</details>

### B5. Dataset transfer and offline analysis

**After recording:** transfer → import raw bag → analyze → compare. These steps run
on the **development laptop**, not the vehicle. No ROS replay or live simulator is
needed for onboard analysis. A raw bag's `metadata.yaml` is bag indexing metadata,
not the evaluation run metadata; importing creates the missing run wrapper without
inventing the deployed source/configuration or successful completion.

**Host terminal — copy from the onboard computer:** replace the SSH stub once.
The package-local raw inbox is Git-ignored and bind-mounted into the analysis
container, so no additional Docker copy is needed after transfer.

```bash
cd /home/mzhou/f1tenth_dev
mkdir -p oudtra_driver_bringup/onboard_runs
VEHICLE='<onboard-user>@<onboard-host>'
rsync -a "$VEHICLE:~/f1tenth_ws/onboard_runs/" oudtra_driver_bringup/onboard_runs/
docker exec -it f1tenth_gym_ros_rocker /bin/bash
```

The SSH address is intentionally a placeholder. Current delivered bags have already
been copied to that inbox. Original root `onboard_runs/` files are preserved too.

**Inside the simulation/analysis container — build once after pulling updates:**

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-select oudtra_driver_bringup
source install/local_setup.bash
```

**Import and analyze the selected third recording:** these exact offsets describe
this delivered bag's observed motion, not a general setting for every future run.
The timestamped output makes each manual import distinct.

```bash
BASE=/sim_ws/src/oudtra_driver_bringup
RAW="$BASE/onboard_runs/tempo_raw_20261105T202752Z"
RUN="$BASE/runs/tempo_onboard_session3_motion_$(date -u +%Y%m%dT%H%M%SZ)"
ros2 run oudtra_driver_bringup import_onboard_bag.py "$RAW" \
  --output-dir "$RUN" --start-offset-sec 7.2 --end-offset-sec 64.8 \
  --scenario-id tempo_coffee_scanned_20261002_00
ros2 run oudtra_driver_bringup analyze_localization_run.py "$RUN"
```

For a different raw bag, change `RAW`; omit both offset options to analyze its whole
recording, including stationary/startup time, or supply explicit reviewed bounds.
`--inspect-only` prints SQLite integrity, duration, topic/count and raw-file hashes
without creating output. Existing output directories are rejected. Do not point
`analyze_localization_run.py` directly at a raw bag or manufacture a smoke PASS.
Structured-recorder datasets already have `metadata.yaml` plus `rosbag/`: skip
import and pass that complete run directory directly to the analyzer.

**Compare with simulation:** use an existing successfully analyzed A2 run. For the
current local validation dataset:

```bash
SIM="$BASE/runs/tempo_sim_dependency_regression_20261107"
COMPARISON="$BASE/runs/tempo_sim_vs_onboard_session3_$(date -u +%Y%m%dT%H%M%SZ)"
ros2 run oudtra_driver_bringup compare_localization_runs.py \
  "$SIM" "$RUN" --output-dir "$COMPARISON"
```

That simulation dataset is local ignored evidence, not downloaded by Git. If absent,
run/analyze [A2](#12-tempo-coffee-experimental-pfpnc-and-low-speed-comparison) first
and assign its output directory to `SIM`. Keep the same map, selected reference,
direction and declared speed profile for the intended comparison. Matching filenames
alone do not establish what was deployed on the car.

**Open on the laptop host:** container prefix `/sim_ws/src` corresponds to
`/home/mzhou/f1tenth_dev`. Each imported run contains:

| Artifact | Purpose |
| --- | --- |
| `report.md`, `metrics.json`, `plots/` | Human scorecard, machine results and engineering figures |
| `metadata.yaml`, `import_audit.json`, `config/` | Explicit interval, roles/settings, unknown provenance and raw hash audit |
| `rosbag/` | Complete copied raw bag; original input remains untouched |
| Comparison `report.md`, `comparison.json` | Side-by-side results and reasons deltas are withheld |

The current completed examples are `runs/tempo_onboard_session3_motion_20261105/`
and `runs/tempo_sim_vs_onboard_session3_20261107/` under this package. Open their
`report.md`; the selected-run figures are in its `plots/` directory. Retain whole
run directories, not just JSON or images. Raw inboxes, run datasets and temporary
handoffs stay uncommitted.

**Interpretation:** 100% fresh-pose delivery is not 100% healthy localization.
Raw imports cannot recover missing deployed revisions, PF map/config hashes,
initialization events, task completion or collision evidence. No onboard GT means
absolute accuracy is NOT_APPLICABLE. The current split speed/IMU adapter is absent,
so vehicle-response smoothness and stall evidence remain unavailable. Comparison
PASS means the table was generated; unknown identity/evidence suppresses numerical
deltas. It does not establish matched sections or simulator/onboard equivalence.

## 6. Essential regression checks

After rebuilding affected packages and sourcing again:

```bash
cd /sim_ws
python3 -m pytest -q \
  src/particle_filter/test/test_launch_time_contracts.py \
  src/oudtra_driver_bringup/test
```

The checks cover PF launch-time defaults, evaluation-profile isolation,
initialization inputs, metric alignment, missing data, and existing full-stack
launch contracts. All tests must pass; this command does not replace a runtime
simulation check.

## 7. Closed-loop localization smoke check

This command starts simulator, PF, and the explicit evaluation-profile PnC stack,
initializes PF once, checks physical motion, and cleans up its own processes:

```bash
cd /sim_ws
SCENARIO_ID=ifac_roboracer
SIM_CONFIG=/sim_ws/src/f1tenth_gym_ros/config/sim_ifac_roboracer.yaml
MAP_YAML=/sim_ws/src/f1tenth_gym_ros/maps/ifac_roboracer.yaml
RACELINE=/sim_ws/src/centerline_tools/output_backup/ifac_roboracer/raceline_points_optimized.csv
LOCALIZE_CONFIG=/sim_ws/src/particle_filter/config/localize_sim.yaml
ros2 run oudtra_driver_bringup run_localization_smoke.py \
  --scenario-id "$SCENARIO_ID" \
  --sim-config "$SIM_CONFIG" \
  --pf-map-yaml "$MAP_YAML" \
  --raceline-csv "$RACELINE" \
  --raceline-direction csv \
  --localize-config "$LOCALIZE_CONFIG" \
  --run-duration-sec 15 \
  --result-json /tmp/localization_smoke.json
```

PASS means exit 0 and JSON `"result": "PASS"`. Use an unused ROS domain with
`--ros-domain-id` when another experiment is active. This runner already owns
the launch sequence; do not start the manual terminals above in the same domain.
It is headless by default and requires no display. Add `--with-rviz` only for
interactive observation; RViz appearance is not benchmark evidence.

## 8. Record and analyze an evaluation run

From a **host terminal**, preserve repository revisions when opening the existing
container. The revisions identify source history; they do not prove installed
binaries are current.

```bash
cd /home/mzhou/f1tenth_dev
git status --short
docker exec -it \
  -e ROBORACER_MAIN_REV="$(git rev-parse HEAD)" \
  -e ROBORACER_PF_REV="$(git -C particle_filter rev-parse HEAD)" \
  f1tenth_gym_ros_rocker bash
```

Inside that container shell, build/source the runner and its dependency closure,
then use a descriptive run ID. Set `--source-state` to `clean` or `dirty` from the
host status when known; `unknown` remains explicit.

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-up-to oudtra_driver_bringup
source install/local_setup.bash
RUN_DIR="/sim_ws/src/oudtra_driver_bringup/runs/ifac_pf_closed_loop_localization_baseline_$(date -u +%Y%m%dT%H%M%SZ)"
SCENARIO_ID=ifac_roboracer
SIM_CONFIG=/sim_ws/src/f1tenth_gym_ros/config/sim_ifac_roboracer.yaml
MAP_YAML=/sim_ws/src/f1tenth_gym_ros/maps/ifac_roboracer.yaml
RACELINE=/sim_ws/src/centerline_tools/output_backup/ifac_roboracer/raceline_points_optimized.csv
LOCALIZE_CONFIG=/sim_ws/src/particle_filter/config/localize_sim.yaml
```

Run and analyze it after all simulation processes stop:

```bash
ros2 run oudtra_driver_bringup run_localization_smoke.py \
  --scenario-id "$SCENARIO_ID" \
  --sim-config "$SIM_CONFIG" \
  --pf-map-yaml "$MAP_YAML" \
  --raceline-csv "$RACELINE" \
  --raceline-direction csv \
  --localize-config "$LOCALIZE_CONFIG" \
  --run-duration-sec 15 \
  --record-dir "$RUN_DIR" \
  --source-revision "$ROBORACER_MAIN_REV" \
  --pf-revision "$ROBORACER_PF_REV" \
  --source-state unknown \
  --result-json /tmp/localization_smoke_recorded.json

ros2 run oudtra_driver_bringup analyze_localization_run.py "$RUN_DIR"
ros2 run oudtra_driver_bringup analyze_sim_timing.py "$RUN_DIR"
cat "$RUN_DIR/report.md"
cat "$RUN_DIR/metrics.json"
```

The run directory contains `metadata.yaml`, `smoke_result.json`, `rosbag/`,
`config/`, `logs/`, `metrics.json`, `timing.json`, `report.md`, and `plots/`. The
host-visible equivalent is
`/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/<descriptive-run-id>/`.

For a simple performance matrix, repeat with one descriptive run directory per
scenario, such as `..._offset0`, `..._offset_x02m`, or `..._duration30s`.
Compare the generated `metrics.json` files offline. This is measurement
collection only; no thresholds or automated ranking are defined yet.

To verify reproducibility, analyze the same run twice and compare hashes:

```bash
sha256sum "$RUN_DIR/metrics.json" "$RUN_DIR/report.md"
ros2 run oudtra_driver_bringup analyze_localization_run.py "$RUN_DIR"
sha256sum "$RUN_DIR/metrics.json" "$RUN_DIR/report.md"
```

To add a new track, copy/add its map image and YAML, generate and validate
`raceline_points_optimized.csv`, and create a simulator config with the track map
path and start pose. Set the five variables above to the new scenario and assets;
the runner preflight checks map agreement and raceline geometry before launch.
The evaluation integration overlay remains unchanged.

## 9. Open run deliverables

Open the human report and plots from the host after analysis:

```text
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/<descriptive-run-id>/report.md
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/<descriptive-run-id>/metrics.json
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/<descriptive-run-id>/plots/trajectory_xy.png
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/<descriptive-run-id>/plots/position_error.png
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/<descriptive-run-id>/plots/reference_trajectory.png
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/<descriptive-run-id>/plots/smoothness_oscillations.png
```

`report.md` is the concise human scorecard; `metrics.json` is the machine result;
`plots/` contains the figures; `rosbag/`, `metadata.yaml`, `config/`, and `logs/`
are the raw evidence and provenance. Run datasets are ignored by Git and should
be archived or shared explicitly when needed.

### Preserve originals when reanalyzing recorded runs

**Goal:** enable the shared PF tracking, health, upstream command and split-response
analysis on preserved inputs without overwriting earlier reports. No simulator,
vehicle, ROS replay or live topics are required. In the **analysis container**:

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-select oudtra_driver_bringup
source install/local_setup.bash
RUNS=/sim_ws/src/oudtra_driver_bringup/runs
REVIEW_ID=$(date -u +%Y%m%dT%H%M%SZ)
for NAME in tempo_onboard_session3_motion_20261105 tempo_onboard_session1_motion_20261105 tempo_onboard_session2_motion_20261105 tempo_sim_dependency_regression_20261107; do
  ros2 run oudtra_driver_bringup reanalyze_localization_run.py "$RUNS/$NAME" \
    --output-dir "$RUNS/${NAME}_shared_metrics_$REVIEW_ID"
done
SIM_RUN="$RUNS/tempo_sim_dependency_regression_20261107_shared_metrics_$REVIEW_ID"
ONBOARD_RUN="$RUNS/tempo_onboard_session3_motion_20261105_shared_metrics_$REVIEW_ID"
COMPARISON_DIR="$RUNS/tempo_shared_metrics_comparison_$REVIEW_ID"
ros2 run oudtra_driver_bringup compare_localization_runs.py \
  "$SIM_RUN" "$ONBOARD_RUN" --output-dir "$COMPARISON_DIR"
```

The tool copies `rosbag/`, config snapshots when present, and metadata into a new
self-contained directory; an existing output is rejected. It preserves unknown
deployment identity, stores raw-file hashes and the analysis signal contract, then
writes `report.md`, `metrics.json` and `plots/`. It does not change recording or
launch behavior. For one run, supply its actual source directory instead of the
loop. A failed analysis leaves its new directory for diagnosis; select a new output
name after correction. Ordinary `analyze_localization_run.py NEW_RUN` regenerates
that copy deterministically. Exit 0 means analysis PASS, not driving qualification.

For the completed 2026-11-11 review, open on the **host**:

```text
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/tempo_shared_metrics_onboard_session3_motion_20261105_reanalyzed_20261111/report.md
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/tempo_shared_metrics_sim_dependency_regression_20261107_reanalyzed_20261111/report.md
/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/tempo_shared_metrics_sim_vs_onboard_session3_review_20261111/report.md
```

Change `session3` to `session1` or `session2` for the other onboard reports.
Each report links its figures. Keep complete original and new directories for
transfer/archive. Session 2 retains genuine evidence gaps; IMU qualification and
historical deployment identity remain unresolved. Do not patch metadata to unlock
deltas. Processing these bags requires only standard recorded role types; raw
VESC custom telemetry is preserved but is not required by the current analyzer.

## 10. Compare two analyzed runs

**Goal:** inspect simulation and onboard results side by side, offline.
**Preconditions:** the two preserved directories exist, both have successful
schema-2 analysis, and the operator has checked scenario/assets/configuration.
A successful comparison command does not establish sim/onboard equivalence.

In the **sourced simulation/analysis container**, explicitly select real directories:

```bash
SIM_RUN='/sim_ws/src/oudtra_driver_bringup/runs/<actual-simulation-run>'
ONBOARD_RUN='/sim_ws/src/oudtra_driver_bringup/runs/<actual-copied-onboard-run>'
COMPARISON_DIR="/sim_ws/src/oudtra_driver_bringup/runs/sim_vs_onboard_$(date -u +%Y%m%dT%H%M%SZ)"
# Reanalysis is needed if metrics.json is absent, older-schema, or analyzer changed.
ros2 run oudtra_driver_bringup analyze_localization_run.py "$SIM_RUN"
ros2 run oudtra_driver_bringup analyze_localization_run.py "$ONBOARD_RUN"
ros2 run oudtra_driver_bringup compare_localization_runs.py \
  "$SIM_RUN" "$ONBOARD_RUN" --output-dir "$COMPARISON_DIR"
```

Replace placeholders before copying commands. Keep the comparison directory
separate from either input run; no simulator, replay or live ROS graph is needed.

**Expected output:** `report.md` and `comparison.json` in `COMPARISON_DIR`. On the
host, replace `/sim_ws/src/` with `/home/mzhou/f1tenth_dev/`. Read each run's report,
plots and `metrics.json` alongside the comparison, especially applicability and
per-row reasons for suppressed deltas. Retain the two complete run directories,
comparison output, configs/assets, hashes and operator notes together.

**Comparability checks:** inspect simulation `metadata.yaml` `track.assets` /
`selected_raceline` / `configs`, onboard `assets` / `configs` / repository provenance,
and both `metrics.json` identity/settings. Compare actual map YAML/image and CSV
hashes, direction, speed limits, PF configuration, timing/evaluation intervals and
analyzer definitions. Inspect speed profile snapshots and runtime parameter evidence,
not filenames alone. The tool checks declared identity/settings and metric evidence;
it does not automatically enforce every map/direction/speed qualification. Current
onboard metadata does not populate all comparison identity fields, so unknown
identity will suppress deltas. Do not edit metadata to manufacture comparability.

| Result family | Interpretation across platforms |
| --- | --- |
| Availability, continuity, command smoothness | Potentially common when method, evidence, settings, timing and coverage agree; inspect row reasons |
| Absolute position/yaw accuracy | Simulation GT only; onboard without independent GT is NOT_APPLICABLE, never zero |
| Tracking / pace | New PF tracking uses estimated map pose on both platforms. Legacy tracking/pace retain platform-specific GT/proxy evidence. Matching metric names do not establish comparable deployment identity |
| Forward-speed / yaw-rate response | Qualified adapters required; measured onboard IMU yaw-rate support remains incomplete |
| Robustness | Collision absence needs qualified evidence; counts depend on observation coverage and interval |

**Stop/cleanup:** analysis is offline; do not launch a vehicle to run it. Preserve
original bags/metadata when regenerating outputs. **Troubleshooting:** missing/
malformed data may yield UNAVAILABLE_DATA or ANALYSIS_ERROR. Analysis PASS establishes
evidence processing, not successful driving. The pipeline has no matched-section
alignment, automatic hardware qualification or causal platform score. See the
[formal comparison contract](LOCALIZATION_SIMULATION.md#54-compare-completed-runs).

### Matched reference-section review

**Goal:** inspect the same PF-aligned reference traversal in a recorded simulation
and a preserved onboard session. This produces **exploratory differences**, separately from the strict
certified comparator. No vehicle, simulator or replay needs to be running for analysis.
For a new source simulation use A2 headless (omit `--with-rviz`), with the explicit
Tempo assets/speed profile; preserve the full recording. The completed example below
uses the fresh 30 s headless run from November 12.

In the **analysis container**:

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-select oudtra_driver_bringup
source install/local_setup.bash
RUNS=/sim_ws/src/oudtra_driver_bringup/runs
SIM_RUN="$RUNS/tempo_matched_section_headless_pf_pnc_20261112_analysis"
ONBOARD_RUN="$RUNS/tempo_shared_metrics_onboard_session3_motion_20261105_reanalyzed_20261111"
MATCHED_DIR="$RUNS/tempo_session3_vs_fresh_sim_reference_review_$(date -u +%Y%m%dT%H%M%SZ)"
ros2 run oudtra_driver_bringup compare_matched_sections.py \
  "$SIM_RUN" "$ONBOARD_RUN" --output-dir "$MATCHED_DIR"
```

Default: first complete continuous reference traversal on each input, starting at
recorded station 0, with no health-based selection. `--section-start-m` and
`--section-length-m` deliberately select a different section; `--matching-config`
changes documented **analysis-only** tolerances. Existing output directories are
rejected. Missing/ambiguous coverage fails clearly; do not weaken gates to obtain a
number. `MATCHED SECTION EXPLORATORY PASS` means processing succeeded, not simulator
fidelity, equal deployed settings or acceptable driving.

Open `MATCHED_DIR/report.md`, `comparison.json`, `station_signals.json`, `plots/`,
`sim_section/report.md`, `onboard_section/report.md`, and
`strict_comparison/report.md`. Start with `plots/trajectory_xy.png` (raceline/PF/GT overlay) and
`plots/trajectory_map.png` (three panels with circuit-map context). The background
is the captured simulation map; it does not establish historical onboard map identity.
`plots/pf_health_positions.png` adds GOOD/DEGRADED/INVALID/UNKNOWN markers to full
onboard and matched positions, with a time/station view for repeated laps and gaps.
The comparison renderer also updates the full source reports with
`plots/heading_analysis.png` and simulation-only `plots/raceline_gt_pf_overlay.png`.
Open `MATCHED_DIR/plots/heading_comparison.png` for matched heading traces and its
report's **Heading comparison** subsection for definitions and links to each full
run. PF/GT heading error measures simulator localization accuracy; PF/reference
heading deviation measures believed tracking, including possible avoidance/reverse.
Onboard has no independent truth. All heading tables reuse existing statistics,
converted to degrees; no new certified deltas are introduced.

For controller behavior, follow the comparison report's **Full-run control mode,
PF quality and tracking review** links. Each source report has a shared-time
`plots/control_quality_timeline.png`, separate full-size controller/safety/quality/
deviation maps, mode exposure bars and a transition table quoting recorded reasons.
`control_mode_analysis.json` preserves exact observations and timestamps. These
full-window views retain mode changes outside the matched traversal. Selection is
upstream of lower safety and onboard mux authority; receive-time exposure is not
exact actuator dwell, and UNKNOWN is missing evidence.

The full-size spread maps and the separate heading-orientation / heading-deviation
figures are now the report defaults. Optional overview links retain the combined
views without forcing small legends in Markdown preview.

For spatial tracking interpretation, open
`plots/pf_reference_deviation_positions.png`: matched simulation/onboard PF poses
colored by distance to the raceline, with circuit context, direction arrows and a
shared meter scale. Each full source report also has its own complete-window view
beside **PF-estimated raceline tracking**. Gray spokes show nearest-reference
projections. These are estimated tracking deviations, not wall clearance or absolute
localization errors. Keep this continuous-color plot distinct from categorical PF
health colors.

To explain full-window onboard PF alarms using the inspected monitor and reference
settings, run this optional **offline** addendum after comparison generation. It
never changes deployed PF settings or qualifies unknown historical configuration:

```bash
ros2 run oudtra_driver_bringup explain_pf_health.py "$ONBOARD_RUN" \
  --pf-source /sim_ws/src/particle_filter/particle_filter/particle_filter.py \
  --health-profile /sim_ws/src/particle_filter/config/localize.yaml \
  --comparison-dir "$MATCHED_DIR"
```

Open `ONBOARD_RUN/report.md` → **PF health over the evaluation interval** for the
spatial quality plot, plain-language GOOD/DEGRADED/INVALID/UNKNOWN explanation,
scenario table and recorded-diagnostic/replayed-counter figure. The separate
`plots/pf_health_failure_modes.png` shows those explanations on four map/raceline
panels; `pf_health_failure_modes.json` retains the exact causal associations.
`pf_health_explanation.json` retains the diagnostic/replay evidence.
The following **Particle spread, quality and reasons side by side**
subsection adds `plots/pf_spread_quality_map.png` and
`plots/pf_spread_quality_relationships.png`: three aligned maps separately show spread,
quality and warning reason, followed by distributions and qualified correlation checks.
Read `pf_spread_quality.json` for exact paired evidence; spread is not true pose error. Its reference
profile replay does not establish physical pose error or deployed identity; missing
or incompatible evidence fails clearly instead of being explained as a known cause.

The completed local result is
`tempo_session3_vs_headless_sim_matched_section_20261112/` under `RUNS`.
On the host replace `/sim_ws/src/` with `/home/mzhou/f1tenth_dev/`. Preserve the full
original inputs, runtime parameter evidence, cropped copies and comparison together.
**Three preserved report groups (local datasets):**

| Onboard session | Matched report directory under `RUNS` | Full onboard evidence |
| --- | --- | --- |
| 1 | `tempo_session1_vs_headless_sim_matched_section_20261113/report.md` | `full_onboard_session1/report.md` within that group |
| 2 | `tempo_session2_vs_headless_sim_matched_section_20261113/report.md` | `full_onboard_session2/report.md` within that group |
| 3 | `tempo_session3_vs_headless_sim_matched_section_20261112/report.md` | `tempo_shared_metrics_onboard_session3_motion_20261105_reanalyzed_20261111/report.md` under `RUNS` |

Sessions 1/2 each use a separate fresh 30 s headless simulation, named
`tempo_sessionN_repeat_headless_pf_pnc_20261113_analysis` (N = 1 or 2). Use that
path as `SIM_RUN` and the corresponding
`tempo_shared_metrics_onboard_sessionN_motion_20261105_reanalyzed_20261111` as
`ONBOARD_RUN` in the command above. All groups include direction arrows in their
XY/map plots and preserve prior figures under `plots/pre_direction_arrows/`.
Session 2's complete matched traversal is covered, while its later full-window gap
remains visible in the full onboard scorecard. Detailed local handoff/index entries
are under ignored `temporary_reports/`; they are not supplied by a Git clone.

Reference station is separate from raw-odometry driven
progress; headline smoothness definitions are unchanged. Historical onboard
configuration/IMU uncertainty remains, and certified deltas stay gated. See
[matching method and limits](LOCALIZATION_SIMULATION.md#matched-reference-section-comparison).

## 11. Offline raceline workbench

**Race-day:** open the existing container ([section 2](#2-open-the-canonical-container)),
then run the map pair. A working display opens the GUI; no special GUI flag is needed.
The workbench only generates/selects files: it never launches a simulator or vehicle.
[Package contract](../centerline_tools/README.md#2-workbench-contract) owns methods/limits.

### Open GUI and generate

```bash
cd /sim_ws/src/centerline_tools
python3 raceline_workbench.py \
  tempo_coffee_scanned_20261002_00.pgm tempo_coffee_scanned_20261002_00.yaml
```

Each invocation creates a fresh, descriptive session and shows the most recent
verified export for the same map hashes as a labelled preview. **Open Previous
Session** resumes it explicitly; preview alone never changes downstream selection.
Wheel-zoom at the map cursor; toolbar pan/zoom and **Fit Map** are available.
Click **Generate Raceline**,
then **Try More Settings** if needed; review candidates, try presets/advanced values
or **Edit Path Manually**. **Preset Values** shows exact settings for every choice.
Advanced numerical controls support dragging and typed values; **Apply Settings
& Close** stages trial settings, Cancel discards the draft. **Show Candidate** is
preview only; **Check File** validates without exporting. Explicit clearance/curvature
edits require confirmation and create a new session/profile with no inherited
validation or selection; generate/validate again. Auto-search never changes limits.
Custom-profile PASS does not establish real vehicle steering or onboard suitability.
Use **Finish / Exit** for saved-file/status confirmation; **Save Validated & Exit**
exports/selects a passing candidate and closes, or exit preserving current files.
Tempo is a difficult failure fixture, not an accepted track. For the known successful
IFAC fixture use its explicitly reviewed profile:

```bash
python3 raceline_workbench.py \
  /sim_ws/src/f1tenth_gym_ros/maps/ifac_roboracer.png \
  /sim_ws/src/f1tenth_gym_ros/maps/ifac_roboracer.yaml \
  --config config/raceline_workbench_ifac.yaml
```

### Reopen a session

Use the exact SESSION directory printed by the console/displayed in the GUI.
A bare `--open-session` opens a file picker at the session home; choose its report.
For explicit reopening (also works headless):

```bash
WORKBENCH_DIR='/absolute/session/directory/printed/by/the/workbench'
python3 raceline_workbench.py --open-session "$WORKBENCH_DIR"
```

Maps/config are recovered and hash-checked; do not resupply them. A changed solver
profile or stale map/centerline requires a new session. Existing compatible saved
manual E/A/X edits remain resumable. Closing the editor without Save cannot select
an old edit or substitute the centerline.

### Headless generation and explicit export

```bash
python3 raceline_workbench.py \
  tempo_coffee_scanned_20261002_00.pgm tempo_coffee_scanned_20261002_00.yaml \
  --headless --auto-search
```

Exit `0` means a validated output or deliberate experimental export exists; it is
**not** a production-validity verdict. Exit `1` means no usable export, `2` an input/
action error. Search exhaustion means no valid candidate in the bounded schedule,
not physical infeasibility. Read the YAML/status and preview before selection.

In the GUI use **Select / Export Validated**, or **Export Experimental** followed by
its failed-check confirmation. Headless selection is equally explicit:

```bash
python3 raceline_workbench.py --open-session "$WORKBENCH_DIR" \
  --headless --select-validated best
# Only after reviewing that specific failed candidate's diagnostic report:
python3 raceline_workbench.py --open-session "$WORKBENCH_DIR" \
  --headless --export-experimental 008_geometry
```

Replace the example ID with the intended candidate. `--export-experimental` itself
is the explicit CLI acknowledgment. It writes exact candidate geometry and failed
checks to experimental files; it cannot create a validated output. Reference-only
previews are rejected. Export never starts or enables vehicle control.

### Verify selection and hand off to existing interfaces

```bash
SELECTED="$WORKBENCH_DIR/selected_raceline.yaml"
python3 resolve_selected_raceline.py "$SELECTED"
# For deliberate experimental simulation only:
python3 resolve_selected_raceline.py "$SELECTED" --allow-experimental
```

The helper prints the absolute CSV, status, candidate, direction and manifest.
Missing/changed CSV, map or validation evidence fails. Add `--map-yaml "$MAP_YAML"`
to verify caller-map identity. `--format json` is machine-readable; `--format pnc`
prints the existing `raceline_csv_path:=... raceline_direction:=...` arguments;
`--format publisher` prints `csv_path:=... direction:=...`. These print arguments
without launching anything. Use the **validated-only** resolver for ordinary production handoff. The human-authorized
Tempo experimental exception uses the explicit hash-qualified bundle and onboard
procedure in [section 5](#5-onboard-stack-and-passive-measurement); no status is relabelled. A custom offline vehicle
profile also needs independent physical-envelope review; changing an analysis
limit does not change hardware or authorize onboard use.

For simulation, build/source the affected packages first. Use the same explicit
scenario/simulator/map/PF variables from [section 7](#7-closed-loop-localization-smoke-check)
or [section 8](#8-record-and-analyze-an-evaluation-run). Substitute the manifest
for the CSV/direction pair; the runner still performs map/scenario preflight:

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-select centerline_tools oudtra_driver_bringup
source install/local_setup.bash
ros2 run oudtra_driver_bringup run_localization_smoke.py \
  --scenario-id "$SCENARIO_ID" --sim-config "$SIM_CONFIG" \
  --pf-map-yaml "$MAP_YAML" --localize-config "$LOCALIZE_CONFIG" \
  --selected-raceline "$SELECTED" \
  --run-duration-sec 15 --result-json /tmp/selected_raceline_smoke.json
```

Add `--allow-experimental` **only** for an intentionally selected experimental
simulation. The tool will reject it otherwise. Never change the explicit map to
silence a mismatch. Add the recording/provenance arguments from section 8 to
preserve a run; metadata retains the manifest hash, validation status and resolved
CSV/hash, and copies `selected_raceline.yaml` / `selected_raceline_validation.yaml`.
The existing config snapshot retains the actual reference CSV.

**Which CSV is active?** The resolver shows selection before launch; the runner's
result JSON records `selected_raceline` and `track.assets.raceline_csv`, and full-stack
startup logs print the path/direction. Inspect the running publisher if needed:

```bash
ros2 param get /raceline_publisher csv_path
ros2 param get /raceline_publisher direction
```

### Deliverables and essential checks

Container session home: `/sim_ws/src/centerline_tools/centerline_output/workbench/`.
Host home: `/home/mzhou/f1tenth_dev/centerline_tools/centerline_output/workbench/`.
The console prints the exact session directory. Open `preview.png` for map/curvature,
`raceline_workbench_report.yaml` for attempts/limits, and `selected_raceline.yaml`
for the active handoff. Validated files are `raceline_points_optimized.csv` and
`raceline_validation.yaml`; experimental files are `raceline_points_experimental.csv`
and `experimental_validation.yaml`. Raw candidate/manual files are never implicitly
selected. Detailed generation/manual logs and candidate diagnostics stay in session.

Local V2 examples are `ifac_race_day_v2_validated_20261011` and
`tempo_coffee_race_day_v2_search_20261011`. They are ignored offline validation data,
not guaranteed downloadable assets. The IFAC selection also passed a 10 s recorded
closed-loop handoff in `oudtra_driver_bringup/runs/ifac_selected_raceline_v2_handoff_20261011/`;
open its `report.md`, `smoke_result.json`, `metadata.yaml`, `selected_raceline.yaml`,
`selected_raceline_validation.yaml`, `config/reference_csv.csv` and `plots/`. Tempo
experimental export was not driven. Previous V1 examples remain intact. All source paths in manifests must be reachable in the
consuming environment; container paths refer to the host bind mounts.

```bash
cd /sim_ws/src/centerline_tools
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest test/ -q -p no:cacheprovider
```

Use `PYTHONDONTWRITEBYTECODE=1` to avoid modifying retained tracked bytecode.
GUI usability still needs human operator review; display-free operation uses
`--headless` and saved previews.


### IFAC boundary deformation

Inside the running Rocker container with a display, open the original IFAC
map and reference paths:

```bash
cd /sim_ws/src/centerline_tools
python3 boundary_deformation_workbench.py --original-map ../f1tenth_gym_ros/maps/ifac_roboracer.yaml
```

1. Zoom with the wheel and pan with the Matplotlib toolbar. Turn pan off
   before placing points.
2. Click A, B and then P on the same purple wall. P must lie inside the
   highlighted shorter arc. Drag the handles, type wall stations, or use the
   **P along arc** slider (0% at A, 100% at B). The offset slider runs from
   0 to 0.30 m. Both sliders update their numeric fields and respond to typing
   in those fields. The wall outline moves during a drag. Release the slider
   to update the occupancy preview and validate the edit. Choose **inward**
   to narrow the corridor or **outward** to widen it. For typed settings
   and direction changes, click **Apply numeric settings**.
   The existing validation still requires P inside the arc and an offset of
   at least one map pixel.
3. Click **Add deformation** to place another A/B/P section. Click a numbered
   marker on the map or use **Previous / Next** to revisit an edit.
   **Remove deformation** removes the selected edit, and **Undo edit or click**
   restores it. Leave a gap between sections.
4. When validation passes, click **Export validated map**. The terminal prints
   the path to `session.yaml`. Open the matching folder on the host under
   `centerline_tools/centerline_output/deformations/` for the PNG/YAML pair,
   the before/after `preview.png`, and the session. Close the window to stop.

To edit an exported map, set `MAP` to its `deformed_map.yaml` path inside the
container. Keep `deformed_map.png` and `session.yaml` beside it. The editor
reopens the first deformation and restores the others for selection. Exporting
again creates a new folder. Use `--regenerate` to write the bundle headlessly.

```bash
python3 boundary_deformation_workbench.py --deformed-map "$MAP"
python3 boundary_deformation_workbench.py --deformed-map "$MAP" \
  --regenerate "${MAP%/deformed_map.yaml}_reproduced"
```

`--open-session "$SESSION"` also works with a saved `session.yaml`. Original
source paths and hashes must still match. A standalone PNG/YAML cannot restore
editable A/B/P sections. Keep the bundle together for future integration work.

[Geometry and validation limits](../centerline_tools/README.md#18-ifac-boundary-deformation-contract).

## 12. Tempo Coffee experimental PF/PnC and low-speed comparison

### Goal and prerequisites

Repeat the established bounded closed loop: simulator → PF → one-shot initialization
→ current planning/control → final command → simulator, with passive recording and
offline analysis. **Executable, simulation-only experimental workflow.** The selected
`008_geometry` CSV is corridor-safe but exceeds the 1.082 1/m production curvature
limit (peak≈1.460). Two 30 s straight-start runs passed; the first-row start failed
with wrong PF heading/reverse recovery. No hardware qualification follows.

Prerequisites: the expected host checkout, existing running localization-ready
container, current installed dependencies, explicit local selection manifest and
an unused ROS domain. The runner starts all stack processes automatically; do not
start additional simulator/PF/PnC nodes in its domain.

### Host terminal: verify and enter the existing container

```bash
cd /home/mzhou/f1tenth_dev
git branch --show-current
git rev-parse HEAD
git status --short
git submodule status
./scripts/rr_container.sh status
if [ -z "$(git status --porcelain)" ]; then RR_SOURCE_STATE=clean; else RR_SOURCE_STATE=dirty; fi
docker exec -it \
  -e ROBORACER_MAIN_REV="$(git rev-parse HEAD)" \
  -e ROBORACER_PF_REV="$(git -C particle_filter rev-parse HEAD)" \
  -e ROBORACER_SOURCE_STATE="$RR_SOURCE_STATE" \
  f1tenth_gym_ros_rocker bash
```

Expected branch: `mingguang_localization_robustness_ai_workspace`; this procedure
was inspected at `050d9ab`. If checkout/container differs, understand that difference
before running. This command enters the existing container; it does not create or
replace it. A display is needed only for the RViz choice below.

### Simulation container: build, choose assets and verify selection

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-select f1tenth_gym_ros particle_filter centerline_tools path_following_v2 reactive_control_v2 drive_arbitration_v2 oudtra_driver_bringup
source install/local_setup.bash
SCENARIO_ID=tempo_coffee_scanned_20261002_00
SIM_CONFIG=/sim_ws/src/f1tenth_gym_ros/config/sim_tempo_coffee.yaml
MAP_YAML=/sim_ws/src/centerline_tools/tempo_coffee_scanned_20261002_00.yaml
LOCALIZE_CONFIG=/sim_ws/src/particle_filter/config/localize_sim.yaml
SPEED_PROFILE=/sim_ws/src/oudtra_driver_bringup/config/comparison_speed_limits.yaml
```

The current Tempo selection is version-controlled; use it directly:

```bash
SELECTED=/sim_ws/src/centerline_tools/tracks/tempo_coffee/selected_raceline.yaml
```

The runner verifies the manifest, experimental acknowledgment, geometry/evidence
hashes and explicit map identity before startup. No session discovery, prompt or
separate transfer is needed. CSV SHA is
`0aab3968b64537b608ff8821ff8b1bd28ec3253d3c12719d542ad3ae6a71e88e`.
A deliberately changed deployment selection is a Git change; use the same commit
on both platforms. Workbench experiments remain local until explicitly promoted.

The source simulator YAML selects the same Tempo YAML/PGM and straight-start pose
x=2.66927602204947, y=1.14374263398612, yaw=0.131970518672264 (CSV row 270 of the
above candidate). It must correspond to your intended geometry. Do not silently
reuse that pose for an unrelated CSV. PF receives the explicit map YAML through
`map_yaml`; its base config's legacy IFAC map name is not authoritative here.

### A2 — timed run, stop and offline analysis

```bash
RUN_DIR="/sim_ws/src/oudtra_driver_bringup/runs/tempo_coffee_experimental_pf_pnc_low_speed_$(date -u +%Y%m%dT%H%M%SZ)"
# RViz observation; remove --with-rviz for the maintained headless mode.
ros2 run oudtra_driver_bringup run_localization_smoke.py \
  --scenario-id "$SCENARIO_ID" --sim-config "$SIM_CONFIG" \
  --pf-map-yaml "$MAP_YAML" --localize-config "$LOCALIZE_CONFIG" \
  --selected-raceline "$SELECTED" --allow-experimental \
  --speed-profile "$SPEED_PROFILE" --with-rviz \
  --run-duration-sec 30 --ros-domain-id 95 \
  --record-dir "$RUN_DIR" --result-json /tmp/tempo_coffee_low_speed_smoke.json \
  --source-revision "$ROBORACER_MAIN_REV" --pf-revision "$ROBORACER_PF_REV" \
  --source-state "$ROBORACER_SOURCE_STATE"
# Check the smoke result before interpreting offline analysis.
cat "$RUN_DIR/smoke_result.json"
ros2 run oudtra_driver_bringup analyze_localization_run.py "$RUN_DIR"
```

**Expected output:** smoke exit 0, `result: PASS`, `recording_passed: true`, 30 s
motion, runtime Tempo map path and verified speed parameters, followed by analysis
PASS and generated scorecard. Smoke FAIL or nonzero exit means the bounded run
failed; retain its evidence. Analyzer PASS alone does not turn that failure into
a successful experiment. Success is short-run motion/recording evidence, not
accuracy acceptance, collision-free endurance, repeatability for every initial
pose or onboard readiness.

The opt-in profile sets shared nominal forward commands to 0.5–2.0 m/s and final
commands to ±2.0 m/s. Safety stops, slower caps and reverse remain possible;
measured speed is not forced into this range. No default PF/PnC/vehicle tuning is
changed. Profile and resolved integration overlay are copied into the run.

**Stop/cleanup:** the runner stops automatically after the interval and checks
stationary cleanup/owned-process exit. Ctrl-C requests the same cleanup but marks
an interrupted run incomplete/failed. Do not stop/remove the container. Closing
RViz is not the normal stop command. If cleanup fails, inspect the result and
`logs/` before another run; do not kill unrelated stacks.

### Optional monitoring terminal

From a second **host terminal**, enter the same container:

```bash
docker exec -it f1tenth_gym_ros_rocker bash
```

Inside that **monitoring container terminal**, while the runner is active:

```bash
source /opt/ros/foxy/setup.bash
source /sim_ws/install/local_setup.bash
export ROS_DOMAIN_ID=95
ros2 param get /map_server yaml_filename
timeout 5s ros2 topic echo /map nav_msgs/msg/OccupancyGrid --no-arr \
  --qos-reliability reliable --qos-durability transient_local
ros2 param get /raceline_publisher csv_path
ros2 param get /raceline_publisher direction
ros2 param get /path_generator command_speed_min_mps
ros2 param get /path_generator command_speed_max_mps
ros2 param get /path_following_v2 command_speed_max_mps
ros2 param get /lower_safety_controller absolute_speed_limit_mps
ros2 param get /lower_safety_controller enable_sim_reverse_swept_gate
ros2 param get /drive_arbitrator require_pf_health
ros2 topic info /pf/pose/odom
ros2 topic info /drive
```

The bounded map echo may finish with timeout exit 124 after displaying the latched
grid metadata; it is a passive observation, not a readiness delay.
PF loads `/map_server/map`; the planner consumes that server's `/map`. Confirm
Tempo map geometry and selected CSV, min/max 0.5/2.0, final cap 2.0, GT gate false
and health gate true. Graph presence alone does not prove fresh/accurate poses;
read the runner and recorded evidence. If changing the runner domain, change this
terminal's domain too.

### Troubleshooting and evidence to retain

| Symptom | Action / interpretation |
| --- | --- |
| Manifest missing or hash mismatch | Explicitly select a real session and run the resolver; no silent fallback or arbitrary copied CSV |
| Car stationary / smoke FAIL | Inspect `smoke_result.json`, PF and PnC logs; preserve the first failure, do not relax safety/PF gates |
| Wrong starting heading / reverse anomaly | First-row start is a known failed case; use the documented straight-start fixture only for this tested geometry |
| RViz graphics warning | Inspect simulator log; headless repeat is available. Rendering is not control/localization validation |
| Existing run directory | Choose a fresh descriptive directory; do not overwrite prior evidence |

Host run home: `/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/<run-id>/`.
Retain the whole directory: `rosbag/`, `metadata.yaml`, `smoke_result.json`, selected
manifest/validation copies, `config/`, `logs/`, `metrics.json`, `report.md`, `plots/`.
Open `report.md` in Markdown preview and `plots/trajectory_xy.png`,
`reference_trajectory.png`, `position_error.png`, `smoothness_oscillations.png`.
The locally preserved headless and RViz examples are named
`tempo_coffee_experimental_pf_pnc_straight_start_0p5_to_2mps_20261011` and
`tempo_coffee_experimental_pf_pnc_rviz_repeat_0p5_to_2mps_20261011`; these are discovery
names, not guaranteed downloadable assets. The failed first-start run remains
separate and retains its original simulator config.

Changing map/image, CSV/direction, vehicle profile, start pose/offsets, PF/PnC config,
speed limits, duration or analysis definitions changes the comparison context.
Retain exact hashes and describe differences; do not infer comparability from run
names. For the onboard qualification/recording gate use [section 5](#5-onboard-stack-and-passive-measurement),
then follow [section 10](#10-compare-two-analyzed-runs). The onboard launch now requires
explicit map selection; actual stationary/deployment and physical driving checks
remain human-executed. The experimental reference is not production-validated.

## 13. A1 — interactive Tempo simulation in three terminals

### Goal and preconditions

Run Tempo persistently for RViz observation: **simulator → PF → PnC**. Paste each
terminal block in order; initialize PF in RViz before starting Terminal 3.
**No prompts, copied overlay paths, fixed duration or automatic recording.**
This procedure explicitly uses experimental `008_geometry`; it is not a
production-validated raceline. Do not run A1 and A2 together in one ROS domain.

**Build once, or after source changes:** enter the existing container from a
**dev-host shell**:

```bash
docker exec -it f1tenth_gym_ros_rocker bash
```

Then build in that **container shell** (wait for completion before starting T1–T3):

```bash
source /opt/ros/foxy/setup.bash
cd /sim_ws
colcon build --packages-select f1tenth_gym_ros particle_filter centerline_tools path_following_v2 reactive_control_v2 drive_arbitration_v2 oudtra_driver_bringup
```

Open three **dev-host terminals**, enter the same existing container in each:

```bash
docker exec -it f1tenth_gym_ros_rocker bash
```

The following blocks run **inside the container**, all on domain 95. Source changes
must be built first; daily starts need only the source/launch commands below.

### A1 Terminal 1 — persistent Tempo simulator and RViz

```bash
source /opt/ros/foxy/setup.bash
source /sim_ws/install/local_setup.bash
export ROS_DOMAIN_ID=95
ros2 launch f1tenth_gym_ros gym_bridge_slam_launch.py \
  config_file:=/sim_ws/src/f1tenth_gym_ros/config/sim_tempo_coffee.yaml \
  use_rviz:=true
```

Starts one car, scan/raw odometry, robot transforms and RViz. Map and localized
map→vehicle TF appear after Terminal 2 starts and PF initializes. Their initial
absence is expected. Keep the simulator running.

### A1 Terminal 2 — PF with the explicit Tempo map

```bash
source /opt/ros/foxy/setup.bash
source /sim_ws/install/local_setup.bash
export ROS_DOMAIN_ID=95
ros2 launch particle_filter localize_sim_launch.py \
  localize_config:=/sim_ws/src/particle_filter/config/localize_sim.yaml \
  map_yaml:=/sim_ws/src/centerline_tools/tempo_coffee_scanned_20261002_00.yaml \
  parameter_overlay:=/sim_ws/src/oudtra_driver_bringup/config/localization_eval_sim.yaml
```

In RViz, use **2D Pose Estimate** once at the actual stationary start:
**x=2.669 m, y=1.144 m, heading=0.132 rad (7.56° from +X)**. Wait for the localized
scan/vehicle transform and usable PF health before starting PnC. Terminal 2 keeps
running; no generated path needs to be copied anywhere.

PF uses the existing integration config directly. Speed settings belong to PnC,
so PF does not need a merged speed overlay. No simulator truth is continuously
injected into PF. RViz is an observation aid, not proof of localization accuracy.

### A1 Terminal 3 — persistent full PnC with the selected experimental raceline

```bash
source /opt/ros/foxy/setup.bash
source /sim_ws/install/local_setup.bash
export ROS_DOMAIN_ID=95
ros2 launch oudtra_driver_bringup full_stack_localization_sim_launch.py \
  track:=tempo_coffee allow_experimental:=true
```

`track:=tempo_coffee` explicitly selects the installed, tracked manifest. It resolves
the same CSV/direction/map as onboard; missing/changed evidence fails before PnC
starts, without a fallback. No timestamped session path is needed. Advanced use
can still provide `selected_raceline:=<absolute-manifest>` with explicit `map_yaml`
instead of `track`; supplying both selection mechanisms is rejected.

The launch verifies the manifest/hashes, prints the exact candidate/CSV/direction,
and starts **only PnC**, using existing shared launches. It internally applies the
same localization integration and comparison-speed merge as A2. No operator-managed
overlay is needed. Default ordinary forward demand is **0.5–2.0 m/s**, with a final
**2.0 m/s absolute command cap**; safety stops, slower caps and reverse remain
possible. PF health is required; simulator-GT reverse recovery is disabled.
Experimental selection acknowledges failed production validation; it disables no
safety gate and does not qualify the raceline for production.

### A1 verification and troubleshooting

The startup banner identifies candidate `008_geometry`, status `EXPERIMENTAL`,
direction `csv`, active CSV and speed profile. Expected CSV SHA is
`0aab3968b64537b608ff8821ff8b1bd28ec3253d3c12719d542ad3ae6a71e88e`.
PnC runs until Ctrl-C. Stopped/reactive operation must be interpreted from status
messages; do not bypass a stop merely to obtain motion.

If PF is not initialized or the vehicle remains stopped, use an optional fourth
**sourced container shell**:

```bash
source /opt/ros/foxy/setup.bash
source /sim_ws/install/local_setup.bash
export ROS_DOMAIN_ID=95
ros2 param get /map_server yaml_filename
timeout 3s ros2 topic echo /pf/health
timeout 3s ros2 topic echo /pf/pose/odom --no-arr
timeout 3s ros2 run tf2_ros tf2_echo map ego_racecar/base_link
```

Bounded observations normally end with timeout exit 124. Check fresh usable health,
finite map-frame pose and the expected heading. The prior first-row start failed
despite initial usable health, so health alone does not establish correctness.
See [A2 monitoring](#optional-monitoring-terminal) for active-reference, speed,
GT-gate and arbitration checks.

If RViz reports an `indexed_8bit_image` GLSL/sampler error, distinguish that map
rendering issue from ROS map/PF message flow. It occurred in container validation
while closed-loop motion still worked; map appearance and the manual pose-click
experience require your visual check. Graphics configuration is unchanged here.

For repeatable initialization **instead of the RViz click**, publish once from
that fourth shell **before PnC starts and only at this configured stationary start**:

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {position: {x: 2.66927602204947, y: 1.14374263398612}, orientation: {z: 0.065937386, w: 0.997823765}}}}'
```

This simulation-only command must be updated if the configured start changes.
Do not use it on the physical car or repeatedly reset localization while driving.

### A1 stop and cleanup

While the simulator still runs, Ctrl-C **Terminal 3** first. From that now-free
sourced terminal, command simulator stop and confirm stationary raw odometry:

```bash
ros2 topic pub --once /drive ackermann_msgs/msg/AckermannDriveStamped \
  '{drive: {speed: 0.0, steering_angle: 0.0}}'
timeout 3s ros2 topic echo /ego_racecar/odom --no-arr
```

Then Ctrl-C **Terminal 2**, then **Terminal 1**. Do not stop/remove the container.
This is a simulator procedure, not an onboard stop procedure. If stationary cleanup
cannot be established, stop the simulator and retain diagnostics before restarting.
The wrapper removes its internal temporary YAML/provenance on normal shutdown.
A1 provides no automatic readiness, domain-exclusivity checks, motion watchdog or
owned process cleanup for the other terminals; the operator controls their lifecycle.

### A1 data outputs and optional diagnostic recording

**No run dataset/report is recorded automatically.** Console output identifies the
active assets. For reproducible scorecards/comparison, use **A2 timed recording**.

Optional **raw diagnostic** recording in a fourth sourced container shell:

```bash
export ROS_DOMAIN_ID=95
RAW_DIR="/sim_ws/src/oudtra_driver_bringup/runs/tempo_manual_raw_$(date -u +%Y%m%dT%H%M%SZ)"
ros2 bag record -o "$RAW_DIR" /scan /ego_racecar/odom /pf/pose/odom /pf/health \
  /tf /simulator/agent_status /drive /reactive_control_v2/lower_safety_status /drive_arbitration_v2/status
```

Ctrl-C the recorder to finalize. The bag is host-visible under
`/home/mzhou/f1tenth_dev/oudtra_driver_bringup/runs/`. Retain the exact manifest,
source/config revisions, initialization and interval notes with it. This raw bag
omits the latched reference/standard metadata and evaluation interval, so it is
**not a shared-analyzer run contract**; do not fabricate benchmark metadata for it.
