# Technical reference

The details behind the [README](../README.md): how the tracks were built, how the robot senses and localises, what the dataset contains, how the learning stack and the expert controller work, the ROS interface, and the failure modes met along the way. Commands are run from the repository root.

**Contents:** [Tracks and the 2× scale](#tracks-and-the-2-scale) · [Sensing and localization](#sensing-and-localization) · [Imitation dataset](#imitation-dataset) · [Imitation learning](#imitation-learning) · [How the controller works](#how-the-controller-works) · [ROS interface](#ros-interface) · [Benchmarking](#benchmarking) · [Known limitations](#known-limitations) · [Troubleshooting](#troubleshooting)

---

## Tracks and the 2× scale

Eight circuits from [f1tenth_racetracks](https://github.com/f1tenth/f1tenth_racetracks), all used at **2× scale**. Adding another takes two commands plus a params file:

```bash
python3 src/scale_track.py <Track> 2.0
python3 src/my_convert_track.py src/race_tracks/<Track>/<Track>_map.png \
    src/race_tracks/<Track>/<Track>_map_2x.yaml \
    -o src/hunter_gazebo/worlds/<Track>.sdf --smoothness 0.0003 --thickness 0.06
```

Then copy an existing `src/hunter_benchmark/config/<track>_defaults.yaml` to the new track's name, and rebuild.

The map PNG is never modified — scaling is expressed as a larger `resolution` in the map YAML, with `origin` scaled to match. Lengths (x, y, arc length, track widths) scale by the factor, curvature scales inversely, angles are untouched.

**Why scale at all?** F1TENTH circuits are drawn for ~0.3 m-long 1/10-scale cars, while the Hunter V2 is 0.98 m long with a **1.31 m minimum turning radius**. Two independent reasons:

- *Kinematic* — corners tighter than 1.31 m are undrivable at any speed.
- *Margin* — wheel odometry drifts without bound, so the corridor must absorb pose error the controller cannot see.

The 2× factor is also what makes the tracks *proportionally* like F1 for this car: a Hunter lap of Nuerburgring 2× is 910 car-lengths, an F1 lap of the real circuit is 1,029.

| Track | Length | R_min (smoothed) | Wall clearance | Margin | Speed limit binds | Min speed |
|---|---:|---:|---:|---:|---:|---:|
| Shanghai | 995 m | **1.44 m** | 2.22 m | 1.84 m | **22.6 %** | 0.63 m/s |
| Nuerburgring | 892 m | 2.74 m | 2.08 m | 1.71 m | 21.9 % | 1.00 m/s |
| SaoPaulo | 689 m | 3.17 m | 2.11 m | 1.73 m | 21.3 % | 1.09 m/s |
| Silverstone | 916 m | 2.61 m | 1.85 m | 1.48 m | 21.0 % | 0.96 m/s |
| Montreal | 570 m | 2.20 m | 1.03 m | **0.66 m** | 18.6 % | 0.87 m/s |
| Melbourne | 949 m | 2.51 m | 2.10 m | 1.73 m | 12.4 % | 0.94 m/s |
| Monza | 892 m | 2.21 m | 1.75 m | 1.37 m | 10.8 % | 0.87 m/s |
| IMS | 586 m | 28.07 m | 1.87 m | 1.50 m | **0 %** | 2.70 m/s |

"Speed limit binds" is the fraction of the lap where the curvature-limited profile `v = sqrt(a_lat / κ)` drops below `max_speed_mps` — computed from the reference CSV alone, no simulator needed. All eight clear the 1.31 m kinematic gate. Two deserve care: **Montreal's** margin is under half the others (narrow corridor); **Shanghai's** 1.44 m minimum radius is only 10 % above the physical limit — it is where every round-1 DAgger crash happened.

The binding column is the reason there are eight tracks and not two. On **IMS** the profile never engages: commanded speed is a flat 2.7 m/s for the whole lap, so a dataset collected there has *zero* speed variance and would train a policy that only ever outputs one number while showing excellent loss. IMS is kept in the collection but capped at one lap per speed — it teaches "open geometry = full speed" and nothing else. The other seven force real slowdowns.

Split: five tracks train, **three are fully held out** (never seen in training), plus two held-out laps per training track for early stopping. Held-out laps measure memorisation; held-out tracks measure generalisation.

| File | Role |
|---|---|
| `src/race_tracks/<Track>/<Track>_centerline.csv`, `_raceline.csv` | Upstream F1TENTH data, unmodified (Montreal and Shanghai ship no raceline) |
| `src/race_tracks/<Track>/<Track>_centerline_2x.csv` | **The reference line actually driven** |
| `src/race_tracks/<Track>/<Track>_map_2x.yaml` | Scaled map metadata used to build the world |

The **centerline** is the reference, not the raceline: the F1TENTH raceline hugs the walls by design, which a 0.745 m-wide robot cannot follow at any scale.

> The launch **aborts** if `track_file` and the world SDF were generated at different scales — a mismatch otherwise looks exactly like a controller bug, with the robot tracking its wrongly-scaled path perfectly while drifting into a wall.

---

## Sensing and localization

| Sensor | Spec | Topic |
|---|---|---|
| 2D LiDAR | 270° FOV, **1080 beams**, 30 m, 20 Hz, 0.01 m noise | `/scan` |
| IMU | 100 Hz, with bias | `/imu` |
| Contact sensor | chassis only | `/bumper_contacts` |

The LiDAR geometry (270°/1080/30 m) was originally chosen to match **f1tenth_gym** so a gym-trained policy would transfer without reshaping. Nothing is trained in gym any more, but the 1080-beam sensor stays as-is, and the **dataset observation is 720 beams**: every third raw beam (`i % 3 == 1`) is dropped, no interpolation. The sensor keeps full resolution in the bag; the 720 is a documented, reversible choice in `dataset_spec.py`.

The IMU feeds only the EKFs, and only its yaw rate: Gazebo derives IMU *orientation* from ground truth, so fusing it would smuggle the true pose back into the estimate. The learned policies use `/scan` alone.

Frame ownership — the part that fails silently when wrong:

```
map --(AMCL)--> odom --(local EKF)--> base_link --(URDF)--> laser
```

The **local EKF** fuses wheel odometry + IMU into a continuous `odom→base_link` at 50 Hz — no jumps, which is what a controller needs. The **global EKF** consumes the localizer's absolute pose (`/amcl_pose`) and publishes the smoothed `/odometry/filtered_map`; it deliberately does **not** publish TF — exactly one publisher per transform edge.

**AMCL localizes against the track's own occupancy grid** (`src/race_tracks/<Track>/<Track>_map_2x.yaml`) — the same file `my_convert_track.py` consumed to build the Gazebo world, so the `map` frame coincides with the world frame by construction and no mapping run is needed. Measured true tracking error with AMCL on Monza: ~3 mm.

```bash
ros2 launch hunter_benchmark benchmark.launch.py slam_mode:=localization pose_source:=slam_ekf \
    world:=Monza.sdf track_file:=src/race_tracks/Monza/Monza_centerline_2x.csv \
    params_file:=monza_defaults.yaml track_name:=Monza
```

`slam_toolbox` mapping still works (`slam_mode:=mapping`) and produces a pose graph; its *localization* mode does not — see [Known limitations](#known-limitations). Pose graphs are **not in git** (over 100 MB, regenerable).

### Pose source A/B switch

`pose_source` swaps what the tracker believes, with no code change — the tracker consumes `nav_msgs/Odometry` and never looks up TF:

| `pose_source` | Topic | Use |
|---|---|---|
| `ground_truth` | `/ground_truth/odometry` | Expert driving, benchmark reference |
| `slam_ekf` | `/odometry/filtered_map` | Deployable stack (AMCL → global EKF) |
| `wheel_odom` | `/ackermann_like_controller/odometry` | Raw wheel odometry, drifts |

The ground-truth pose comes from Gazebo's `OdometryPublisher` system (declared in `hunter_description/description/sensors.xacro`), bridged from `/model/hunter/odometry` to `/ground_truth/odometry`.

---

## Imitation dataset

Expert = `pid_tracker` on `/ground_truth/odometry`. Student input = `/scan` only. The dataset is D4RL-shaped HDF5 (`observations / actions / rewards / terminals / timeouts / infos/*`) so any standard imitation loader reads it. `rewards` exist for format compatibility and are all zero — this is imitation, not RL.

Three schema decisions are fixed and expensive to reverse once data exists, so they live in one file with **zero ROS imports** — `hunter_dataset/dataset_spec.py` — and a test enforces that with an AST scan plus a bare-interpreter import:

| Decision | Value | Why |
|---|---|---|
| Observation | 1080 → **720** beams by dropping `i % 3 == 1`; inf/NaN → 30.0, then clip to [0.15, 30.0]; float32 | Selection, not interpolation — every beam is a real measurement. Sanitise **before** clip: `np.clip` propagates NaN |
| Rate | **20 Hz** (the scan rate), expert command paired nearest-in-time within **15 ms** | The student runs at scan rate; the 50 Hz controller is oversampled relative to it. Rows outside 15 ms are rejected and counted, never interpolated |
| Units | physical, **never normalised** — steering rad, speed m/s, ranges m | Normalisation stats belong in the checkpoint, not the data |

`actions` are `[steering_rad, speed_mps]`. `infos/` carries `timestamp_ns`, `gt_pose`, `lateral_error_m`, `progress_s_m`, `lap_index`, `episode_id`, `prev_action`, `dagger_beta`, `action_source` (0 = expert, 1 = expert relabel of a student state), and in DAgger runs `executed_action` (what the student actually commanded). `terminals` come from `episode_monitor`, which fires on chassis contact **or** any scan beam under `scan_contact_m = 0.4 m` (4.4× below the free-driving minimum of 1.77 m) and stamps the event with the scan's own `header.stamp` so the converter joins it by **exact** match — a miss raises.

```bash
# Record: wraps benchmark.launch.py with the sensor bridges, episode_monitor, the
# contact throttle and the bag. Writes run_manifest.yaml BEFORE driving.
ros2 launch hunter_dataset record_expert.launch.py \
    track_name:=Nuerburgring track_file:=src/race_tracks/Nuerburgring/Nuerburgring_centerline_2x.csv \
    params_file:=nuerburgring_defaults.yaml world:=Nuerburgring.sdf \
    max_speed_mps:=2.7 run_id:=001 output_dir:=datasets/raw

# Convert: read → join (searchsorted, reports Δt median/p95/max and rejects) → write
ros2 run hunter_dataset convert_dataset datasets/raw/Nuerburgring_2.7ms_001/bag out.hdf5 \
    --manifest datasets/raw/Nuerburgring_2.7ms_001/run_manifest.yaml

# Inspect: PASS/FAIL per check, nonzero exit on any FAIL. Needs no ROS.
ros2 run hunter_dataset inspect_dataset out.hdf5
```

The inspector is deliberately loud: it prints per-action-dimension min/max/std/unique and puts a banner on any near-constant column, because a speed column that never varies trains fine and drives badly (`--expect-constant speed_mps` downgrades that to a warning for IMS). Bags keep all 1080 beams and all topics, so everything downstream of the bag is a converter re-run; only `max_speed_mps`, `scan_contact_m`, the contact-sensor placement and the track scale require re-driving.

**Collection** is one command per pass, resumable, and owns its processes by PID:

```bash
ros2 run hunter_dataset collect_dataset --plan src/hunter_dataset/config/collection_plan.yaml --pass p1
```

`collection_plan.yaml` holds the split (5 train / 3 held out), the three speeds (1.5 / 2.1 / 2.7 m/s), and the passes — each starts at a different point of the lap, because a deterministic expert's repeated laps differ only in where the standing start lands. Every run gets `run_manifest.yaml`, `effective_params.yaml` (the file the launch actually loaded, with `max_speed_mps` applied), the bag (Zstd, ~46 MB/lap), `dataset.hdf5`, `inspect.txt` and `collection_report.json`. The runner refuses to start unless `ros2 node list` and the gz daemon are empty, and asserts the same after every run.

> **Clocks.** Every node in the collection graph runs on `/clock` (`use_sim_time`). The gate lap caught the tracker on wall time: 77,349 diagnostics in 455 s of sim = 170 Hz instead of 50, and not one scan within 15 ms of a command. Beyond breaking the join, a wall timer scales the PID's effective I and D gains by 1/RTF — the expert's behaviour depended on host load. `pid_tracker` now uses `create_timer` on the node clock.

---

## Imitation learning

**Seven policies:** {BC data, DAgger data} × {MLP, frame-stacked MLP (K=3), discretised}, plus the DAgger MLP retrained on a 50/50 rebalanced mix. Each is trained with 3 seeds and compared closed-loop in Gazebo on the three held-out tracks, with the PID as the reference row. Validation loss is reported beside that table, never used to select — and the two rankings disagree, which is the project's main finding (see the [README results](../README.md#results)).

| piece | where | what |
|---|---|---|
| `policy_tracker` | `hunter_control/scripts` | The student. Subscribes to `/scan` and **nothing else**; runs a `hunter_il` checkpoint at scan rate (median 1.7 ms per scan on CPU, p99 typically under 4 ms and at most 13 ms across the evaluation, against a 50 ms budget); publishes the same command and diagnostics as `pid_tracker`, with every pose-derived field NaN. `controller:=policy policy_checkpoint:=<ckpt>` |
| `pid_shadow` | `hunter_control` | The DAgger labeller: the same `PidCore` law and params as `pid_tracker`, on ground truth, publishing `/expert/relabel` only. It has **no command publisher member** — a shadow that steers the robot is not a state the type can express |
| `dagger_runner` | `hunter_dataset` | Iteration *i*: train on everything so far, roll the student out on the training tracks with β = 0 while the shadow labels, respawn 10 m back after a crash (approach kept), convert. Aborts if the student exceeds its speed cap. `action_source = 1`, `dagger_beta = 0` in the file |
| `il_train_all` | `hunter_il` | All architectures × seeds in one command; `bc_*` checkpoints see only the expert `_p*` runs, `dagger_*` see everything |
| `il_diagnostics` | `hunter_il` | Before training: information asymmetry (PCA→32, k-NN 20, median local/global action std; < 0.2 healthy, > 0.4 problem, coloured onto the track), speed histogram per cap, lateral-offset coverage BC vs DAgger |
| `evaluate_policies` | `hunter_dataset` | `pid` plus any checkpoints × held-out tracks, ground-truth referenced: crash / laps / RMS with mean ± std over seeds |

**Networks** (`hunter_il/models.py`): one trunk of 256 → 128 → 64 ReLU units. The MLP takes the current scan plus the speed cap (721 inputs, ~226 k parameters) and regresses `[steering, speed]`; the stacked variant takes the last 3 scans; the discretised variant has two softmax heads over 21 steering and 21 speed bins. The speed cap is an input because the information-asymmetry diagnostic showed speed is determined by the scan *within* one cap but not across caps (0.74–1.02): the same straight is driven at 1.5, 2.1 and 2.7 m/s. Normalisation lives inside the model, so the node feeds raw metres and receives physical units.

Frame stacking never crosses an episode boundary: stacks are gathered through an explicit `[N, K]` index table clamped to each row's episode start (first scan repeated), and a test asserts it. Discretisation uses 21 bins per action whose edges blend quantile and uniform spacing with a minimum width (pure quantile spacing collapsed on this peaked distribution, to a 9,931× width ratio); the edges and bin centres live **in the checkpoint**.

The full command sequence — collection, diagnostics, training, DAgger, evaluation — is in the README's [training and evaluation pipeline](../README.md#training-and-evaluation-pipeline).

---

## How the controller works

**Principle: feed forward whatever the reference geometry already tells you; let the PID correct only the residual error.**

Steering combines a cross-track PID with two feedforward terms:

```
steering = clamp( PID(−lateral_error)
                  − heading_gain · heading_error        ← Stanley-style heading term
                  + atan(wheelbase · curvature),        ← geometric corner anticipation
                  ±max_steering )
```

Heading error is a proportional feedforward rather than a second PID: on a curving path the heading error is a persistent geometric fact, not a disturbance, so an integral term on it would wind up and overshoot on corner exit.

Speed feeds forward the profile speed with a PID trim. The profile comes from curvature, `v = sqrt(a_lat_limit / |κ|)`, clamped; the target is the lower of the profile at the current point and at the braking lookahead.

Two **separate** lookaheads matter, because they need opposite lead distances:

- `curvature_preview_m` (0.3 m) — steering feedforward, must be **short**; it should describe the curve the front wheels are entering *now*. A long one made the robot steer for corners it had not reached: >1.5 m of drift on Silverstone's long sweepers.
- `speed_preview_m` (2.5 m) — corner braking, must be **long** enough to shed speed before the corner (2.7 → 0.94 m/s at ~1.5 m/s² needs 2.1 m).

### Key parameters (`src/hunter_benchmark/config/<track>_defaults.yaml`)

The gains are identical on all eight tracks, so cross-track comparisons stay meaningful. They started from physically motivated values (steering P of order 1/wheelbase) and were tuned by hand in simulation.

```yaml
trajectory_server:
  max_speed_mps: 2.7             # straights
  lateral_accel_limit_mps2: 0.4  # sets corner speed via v = sqrt(a_lat/κ)
  centerline_smoothing_m: 2.8    # rounds corners within the vehicle's steering limit

pid_tracker:
  wheelbase_m: 0.65
  max_steering_rad: 0.461        # ⇒ 1.31 m minimum turning radius
  heading_feedforward_gain: 1.0
  curvature_preview_m: 0.3       # steering feedforward (short)
  speed_preview_m: 2.5           # corner braking (long)
  steering_pid: {p: 1.3, i: 0.04, d: 0.25}   # back-calculation anti-windup
  speed_pid:    {p: 0.5, i: 0.3,  d: 0.0}
```

Gains are live-tunable: `ros2 param set /pid_tracker steering_pid.p 1.5`.

With these settings the expert tracks the line to 15–25 mm RMS on the held-out circuits (median 3 mm across the recorded expert data).

> **Speed vs. real hardware.** The stock Hunter 2.0 is rated 6 km/h (1.67 m/s); AgileX rates the upgraded drivetrain at 10 km/h (2.78 m/s). The URDF's traction joint limit (17 rad/s × 0.165 m wheel = 2.81 m/s) reflects the upgraded figure. Results above ~1.67 m/s assume the upgraded drivetrain.

---

## ROS interface

| Topic | Type | Direction |
|---|---|---|
| `/trajectory/reference` | `hunter_msgs/Trajectory` | trajectory_server → tracker (latched) |
| `/trajectory/path_viz` | `nav_msgs/Path` | RViz visualisation (latched) |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR, 270°/1080 beams @ 20 Hz |
| `/imu` | `sensor_msgs/Imu` | IMU @ 100 Hz |
| `/ackermann_like_controller/odometry` | `nav_msgs/Odometry` | raw wheel odometry (drifts) |
| `/odometry/filtered` | `nav_msgs/Odometry` | local EKF, continuous, 50 Hz |
| `/odometry/filtered_map` | `nav_msgs/Odometry` | global EKF, map frame |
| `/ground_truth/odometry` | `nav_msgs/Odometry` | Gazebo truth — sim only, never on hardware |
| `/ackermann_like_controller/reference` | `geometry_msgs/TwistStamped` | tracker → robot |
| `/tracking/diagnostics` | `hunter_msgs/TrackingDiagnostics` | tracker → metrics, dataset |
| `/bumper_contacts` | `ros_gz_interfaces/Contacts` | chassis contact sensor (physics rate while touching) |
| `/bumper_contacts_bagged` | `ros_gz_interfaces/Contacts` | same, throttled 16:1 downstream of the bridge — the bagged copy |
| `/episode/event` | `hunter_msgs/EpisodeEvent` | `episode_monitor` → dataset; one per scan, stamped with the scan's stamp |
| `/episode/reset` | `std_srvs/Trigger` (service) | re-arm the latched terminal after a respawn |
| `/expert/relabel` | `hunter_msgs/TrackingDiagnostics` | `pid_shadow` → dataset: what the expert would have done in the student's state (DAgger) |
| `/policy_tracker/reset_stack` | `std_srvs/Trigger` (service) | clear the student's K-frame history after a respawn |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | AMCL → global EKF |

Two non-obvious details:

- `enable_odom_tf: false` on the wheel controller — the **local EKF** owns `odom→base_link`. Trackers consume `Odometry` directly and never look up TF, which is what makes the `pose_source` A/B a pure remap.
- Commands carry a **zero timestamp**, so the controller's 0.5 s `reference_timeout` is judged against its own clock rather than ROS↔Gazebo sync jitter. That timeout is also the de facto e-stop; there is no dedicated emergency-stop topic.

---

## Benchmarking

`metrics_logger` records to an mcap rosbag and writes `summary.csv` with frozen columns: mean/RMS/max lateral and heading error, laps completed, distance travelled, steering-command variance and reversal rate, speed error.

`summarize_run.py` recomputes the identical statistics offline from a recorded bag via a shared stats module, so later phases can reuse the pipeline without a live ROS graph.

Because `pose_source` also selects what the tracker believes, `summary.csv` reports **both** the estimator's own error and the true error against ground truth. That distinction is not cosmetic: in one run the controller reported 0.2 mm RMS while sitting 0.57 m off the line.

```bash
ros2 run hunter_benchmark summarize_run.py src/hunter_benchmark/results/<run>/bag
```

---

## Known limitations

**Wheel odometry drifts, and the controller cannot see it.** Dead-reckoned encoders accumulate slip every corner with no correction. Measured against ground truth at 2.7 m/s, the robot reached **2.29 m** of physical deviation while its own diagnostics reported **0.001 m** median lateral error. The controller is accurate; its idea of where it is, is not.

This is why `metrics_logger` reports true error separately, and why the expert drives on ground truth.

**`slam_toolbox` localization mode is broken and superseded by AMCL.** Mapping works. Localization mode loads the graph, activates, and receives scans — but never publishes `/slam_toolbox/pose` or `map→odom`, so the global EKF silently degrades to IMU-aided dead reckoning. Three configuration traps were found and fixed on the way (it is a lifecycle node; `transform_publish_period: 0` also silences the pose; only `localization_slam_toolbox_node` publishes a pose at all), and it still publishes nothing. Untried: seeding `/initialpose`, or `map_and_localization_slam_toolbox_node`. AMCL against the track's occupancy grid replaced it (`localization_backend:=amcl` is the default). Not on the critical path either way: the expert drives on ground truth and the student observes `/scan` only, so no pose estimate is needed at deployment.

**The contact sensor is chassis-only and misses wheel-first crashes.** It watches `base_link`'s lumped collision; at full steering lock the wheels reach the wall first, and `contact_count` stayed 0 in every realistic crash tested while the robot was pinned. The scan-proximity trigger (`scan_contact_m = 0.4`) is the one that actually fires in practice. Per-wheel contact sensors are a follow-up; adding them changes what `trigger` means across datasets, so it should happen between collections, not during one.

**Gazebo contact sensors ignore `<update_rate>`** and publish at physics rate while touching (326 Hz measured). The bagged copy is throttled 16:1 downstream of the bridge; the live copy is not.

**Simulation only.** The learned policies have not been run on the real robot. The laser has a noise model but is still idealised.

**Everything silently-failing found so far shares one signature** — every node reports healthy while the answer is wrong. Validate against Gazebo ground truth or the GUI, never from diagnostics alone.

---

## Troubleshooting

The README lists the common cases; this is the full table.

| Symptom | Cause and fix |
|---|---|
| Robot drives into a wall and stops with wheels still turning | Usually a **duplicate tracker**. Check `ros2 node list \| grep pid_tracker`; if it appears more than once, a previous run survived and both are publishing commands at 50 Hz. `pkill -9 -x pid_tracker; pkill -9 -x trajectory_server` (`-x`, not `-f`: `-f` matches the shell that invoked it) |
| Launch aborts with `TRACK / WORLD SCALE MISMATCH` | `track_file` and the world SDF were built at different scales — use the `_2x` CSV, or regenerate the world |
| `ros_gz_sim create` hangs on "Requesting list of world names" | `GZ_IP=127.0.0.1` not set; gz-transport bound to a non-loopback interface |
| Gazebo GUI doesn't appear | `xhost +local:docker` on the host |
| Gazebo crashes at startup | Set `LIBGL_ALWAYS_SOFTWARE=1`, or strip Snap/GTK env vars if launching from VS Code |
| `CMakeCache.txt` path mismatch | Mixed Docker and host builds — delete `build/`, `install/`, `log/` and rebuild |
| Controller stops after 0.5 s | Nothing is publishing to `/ackermann_like_controller/reference` (`reference_timeout`) |
| `PermissionError` writing `summary.csv` or a run directory | Files are root-owned from a container run (the container runs as root). Without sudo: `docker run --rm --entrypoint chown -v "$PWD:/w" hunter_robot:jazzy -R "$(id -u):$(id -g)" /w/results /w/src /w/datasets` |
| Branch switch blocked by untracked `summary.csv` | Same root-ownership problem; fix as above |
| `slam_toolbox` runs but publishes nothing | It is a **lifecycle** node — it must be CONFIGUREd then ACTIVATEd. A `/slam_toolbox/transition_event` topic with 0 publishers elsewhere is the tell |
| Push rejected, `GH001: Large files detected` | A pose graph or a bag got committed. Both are gitignored and regenerable |
| `convert_dataset`: "0 of N scans found an expert command within 15 ms" | The streams are on different clocks. Check `ros2 topic echo /tracking/diagnostics --field header.stamp.sec` against `/clock` — a 10-digit stamp is wall time; the node is missing `use_sim_time` |
| Two robots in the world, `hunter` and `hunter_0` | A stale model survived in the gz daemon and `-allow_renaming true` hid the collision. `gz topic -l \| grep model/hunter` before spawning; test launches use `-allow_renaming false` so this aborts instead |
| Spawner hangs on "Waiting messages on topic [robot_description]" | `robot_state_publisher` published nothing — usually a xacro parse failure with no error, e.g. `--` inside an XML comment |
| Sensor accepted, appears in the model, never publishes | The world SDF lacks the plugin (`Sensors`, `Imu`, `Contact`). Gazebo loads defaults only when *no* plugin is declared; `my_convert_track.py` is the single place they are all listed |
| `ros2 topic hz` reads 6 Hz on a 20 Hz sensor | It measures wall clock. Multiply by the real-time factor |
| `ros2 node list` shows `/metrics_logger` two or three times | Python nodes have `comm` = `python3`, so a name-based `kill` loop never touches them and a `ros2 launch` left behind keeps them alive across runs. Terminate the **launch process by PID** with SIGINT so it brings its children down; check `ros2 node list` is empty before the next run |
| `watch_policy.sh`: `ModuleNotFoundError: torch` on the host | Install PyTorch for the system Python (`/usr/bin/python3`), or run the script in Docker |
