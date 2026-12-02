# Phases 6–8 explained

**Hunter V2 · ROS 2 Jazzy · Gazebo Harmonic**
The experiment is complete. This is the technical reference. For the same material
in plain language, with no machine-learning background assumed, see
[`phases_6_8_simple.md`](phases_6_8_simple.md).
For the whole project as a standalone report — problem, method, results,
limitations — see [`PROJECT_REPORT.md`](PROJECT_REPORT.md).

Written to be readable without the surrounding conversation: what these phases are, why each decision was made, and what was
actually measured.

---

## 1. The one-paragraph version

A PID controller drives the Hunter around eight racetracks using **ground-truth
pose** — information a real robot does not have. Every 50 ms it records what it
saw on the LiDAR and what it did. A neural network is then trained to reproduce
those commands **from the LiDAR alone**. The question the project answers is:
how close can a scan-only policy get to a controller that cheats, and which
combination of training data and network architecture gets closest? That is
**privileged expert distillation** (Chen et al., *Learning by Cheating*,
CoRL 2019). Phase 6 builds the dataset; Phases 7–8 train and evaluate the
policies.

---

## 2. Why this is set up the way it is

### 2.1 The expert cheats on purpose

The PID drives on `/ground_truth/odometry` — Gazebo's exact world pose. It is
a *teacher*, not a deployable controller. Letting it cheat makes it an almost
perfect demonstrator (15–25 mm RMS tracking error on the held-out tracks), and a good teacher is
what imitation learning needs. The student never sees pose: `policy_tracker`
subscribes to `/scan` and nothing else, which is enforced by the node's
*subscription list*, not by masking a tensor.

### 2.2 Phase 4 was dropped, and that has a consequence

Phase 4 would have added Pure Pursuit, Stanley, LQR and MPC. It is gone: the
PID is now the **permanent expert**. This means the PID's tracking quality is
no longer just a benchmark row — it is a property of the dataset. Every label
the student learns is a PID output, so a flaw in the PID becomes a flaw in
every policy. This is why so much attention went into the expert being
correct (see §5.1, the clock bug).

### 2.3 Phases 7–8 are imitation, not reinforcement learning

Originally these were offline RL. They are now pure imitation learning. Two
practical consequences:

- **No reward function is needed.** The `rewards` field exists in the file
  format (it is D4RL-shaped so standard loaders work) and is filled with
  zeros.
- **No deliberately bad data.** For offline RL you want to see failures. For
  imitation, a demonstration of bad driving is a lesson in bad driving. So:
  no detuned gains, no noise injected on expert actions. Crash-*approach*
  states do belong, because the expert relabels them with the correct
  recovery — that is the DAgger mechanism in §6.

---

## 3. The eight tracks, and why they are 2× scale

F1TENTH circuits are drawn for 0.3 m-long 1/10-scale cars. The Hunter is
0.98 m long with a **1.31 m minimum turning radius**. At 1× scale, Monza's
chicanes have a 0.74 m radius — physically undrivable. Scaling everything by
2× fixes that and, as a bonus, makes the tracks *proportionally* like F1 for
this car (a Hunter lap of Nuerburgring 2× is 910 car-lengths; an F1 lap of the
real circuit is 1,029).

| Track | Length | R_min | Margin | Speed limit binds | Role |
|---|---:|---:|---:|---:|---|
| Shanghai | 995 m | 1.44 m | 1.84 m | 22.6 % | train |
| Nuerburgring | 892 m | 2.74 m | 1.71 m | 21.9 % | train |
| Melbourne | 949 m | 2.51 m | 1.73 m | 12.4 % | train |
| Monza | 892 m | 2.21 m | 1.37 m | 10.8 % | train |
| IMS | 586 m | 28.07 m | 1.50 m | **0 %** | train (capped) |
| Silverstone | 916 m | 2.61 m | 1.48 m | 21.0 % | **held out** |
| SaoPaulo | 689 m | 3.17 m | 1.73 m | 21.3 % | **held out** |
| Montreal | 570 m | 2.20 m | **0.66 m** | 18.6 % | **held out** |

"Speed limit binds" is the fraction of the lap where the curvature-limited
profile `v = sqrt(a_lat / κ)` falls below the speed cap — i.e. where the expert
must actually slow down. It is computed from the CSV alone, no simulator.

**Why the split is 5 train / 3 held out.** The three held-out tracks are never
trained on. They are the generalisation test: a policy that has memorised five
circuits will look excellent on them and fail on a sixth. The three chosen span
the range — Silverstone flowing, SaoPaulo technical, Montreal narrow (its
0.66 m margin is less than half the others, so it is the hardest).
Additionally, **two laps per training track** are held out to measure
memorisation of *seen* geometry. Held-out laps and held-out tracks answer
different questions and are reported separately.

**Why IMS is included but capped.** IMS is an oval; the speed profile never
engages, so commanded speed is a flat 2.7 m/s for the whole lap. A dataset
collected only there has *zero* speed variance and would train a policy that
emits one number while showing excellent loss. It is kept at 1 lap per speed
because it teaches one real lesson — "open geometry means full speed" — and
nothing else.

---

## 4. Phase 6 — building the dataset

### 4.1 Three schema decisions, fixed before any data existed

These are expensive to reverse once hundreds of thousands of rows exist, so
they live in one file with **zero ROS imports** (`hunter_dataset/dataset_spec.py`),
enforced by a test that scans the AST *and* imports it in a bare interpreter.

| Decision | Value | Why |
|---|---|---|
| Observation | 1080 → **720** beams, dropping every beam where `i % 3 == 1` | Selection, not interpolation: every value stays a real measurement. inf/NaN → 30.0 **then** clip to [0.15, 30.0] — in that order, because `np.clip` propagates NaN |
| Rate | **20 Hz** (the scan rate); the expert command is paired nearest-in-time within **15 ms** | The student runs at scan rate. The 50 Hz controller is oversampled relative to it. Rows outside 15 ms are rejected and counted — never interpolated |
| Units | Physical, **never normalised** (rad, m/s, m) | Normalisation belongs in the checkpoint, not the data, so the file stays interpretable |

`actions` are `[steering_rad, speed_mps]`. `infos/` carries the ground-truth
pose, progress, lap index, episode id, previous action, and the DAgger fields.

### 4.2 What counts as a crash

`episode_monitor` (C++) fires a terminal on **chassis contact** *or* **any scan
beam under 0.40 m**. Both exist because the contact sensor alone is not enough:
it only watches the chassis collision, and at full steering lock the *wheels*
reach the wall first — `contact_count` stayed 0 in every realistic crash
tested while the robot was visibly pinned. Scan proximity is the trigger that
actually fires. 0.40 m is 4.4× below the measured free-driving minimum of
1.77 m, so it cannot fire in normal driving.

The event is stamped with **the scan's own timestamp**, so the converter joins
it by exact match; a miss raises rather than silently dropping a row.

### 4.3 The pipeline

```
record_expert.launch.py   drive + record 12 topics to an mcap bag
        ↓                 (+ run_manifest.yaml written BEFORE the robot moves)
convert_dataset           bag → HDF5: join by timestamp, report Δt, reject beyond slop
        ↓
inspect_dataset           PASS/FAIL per check, nonzero exit on any FAIL
        ↓
collect_dataset           drives the whole plan, resumable, owns its processes
```

The inspector is deliberately loud. It prints per-action-dimension
min/max/std/unique and puts a `!!!!` banner on any near-constant column,
because a speed column that never varies trains fine and drives badly.

### 4.4 The gate, and what it caught

Before collecting 45 laps, **one** lap was collected and inspected. It
converted to **zero rows** — and that was the single most valuable result of
Phase 6. See §5.1.

### 4.5 What was actually collected (pass p1, complete)

**24 runs, 391,644 rows, 45 laps, 5.4 hours of driving** (2.3 GB of raw bags,
since deleted; the converted HDF5 holds everything training uses).
8 tracks × 3 speed caps (1.5 / 2.1 / 2.7 m/s) × 2 laps (IMS: 1). Zero crashes;
every run passed inspection.

Three speed caps exist so the speed head has something to learn. At cap 1.5 the
expert is at the cap 94 % of the time; at 2.7 only 72 %, because corners force
it below. Without multiple caps the speed output would be nearly constant.

---

## 5. The five defects that mattered

Each of these was silent — every node reported healthy while the answer was
wrong. That is the recurring signature in this project, and the reason for the
loud inspector, the assertions, and the gate.

### 5.1 The expert's control loop ran on the wrong clock

**Symptom:** the gate lap joined 0 of 7,549 rows.

**Cause:** `pid_tracker` used `create_wall_timer` and was never given
`use_sim_time`. Gazebo runs at ~0.3× real time here, so the loop ticked **170
times per simulated second instead of 50**, while its `dt` stayed hardcoded at
1/50. The effective integral gain was 3.4× the configured value and the
derivative gain 0.29×. Diagnostics were stamped in wall-clock time while scans
were stamped in sim time, which is why nothing joined.

**Why it mattered beyond the join:** the expert's behaviour depended on how
busy the computer was. On real hardware (RTF = 1) it would have driven with
different gains than it was tuned with.

**Fix:** `create_timer` on the node clock, `use_sim_time` on the tracker, the
trajectory server and the metrics logger. Tracking before/after on the same
lap: |lateral| median 5.8 → 4.8 mm — unchanged within noise, but now
reproducible.

### 5.2 `max_speed_mps` was a label, not a setting

The recorder put the requested cap in the manifest and the directory name but
never in a file the controller read. Every run would have driven at the params
file's 2.7 m/s and been *labelled* 1.5 or 2.1. No inspection of the dataset
alone could have detected this. Fixed by writing a per-run
`effective_params.yaml` that the launch actually loads.

### 5.3 The same bug again, one level deeper — and it cost 20 hours

After 5.2 was fixed, the first full DAgger run still produced garbage. The
params were written under a `pid_tracker:` key, but rclcpp matches parameters
**by node name**, and with `controller:=policy` the node is called
`policy_tracker`. It matched nothing and fell back to its compiled default of
2.7 m/s. Every DAgger rollout drove at 2.43–2.46 m/s whatever its cap, while
the shadow expert — which *did* get its section — labelled those states with
the correct cap. Two thirds of the data paired cap-2.7 states with cap-1.5 or
2.1 actions.

The damage was measurable: the resulting model predicted steering with a
**−0.252 rad bias** on held-out expert states, where the BC model predicts
+0.001 against a truth of +0.005.

**Fix:** write the section under the tracker's real node name, *and* make
`dagger_runner` abort the run if the student ever commands above its cap. The
second half matters more than the first: the class of failure is now
unrepresentable rather than merely fixed.

### 5.4 Zombie processes

Python ROS nodes have `comm` = `python3`, so name-based kill loops never touch
them. Three `metrics_logger` processes from three separate runs were once alive
simultaneously. All runners now own the launch **by PID and process group**,
terminate recorder-first (SIGINT, wait, SIGTERM) so the mcap finalises, and
assert `ros2 node list` is empty before and after every run.

---

### 5.5 Quantile bin edges collapsed (design flaw, found 2026-09-23)

Not a wiring error — the code did what it was told. `bins.py` places 21
steering and 21 speed bin edges at **training-set quantiles**, so resolution
concentrates where the data is. The reasoning is standard. The steering
distribution is peaked enough that it degenerates:

```
bin  0: [-0.46100, -0.07244]  width 0.38856   <- 84 % of the left range
bin  7: [-0.00080, -0.00038]  width 0.00042
bin 10: [-0.00005, +0.00000]  width 0.00005   <- contains 0
bin 20: [+0.04962, +0.46100]  width 0.41138   <- 89 % of the right range
```

Widest ÷ narrowest = **9,931**. Eight bins resolve |steering| < 0.0006 rad —
below anything the actuator expresses — while the two outer bins absorb most of
the usable range, so a 0.4 rad corner decodes to 0.106 rad. Speed: **14 of 21
bins narrower than 1e-3 m/s**, because the expert sits at the cap 72–94 % of
the time (see §4.5) and the quantiles pile up there.

`make_edges` has an epsilon nudge that keeps edges strictly increasing, which
is what turned a degenerate quantile into a 4e-5 rad bin instead of a crash.
That nudge made the failure silent: `test_bins.py` asserts round-trip error is
within one bin width and that edges are monotonic and pinned to
`ACTION_BOUNDS`, and **a collapsed set of edges passes all of those.**

**Consequence for the experiment.** With these edges `bc_discrete_*` scored
24.9 mrad on held-out laps against the MLP's 7.4. That was not a measurement
of discretisation; it was a measurement of discretisation with unusable bins,
and one third of axis 1 answered no question until the fix below. It also explains the
anomaly noted in §8: the discrete arm degrades only 24.9 → 25.8 mrad from seen
to unseen tracks where the MLP degrades 2.6×. Quantisation error dominates, so
track difficulty barely registers.

**Fix (applied).** Edges now blend quantile and uniform spacing
(`quantile_weight = 0.5`) with a minimum width of 2 % of the range, and the
tests assert the shape of the partition (no bin below actuator resolution,
width ratio bounded, no bin covering half the range); they were verified to
fail on the old edges. All six discrete checkpoints were retrained and
re-evaluated: BC discrete went from 89 % to 67 % crashes, DAgger discrete from
11 % to 0 %, in line with the other architectures (§8.2).

**Why it survived.** The inspector prints a loud banner when a *data* column is
near-constant (§4.3). Nothing equivalent existed for a *model* artefact. The
check was built where the worry already was.

## 6. Phases 7–8 — the experiment

### 6.1 Six policies: two axes

|  | **MLP** (721→256→128→64→2) | **Frame-stacked** (K=3) | **Discretised** (21+21 bins) |
|---|---|---|---|
| **BC data** | policy 1 | policy 2 | policy 3 |
| **DAgger data** | policy 4 | policy 5 | policy 6 |

Each is trained with 3 seeds, so 18 checkpoints, plus PID as the reference row.

**Axis 1 — architecture.** Framed as a hypothesis test against the measured
information asymmetry (§6.3), not a bake-off:

- *Frame stacking* asks whether the current scan is enough, or whether
  velocity/history information is needed. Stacks are gathered through an
  explicit index table clamped to each row's own episode start, with a unit
  test asserting no stack ever crosses an episode boundary — that failure is
  silent and would train on scans from a different track.
- *Discretisation* asks whether predicting a bin is easier than regressing a
  number. Bin edges blend training-set quantiles with uniform spacing and
  have a minimum width (§5.5), so they are finer near zero, where almost all
  driving happens, without collapsing. **The edges live in the
  checkpoint** — a model whose outputs cannot be decoded without a separate
  file is a model that will be decoded wrong.

**Axis 2 — the data.** Behaviour cloning versus DAgger. This is §7.

### 6.2 The speed cap is an input (a deviation worth flagging)

Part D measured that the expert's speed is a function of the scan **within**
one cap (local/global action std = 0.000 on every track) and **not** across
caps (0.74–1.02). The reason is visible on the spatial map: on straights the
speed equals the cap, and nothing in the LiDAR says whether this run is capped
at 1.5, 2.1 or 2.7; in corners the speed equals the curvature limit, which is
cap-independent.

A scan-only student would learn the average and drive the wrong speed at every
cap. So the cap enters every policy as **one normalised scalar** beside the 720
ranges.

This is a deviation from "the student observes only `/scan`", and it is
deliberate: the cap is the *operator's setpoint* — the number a human hands the
driver — not privileged state about where the robot is. Pose stays hidden. It
is a config switch (`cap_input`), so the pure scan-only version remains
available as an ablation.

### 6.3 Information asymmetry, and why it is measured first

The expert acts on pose; the student sees only the scan. If two states look the
same to the scan but the expert acts differently in them, **no** scan-only
policy can fit both — the ceiling is set by the data, not the network. The
measurement: project observations to 32 dimensions (PCA), find each row's 20
nearest neighbours in that space, and take the std of the expert's action among
those neighbours divided by its global std; the score is the median of that
ratio over all rows of a track.

Result on all 391k rows: **steering 0.003–0.040** (healthy is < 0.2). The scan
determines the expert's steering almost perfectly. Speed is discussed in §6.2.

This is the number that predicts the frame-stacking result: if the current scan
already determines the action, history has nothing left to add.

### 6.4 Evaluation is closed-loop, not validation loss

Validation loss averages over states; driving is decided by the rare hard ones,
and a policy that is 99 % accurate can still leave the track. So the result is
the **closed-loop table**: each policy drives the three held-out tracks in
Gazebo, measured against ground truth through the unchanged
`metrics_logger → summary.csv` path, with PID as the reference row and three
seeds per configuration.

Validation loss is reported **beside** it. Where the two rankings disagree is a
finding, not an inconvenience.

---

### 6.5 How a policy is trained, and what a checkpoint is

**Split** (§3): 185,527 training rows from 5 tracks; 67,510 held-out-lap rows
from those same tracks; 138,607 rows from the 3 held-out tracks.

**Loop.** 60 epochs, batch 256, Adam at lr 1e-3 with cosine decay, seeded. Per
batch: forward 721 inputs (720 ranges ÷ 30 m, plus cap ÷ 2.81) → 2 outputs;
MSE against the expert action **after both dimensions are mapped to [−1, 1]**
by `ACTION_BOUNDS`, so steering (±0.46 rad) and speed (0–2.8 m/s) carry equal
weight; backward; step. The discrete arch instead takes cross-entropy over the
two bin heads.

**Validation** runs both held-out groups each epoch under `torch.no_grad()`,
reporting the model's own objective plus physical-unit RMSE per dimension so
the three architectures are comparable on one scale.

**Selection.** The saved weights are from the best **held-out-lap** epoch, with
patience 10. The held-out *tracks* never influence any training decision —
using them for early stopping would turn the test set into part of training.

**Checkpoint** (`hunter_il.checkpoint.v1`, ~919 KB):

| key | content |
|---|---|
| `state_dict` | 11 tensors, 226,119 parameters (`trunk.0.weight` is `(256, 721)`) |
| `arch`, `K`, `cap_input` | how to rebuild the model before loading the weights |
| `schema_version` | the `dataset_spec` version it trained against |
| `bins` | `ActionBins` dict for `discrete`, else `None` |
| `train_config`, `metrics` | config, seed, final scores, full 60-epoch history |

`checkpoint.load()` raises on a schema major-version mismatch, and
`policy_tracker` raises if its `arch` parameter disagrees with the file. The
artefact is self-describing precisely so that it cannot be rebuilt into the
wrong shape silently.

**Deployment path.** `policy_tracker` calls
`dataset_spec.scan_to_observation` — *the same function* the converter used to
build the training data, imported from the same module. There is no second
implementation of the 1080→720 downsample that could drift out of step with
the data the model was fitted on.

---

## 7. DAgger — and the question of five iterations

### 7.1 The problem DAgger solves

Behaviour cloning trains on the *expert's* states: a narrow ribbon along the
racing line, about 2 cm RMS lateral error. The moment the student makes a small
error it is somewhere the expert never was — and there it has no training
signal, so it makes a bigger error. Errors compound. This is **covariate
shift**, and it is why a policy with excellent validation loss can drive into a
wall.

Measured here exactly as predicted: BC students with 7.4 mrad steering error
on held-out laps sat **0.33 m** RMS off the line on unseen tracks and crashed
in two runs out of three (§8).

### 7.2 The mechanism

Per iteration: the **student drives** (β = 0 — the expert never touches the
controls), while `pid_shadow` watches with ground-truth pose and publishes, at
every timestep, *what the expert would have done in this state*. Those
(student's state, expert's action) pairs are added to the dataset and the
student is retrained on everything so far.

The safety property is structural: `pid_shadow` and `pid_tracker` share the
same control law (`PidCore`) but `pid_shadow` **has no command-publisher
member**. A shadow that steers the robot is not a state the type can express.
This matters because two controllers commanding the robot at once is a known
failure of this stack — the duplicate-tracker entry in the
[troubleshooting table](TECHNICAL_REFERENCE.md#troubleshooting) — and DAgger runs an expert beside the
student by design.

On a crash: the approach trajectory is **kept** — those recovery states are the
most valuable rows in the dataset — and the robot is teleported back to the
reference line 10 m before the crash point, the monitor is re-armed, the
student's frame stack is cleared, and the run continues.

### 7.3 Why iterate more than once

**Each iteration only fixes the mistakes the current student makes.** Fixing
them produces a *different* student, which makes different (usually smaller)
mistakes, in states the dataset still does not cover. One round of correction
cannot converge for the same reason one Newton step rarely finds a root.

More concretely, the iterations are not interchangeable:

- **Iteration 1's data comes from the BC student** — a poor driver that wanders
  0.05–0.4 m off the line. Its states teach *large* recoveries.
- **Iteration 5's data comes from a good driver** — small deviations, which is
  where the deployed policy will actually spend its time.

You need the later iterations precisely because the final policy operates in
the distribution the *later* students induce. Training only on iteration-1 data
would teach a policy optimised for recovering from errors it no longer makes.
DAgger's convergence guarantee (Ross, Gordon & Bagnell, AISTATS 2011) is
exactly the statement that this loop reaches a fixed point where the state
distribution the student induces matches the one it was trained on.

**The evidence from the run the results come from** — the student's lateral
offset per iteration (median over the 15 rollouts of each rollout's median and
95th percentile; `datasets/raw/*_dagger_it*/collection_report.json`):

| iteration | \|lat\| median | \|lat\| p95 | crashes | rollouts failed |
|---|---:|---:|---:|---:|
| 1 | 0.086 m | 0.276 m | 7 | 0 |
| 2 | 0.161 m | 1.29 m | 71 | 15 |
| 3 | 0.075 m | 0.219 m | 0 | 0 |
| 4 | **0.068 m** | **0.187 m** | **0** | **0** |
| 5 | 0.112 m | 0.267 m | 10 | 2 |

Read it as: the distribution *widened* in iteration 2 (every rollout failed;
its crash-approach rows are still training data), then tightened through
iterations 3 and 4 as the student learned to recover. Iteration 5 was worse
than 4: two Monza rollouts failed at the same point. So the curve is not
monotone, and this run does not show that a fifth iteration was needed; the
plan allowed 5–8 and 5 were run. The first, invalidated run (§5.3) showed the
same widen-then-tighten shape.

### 7.4 The counter-argument, and a possible stopping rule

Five iterations cost **~25 hours of simulation**, and the table above shows no
gain after iteration 4. There is a defensible case for stopping at 3 or 4.

The principled criterion is not "how many hours" but **has the state
distribution stopped moving** — if iteration *n*'s coverage statistics match
iteration *n−1*'s, further iterations are adding rows from a distribution the
model already covers, and the loop has converged.

That early stop was **not** added: with only noisy per-iteration statistics to
calibrate against, stopping early on a bad threshold is worse than a few extra
hours. A rule that caps the cost would be: stop when the median and p95 both
move less than 10 % between consecutive iterations. With the numbers above it
would not have fired (from 3 to 4 the p95 still fell 15 %), so a rule like this
needs a looser threshold or a crash criterion to save anything.

---

## 8. Results (complete, 2026-09-25)

Closed-loop on the three held-out tracks (Silverstone, SaoPaulo, Montreal),
3 seeds x 3 tracks = 9 runs per row, 1.5 laps or first terminal, ground-truth
referenced via the unchanged `metrics_logger -> summary.csv` path.

| policy | crash rate | laps | gt RMS lateral | offline steer RMSE (held-out tracks) |
|---|---:|---:|---:|---:|
| **pid** (expert, privileged) | 0 % | 1.00 | **0.019 m** | — |
| bc + mlp | **67 %** | 0.33 | 0.332 m | 19.4 mrad |
| bc + stacked | **56 %** | 0.33 | 0.420 m | 19.7 mrad |
| bc + discrete | **67 %** | 0.33 | 0.407 m | 21.5 mrad |
| **dagger + mlp** | **0 %** | **1.00** | **0.168 m** | 108.9 mrad |
| dagger + stacked | 0 % | 1.00 | 0.195 m | 160.4 mrad |
| dagger + discrete | 0 % | 1.00 | 0.249 m | 281.9 mrad |
| **dagger, rebalanced 50/50 + mlp** | **0 %** | **1.00** | 0.175 m | **68.1 mrad** |

Raw per-run table: `results/eval_v1/eval_all.csv` (84 runs, including the
superseded broken-bin discrete runs tagged `*_BROKENBINS`).

### 8.1 Validation loss ranked the policies backwards

Offline, BC beats DAgger by **5.6x** on the held-out tracks (19.4 vs
108.9 mrad). Closed-loop, BC crashes on **67 %** of runs and DAgger on **0 %**.
The two rankings are opposite, and the margin is not marginal: nine runs per
row, three seeds, three circuits; the seed-to-seed spread in DAgger tracking
error (0.003-0.086 m per circuit) is far smaller than its gap to BC.

This is the outcome §6.4 was built to detect, and the justification for the
project's insistence on closed-loop evaluation. Selecting on validation loss
would have selected the policy that leaves the track.

### 8.2 Axis 1 — architecture: no effect

(The discrete rows above are from the REPAIRED bins of §5.5. With the original
degenerate edges the same arm scored 89 % / 11 % crash rates; repairing the
partition moved bc_discrete to 67 % and dagger_discrete to 0 %, in line with
the other architectures — which is itself evidence that the defect, not the
architecture, was what those numbers had been measuring.)

mlp 0.168 m vs stacked 0.195 m, both 0 % crashes, offline 19.4 vs 19.7 mrad.
Indistinguishable within seed noise. **Predicted in advance** by the
information-asymmetry measurement (§6.3): steering local/global action std is
0.003-0.040, i.e. the current scan already determines the expert's steering,
so frame stacking has no hidden state to recover. Hypothesis stated before the
experiment, confirmed by it.

### 8.3 Axis 2 — DAgger: decisive

67 % -> 0 % crash rate; gt RMS 0.332 -> 0.168 m. The mechanism was observable
during collection: iteration 1 produced 7 crashes, **all at Shanghai's 1.44 m
hairpin** (s = 872-874 m, within 1 m across all three speed caps). After the
shadow expert relabelled those states, iterations 3 and 4 ran **all 30 rollouts
without a crash** across five tracks; iteration 5 had 13 clean and 2 failed (Monza,
s ~ 147 m).

### 8.4 Open questions

- **RESOLVED — DAgger's offline degradation was mostly the MIX, not the data.**
  DAgger rows reached 75 % of the training set (567k of 752k), and held-out-track
  steer RMSE went 19.4 (BC) -> 108.9 mrad. Retraining the same architecture on
  the same rows with a forced 50/50 BC:DAgger composition per batch
  (`il_train --balance`, every BC row plus an equal fresh sample of DAgger rows
  each epoch) **halved the offline error to 68.1 mrad while keeping 0 % crashes
  and 0.175 m** -- statistically identical driving to the unbalanced 0.168 m.
  So the collapse was substantially an artefact of composition. It is not
  entirely so: 68.1 mrad is still 3.5x BC's 19.4, so a genuine component of the
  trade remains -- a policy trained to recover is measurably less precise at
  imitating a demonstrator that never needs to.
- **Iteration 2 failed completely** — 15/15 rollouts `stuck` or
  `too_many_crashes`; iterations 3-4 recovered unaided. Its rows were still
  trained on (expert-labelled student states up to each crash). Iteration 2
  was also the worst round of the first, invalidated run (§5.3) — 6 of 15
  rollouts failed there, 54 crashes — but only the valid run lost every
  rollout. Unexplained.
- 58 of 75 rollouts completed (iteration 2's 15 and 2 from iteration 5 failed),
  but the training set holds ALL 75: 566,831 DAgger rows, 76,392 of them from
  the 17 failed rollouts (checkpoints/dagger_mlp_s0.pt.json `runs`).

### 8.5 Still open

- **Per-wheel contact sensors** — the chassis sensor misses wheel-first
  crashes. Adding them changes what `trigger` means across datasets, so it
  belongs between collections, not during one.
- Collection passes p2/p3 were never needed; p1 alone was not data-limited.

## 9. Reproducing any of it

```bash
# one expert run
ros2 launch hunter_dataset record_expert.launch.py \
    track_name:=Nuerburgring track_file:=src/race_tracks/Nuerburgring/Nuerburgring_centerline_2x.csv \
    params_file:=nuerburgring_defaults.yaml world:=Nuerburgring.sdf \
    max_speed_mps:=2.7 run_id:=001 output_dir:=datasets/raw

# bag → HDF5 → inspection
ros2 run hunter_dataset convert_dataset datasets/raw/<run>/bag out.hdf5 --manifest datasets/raw/<run>/run_manifest.yaml
ros2 run hunter_dataset inspect_dataset out.hdf5

# a whole collection pass, resumable
ros2 run hunter_dataset collect_dataset --plan src/hunter_dataset/config/collection_plan.yaml --pass p1

# diagnostics, training, DAgger, evaluation
ros2 run hunter_il il_diagnostics --data-dir datasets/raw --out diagnostics/p1
ros2 run hunter_il il_train_all --data-dir datasets/raw --seeds 0,1,2 --out checkpoints
ros2 run hunter_dataset dagger_runner --plan src/hunter_dataset/config/collection_plan.yaml \
    --train-config src/hunter_il/config/train_default.yaml --arch mlp --iterations 5
ros2 run hunter_dataset evaluate_policies --plan src/hunter_dataset/config/collection_plan.yaml \
    --out results/eval_v1 --laps 1.5 pid checkpoints/*_s?.pt

# or DAgger onward (assumes collection, diagnostics and BC training are done)
scripts/phase8_pipeline.sh
```
