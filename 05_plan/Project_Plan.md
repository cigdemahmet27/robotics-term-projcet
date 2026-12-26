# Project plan: from the proposal to the presentation

> ⚠️ **Update 26.12.2026:** the report, video, slides and code are due **28.12.2026 at 08:00**, before the 30.12 presentation. This replaces the later dates in §4, and the video limit is 7 minutes. See [`final_deliverables.md`](../00_course/final_deliverables.md).

Written 12.12.2026. Source of truth: [`04_proposal/Proposal_AirBumper.md`](../04_proposal/Proposal_AirBumper.md) (round 2, final).

> **Rule 1: the proposal is our contract.** Every task below traces to a section, table or sentence of the proposal. Nothing outside the proposal is built until the **core** (B1, B2, Ours and E1–E6) is done.
> **Rule 2:** if we change the method, we update `Proposal_AirBumper.md` **and** `00_Template_and_Checklist.md` together, and the change has to be visible in the slides.
> **Rule 3:** the presentation shows the proposal's structure: limitations (Table II) → method (C1, C2) → answers to RQ1–RQ4 (Table IV). Every demo and figure answers one RQ.

---

## 1. What we promised and who delivers it

Owners follow **Table V** of the proposal. "Evidence" is what appears on a slide.

### 1.1 Environment (proposal §2, Table I) — owner: **Egemen**

| Promised | Build | Status | Evidence |
|---|---|---|---|
| ROS 2 Jazzy in Docker | Docker image with ROS 2 Jazzy, PX4 SITL (uXRCE-DDS, `px4_msgs`), Gazebo Harmonic, runs headless | ❌ | Setup slide (Table I) |
| PX4 x500 + spherical cage, l = 0.25 m | Caged x500 model | ❌ ⚠️ see §7, open decision 1 | Photo of the model |
| Mid-360-like LiDAR, 360° × 59° | `gpu_lidar` sensor on the x500 | ❌ | — |
| IMU at 250 Hz with noise and bias | IMU sensor config | ❌ | — |
| Cage contact sensor (ground truth only, never an input to the detector) | Contact sensor + labeling node | ❌ | Ground truth for every TPR number |
| Glass = models with collision geometry but no visual geometry | Glass model library | ❌ | Demo clips |
| Moving and transient obstacles | Opening doors, removed panels, "stick" hitting from outside the LiDAR's vertical field of view | ❌ | D4 demo |
| WindEffects gusts | World plugin config | ❌ | D3 demo |
| **S1** static glass (30 worlds), **S2** transient (20), **S3** false-alarm stress (20), **S4** fixed-speed glass approaches (600 contacts) | Procedural generators with fixed seeds; 50/20/30 % train/calibration/test split by world | ❌ | Scenario slide |
| Voxel map (0.1 m) + EDT + A* + velocity-limited setpoint follower with a cost and speed limit per voxel | `voxel_planner` node | ❌ | — |
| Pre-data checks (end of §5) | ① Is collision-only glass invisible to `gpu_lidar`? ② Does the caged x500 survive a contact without flipping? | ❌ | One "sanity checks" line on the setup slide |

**Fallbacks written in the proposal:** if check ① fails, use a LiDAR visibility mask. If check ② fails, tune the contact stiffness and lower the speed range.

### 1.2 Baseline B1 (proposal §4, first paragraph). This port is **not** a contribution

| Part | Owner | Definition (from the proposal = the paper) |
|---|---|---|
| Detector | **Cumali** | Per-axis test \|a_x\| > a* or \|a_y\| > a*, a* = 20 m/s², sliding window N = 10 **samples** |
| Re-tuned detector | **Cumali** | Same detector, with a* tuned on the calibration worlds (Table III, B1 row) |
| Contact model | **Cumali** | c_c = Ĉ·l, direction from a_c = −a (paper Eqs. 1–4) |
| Reaction | **Ahmet** | p_r = (w·G/‖G‖ − (1−w)·Ĉ)·R_d, R_d = 2l, sent directly as a PX4 offboard position setpoint |
| Memory | **Ahmet** | Permanent, lethal collision voxels |

B1 follows the **paper's equations**, as the proposal states. Where the released ROS 1 code differs from the paper (see [`02_baseline_code/README.md`](../02_baseline_code/README.md), "Where the code differs from the paper"), we implement the paper's version and list the differences on a backup slide.

### 1.3 Our method

| Part | Owner | What it is (proposal §4) | Fixes |
|---|---|---|---|
| C1(a) residual | **Cumali** | r = a_IMU − â, where â comes from a closed-loop PX4 response model identified on collision-free flights | L1, L3 |
| C1(b) two channels | **Cumali** | **Impact** (W = 0.1 s: peak ‖r‖, jerk, angular-rate residual) and **stall** (W_s = 0.5 s: velocity deficit along the command, growth of the tracking error); a logistic regression per channel gives a score s | L1, L2 |
| C1(c) calibration | **Cumali** | Split conformal on collision-free decisions every Δ = 0.1 s, α/2 per channel, 0.5 s lockout, targets 5/h and 20/h | L1 |
| C1(d) direction | **Cumali** | Ĉ from −r instead of −a | L3 |
| C2(a) LiDAR evidence | **Ahmet** | ±10° cone around the contact gives the class *visible*, *invisible* or *unseen* | L5 |
| C2(b) decaying belief | **Ahmet** | b_k = exp(−(t − t_k)/τ_class), τ = 600 s (invisible) / 60 s (unseen) / 10 s (visible); hits within 0.3 m merge | L4 |
| C2(c) graded costs + v_safe | **Ahmet** | c = c_max·b_k, lethal only if h_k ≥ 2; speed limited to v_safe near marks; **v_safe comes from E2** | L4 |

Nodes (proposal §4 names): `imu_residual`, `collision_detector`, `reaction`, `collision_memory`, `voxel_planner`. Code goes in `03_code/`.

### 1.4 Configurations (Table III)

| ID | Detection | Memory | Core? | Switch |
|---|---|---|---|---|
| B0 | none | none | additional † | `detector:=none memory:=none` |
| **B1** | Air Bumper, a* = 20 **and** re-tuned a* | permanent | ✅ core | `detector:=b1` / `b1_tuned`, `memory:=permanent` |
| **B2** | **Oracle** (cage contact sensor) | permanent | ✅ core | `detector:=oracle memory:=permanent` |
| B3 | C1 | permanent | additional † | `detector:=c1 memory:=permanent` |
| B4 | Air Bumper | C2 | additional † | `detector:=b1 memory:=c2` |
| **Ours** | C1 | C2 | ✅ core | `detector:=c1 memory:=c2` |

All configurations share the same world, drone, planner, reaction and seed. Only the two switches change, so every difference on screen comes from our modules.

### 1.5 Experiments (Table IV): owners from Table V

| # | Experiment | Owner | Data | Answers |
|---|---|---|---|---|
| E1 | Offline detection: ROC, TPR at matched false-alarm rate, B1 vs. C1, per speed and wind | Cumali | S1–S3 test logs | RQ1 |
| E2 ⭐ | TPR + latency vs. impact speed {0.1, 0.2, 0.3, 0.5, 1.0} m/s × 3 angles; **sets v_safe** on the calibration contacts | Cumali (contact trials: Egemen) | S4 | RQ1, RQ3 · **TA feedback point 3** |
| E3 | Target {5, 20}/h vs. measured false alarms, exact Poisson 95 % CIs | Cumali | 10 h collision-free test | RQ1 |
| E4 | Memory, closed loop, **oracle detector**: permanent vs. C2, 3 seeds | Ahmet | S1, S2 test | RQ3 |
| E5 | Full system B1 vs. Ours at 1.0 m/s, 3 seeds | Egemen (batch runs) | S1–S3 test | RQ4 |
| E6 | Direction error raw vs. residual, recovery distance (offline, reuses E1 logs) | Cumali | E1 logs | RQ2 |
| A1–A3 | Additional: only after the core is done | Cumali / Egemen / Ahmet | — | — |

**Statistics** (Cumali, proposal §5): worlds are the unit; 95 % bootstrap CIs over worlds, McNemar (success/failure), Wilcoxon signed-rank (continuous), Holm correction. **All hyperparameters, including B1's a*, are tuned only on calibration worlds.**

**Data budget** (proposal §5): about 23 h simulated. 13 h collision-free S3 (1 h training, 2 h calibration, 10 h test), 1 h for the 600 S4 contacts, 5 h of S1/S2 episodes, 4 h for E4 + E5. Three parallel containers, one night.

---

## 2. Where the ROS 1 paper code fits

The proposal reports no results from the ROS 1 code. It is used in exactly three ways:

| Use | What | Owner |
|---|---|---|
| Reference for the port | Read `imu_detection.cpp` and `air_bumper_node.cpp` when writing B1 | Cumali, Ahmet |
| Fidelity test for B1 | Run the same recorded IMU log through the original `imu_detection.cpp` and our ROS 2 B1 detector and show the triggers match. ⚠️ The ROS 1 sim IMU runs at **50 Hz** and ours at **250 Hz**, so N = 10 samples is 0.2 s vs. 0.04 s. The test must feed both detectors the **same** log at the **same** rate | Cumali |
| Motivation clip | Already observed on 12.12: the authors' own code, caged drone pressed gently on a glass door for about 9 s with **no detection**, then tipped over and the direction estimate was wrong. This is L1 + L3 happening in the paper's own code | Ahmet (record it) |

The ROS 1 setup (`02_baseline_code/docker_nvidia/`) is finished. Remaining: commit it, write `SETUP.md`, record the clip. After that, no more time goes into ROS 1.

---

## 3. Data collection: collect once, evaluate offline

E1, E2, E3 and E6 are **offline** in the proposal. So:

1. Data flights run with the **oracle detector (B2)** and the B1 reaction. The flight is then the same no matter which detector we evaluate later.
2. B1, re-tuned B1 and C1 run **offline on the same logs**: a fair comparison, and C1 can be re-tuned without flying again.
3. Only **E4** and **E5** need closed-loop runs, because there the memory and detector change the path.

*(This is our implementation choice; the proposal only says "offline". If a grader asks: the reaction is the same for every detector, so the comparison is fair.)*

**Every log must contain:** IMU (250 Hz), commanded setpoints (position/velocity/acceleration: needed for C1's residual), odometry, contact sensor (ground truth), wind state, world ID / split / seed, detector outputs, and for C2 a LiDAR summary in the contact cone.

---

## 4. Timeline: the proposal's weeks, with today's status

Proposal timeline (§6): 7–13 Dec setup + S1–S4 + planner + B1 · 14–20 Dec data, response model, C1, E1–E3 · 21–27 Dec C2 with v_safe from E2, E4–E6, statistics · 28–29 Dec slides · 30 Dec presentation.

**Status on 12.12:** ⚠️ week 1 is behind. ROS 2 is not running yet. The paper's ROS 1 code runs (that was extra work outside the proposal). Realistic end of week 1: **16 Dec**. To catch up, C1 and C2 code starts **now**, in parallel with the simulator, on recorded or synthetic data.

| Dates | Egemen (simulation) | Cumali (C1) | Ahmet (C2) | Gate |
|---|---|---|---|---|
| **12–16 Dec** | ROS 2 Docker; caged x500 + LiDAR + IMU + contact sensor; glass world; **both pre-data checks**; voxel map + planner | B1 detector + re-tuned version; fidelity test; logger spec (§3) | Commit ROS 1 work + `SETUP.md`; B1 reaction + permanent memory; `collision_memory` skeleton | **G1 (16 Dec):** B1 flies into glass in ROS 2 and detects, reacts and marks |
| **16–20 Dec** | S1–S4 generators; batch runner; overnight data collection (§1.5 budget) | Response model from collision-free flights; residual; impact + stall channels; conformal calibration; **E2**, E1, E3 | C2(a) LiDAR evidence + C2(b) decay (these don't need v_safe); oracle detector hookup for B2 | **G2 (20 Dec):** E2 done → **Cumali and Ahmet agree on v_safe** (proposal rule) |
| **21–25 Dec** | E5 batch runs (B1 vs. Ours) | E6; statistics on E1–E3 | C2(c) graded costs + v_safe; **E4** (oracle, permanent vs. C2) | **G3 (23 Dec):** C2 closed loop works, or switch to the **fallback** |
| **26–27 Dec** | Record demos D1–D6 | Statistics for E4/E5; detection figures | Memory figures; results tables | **Code freeze 27 Dec** |
| **28–29 Dec** | Slides + rehearsal (everyone) | | | Two full rehearsals |
| **30 Dec** | Presentation | | | |

**Fallbacks from the proposal:**
- G2: if no speed ≤ 0.5 m/s reaches TPR ≥ 0.95, drop the speed limit and make invisible marks lethal at the first hit (unseen/visible marks still decay); E4 reports the cost.
- G3: if the core runs late, present **B1 + C1 + E1–E3** (demos D1, D2, D3, D5).

Every week: each member updates `CONTRIBUTIONS.md` (proposal §6), and commits are made under their own git name.

---

## 5. Presentation: follow the proposal's structure

The slot length is not announced yet; the outline is for about 15 min. **Each member presents their own module** (proposal §6).

| # | Part (proposal section) | Content | Presenter | Time |
|---|---|---|---|---|
| 1 | Problem + primary paper (§1) | Glass is invisible to LiDAR; Air Bumper's pipeline in one diagram (IMU spike → reaction → permanent mark); 15 s clip of the authors' code pinned against glass | Ahmet | 2 min |
| 2 | Environment (§2, Table I) | Simulation stack, caged x500, glass models, S1–S4; the two pre-data checks | Egemen | 1.5 min |
| 3 | Limitations (§3, Table II) | L1–L5, **each shown by a short clip of our ROS 2 B1** (table below) | split by owner | 2.5 min |
| 4 | Method C1 (§4) | Residual, two channels, conformal threshold, residual direction | Cumali | 2 min |
| 5 | Method C2 (§4) | LiDAR evidence, decay, graded costs, v_safe from E2 | Ahmet | 1.5 min |
| 6 | RQ1 + RQ2 results | E1 ROC/TPR · **E2 TPR vs. speed** (the TA's question) · E3 target vs. measured · E6 direction error | Cumali | 2 min |
| 7 | RQ3 results | E4: phantom volume, repeat collisions, blocked goals | Ahmet | 1 min |
| 8 | RQ4 results | E5: success, crashes, time to goal; split-screen demo | Egemen | 1 min |
| 9 | Fairness + our limitations (§5 end) | B1 fidelity test, re-tuned a*, D2 (B1 works on hard hits); idealized contacts, approximate conformal guarantee, no sim-to-real | Egemen | 1 min |
| 10 | Conclusion + contributions | Expected-vs-achieved improvements (1)–(4) from §4; `CONTRIBUTIONS.md` summary | all | 0.5 min |

### Demos: one per limitation, each answering an RQ

Recorded, **split screen** (B1 left, Ours right, same world and seed), with a live signal plot under each half (B1: per-axis acceleration with the 20 m/s² line; Ours: residual/stall score with the calibrated τ̂). RViz shows marks: B1 solid red and permanent, C2 fading. **Never live on the day**; bring a backup copy.

| Demo | Scenario (set) | B1 | Ours | Limitation | RQ / experiment |
|---|---|---|---|---|---|
| D1 ⭐ | Gentle push into glass at 0.3 m/s (S4) | Pinned, no detection | Stall channel fires, backs off, marks | L1 | RQ1 / E2 |
| D2 | Hard hit at 1.0 m/s (S1) | ✅ works | ✅ works | fairness | RQ1 |
| D3 | Wind gust + sharp turn, no obstacle (S3) | False alarm, bounces off nothing | No alarm | L1 | RQ1 / E3 |
| D4 ⭐ | Glass door opens after the first hit (S2) | Permanent mark, goal unreachable | Mark fades, flies through | L4, L5 | RQ3 / E4 |
| D5 | Diagonal 45° hit (S4 angles) | Missed (17.7 m/s² per axis < 20) | Detected (3D norm) | L2 | RQ1 / E2 |
| D6 | Hit while braking, direction arrows overlaid | Biased arrow | Arrow close to the true normal | L3 | RQ2 / E6 |

L6 (small qualitative evaluation) is answered by the evaluation itself: slides 6–8 with CIs and tests.

---

## 6. Tools to build once (used for both experiments and slides)

| Tool | Does | Owner |
|---|---|---|
| `run_scenario` launch | `set:=S4 world:=12 seed:=3 detector:=… memory:=…` → runs the episode and writes a rosbag + episode summary | Egemen |
| Batch runner | Runs the §1.5 budget in 3 containers overnight | Egemen |
| Offline evaluator | Replays logs through B1 / re-tuned B1 / C1 → per-event table (TP, FA, latency, direction error) | Cumali |
| Results generator | Tables → Table IV figures + all statistics (bootstrap, McNemar, Wilcoxon, Holm). No hand-copied numbers | Cumali + Ahmet (figures) |
| Demo overlay | rosbag → synchronized signal plot + Gazebo/RViz video side by side (matplotlib + ffmpeg) | Ahmet |

---

## 7. Open decisions (decide in week 1)

| # | Decision | Why it matters | Owner |
|---|---|---|---|
| 1 ⚠️ | **Cage size.** The proposal says spherical, l = 0.25 m. The x500's motors sit about 0.25 m from the center and its props reach about 0.38 m, so a 0.25 m sphere **would not enclose the props** (check this on the model). Options: a larger l, or a smaller vehicle model | l appears in c_c = Ĉ·l and R_d = 2l. If it changes, update the proposal and checklist (Rule 2). The ROS 1 test showed cage size and shape decide whether the drone survives a contact | Egemen |
| 2 | Sphere vs. ring cage | A full sphere may roll the drone on the ground; we used a ring in ROS 1 for that reason | Egemen |
| 3 | Data flights with the oracle detector (§3) | Makes the offline comparison fair; agree as a team | all |

## 8. Risks

| Risk | Mitigation (from the proposal where possible) |
|---|---|
| ROS 2 setup takes more than week 1 | Thin slice first: one world, one drone, B1 only (G1). No generators before glass + contact + LiDAR invisibility work |
| Glass not invisible to `gpu_lidar` | LiDAR visibility mask (proposal) |
| Caged x500 flips on contact | Tune contact stiffness, lower the speed range (proposal) |
| No speed ≤ 0.5 m/s detected reliably | C2 fallback: no speed limit, invisible marks lethal at the first hit (proposal) |
| "B1 is a straw man" | Fidelity test + re-tuned a* + D2 |
| Core runs late | Fallback B1 + C1 + E1–E3 (proposal) |
