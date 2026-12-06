# Calibrated collision detection and selective memory for aerial robots among invisible obstacles

YZV406E Robotics: Term Project Proposal (Round 2, revised, 06.12.2026)
Team: Egemen Çevik (150220012), Cumali Sarı (150230038), Ahmet Enes Çiğdem (150220079)

> The submitted version is [`Proposal_AirBumper.pdf`](Proposal_AirBumper.pdf), with source in `latex/proposal.tex`. This Markdown copy is kept in sync for easy reading, and its Tables I–V match the PDF.
> Round 2 addresses the TA's feedback ([`TA_Feedback_Round1.md`](TA_Feedback_Round1.md)): core vs. additional experiments, Tables I–V cited in the text, and a slow-contact channel plus a low-speed study (E2) for C1.
> This is the **merged** round-2 version: our revision plus the corrected parts from Cumali's draft. Both earlier drafts are in [`alternatives/`](alternatives/README.md).
> **Final** (06.12.2026): Cumali's final edits plus the consistency fixes are also in `latex/proposal_round2_final.tex` / `proposal_round2_final.pdf`, which are identical to `latex/proposal.tex` / `Proposal_AirBumper.pdf`.

## 1. Problem description and primary reference paper

Autonomous micro aerial vehicles (MAVs) use LiDAR to navigate cluttered indoor spaces. Their navigation depends on detecting obstacles, but two common cases leave gaps in perception. Glass walls, doors and windows, transparent curtains and thin wires can let laser beams pass through. The map then shows free space, and the planner directs the MAV into the obstacle. Obstacles can also enter from above or below the LiDAR's limited vertical field of view without being seen.

Perception alone cannot prevent collisions in these cases. The MAV needs to detect contact, react before it crashes, and remember the obstacle to avoid another hit.

Permanent memory creates a problem when a person moves away, an object is removed or a door opens. The map retains a phantom wall that can make the goal unreachable. False detections can block routes in the same way.

Our project addresses the suggested topic Robot Failure Detection and Recovery. We aim to detect MAV collisions at a known false-alarm rate and retain collision memories selectively: invisible static obstacles should remain in the map, while transient obstacles and false alarms should be forgotten.

Our primary reference is R. Wang et al., "Air Bumper: A Collision Detection and Reaction Framework for Autonomous MAV Navigation," *IEEE ICRA 2024*, pp. 15735–15741 [1]. This original research paper was published in 2024 at ICRA, an approved venue, within the required period. Its caged MAV has a 3D LiDAR and uses the IMU as its only collision sensor. It detects collisions when any body-axis acceleration exceeds a fixed threshold (a* = 20 m/s², sliding window N = 10), then estimates the collision direction and contact point on a spherical cage. It reacts immediately by setting a position away from the contact, blended with the gradient of the Euclidean distance transform (EDT), which gives the distance to known obstacles. The contact patch is added to the volumetric map as a "collision sensor" mark that LiDAR observations never clear.

The paper demonstrates recovery from glass doors in Gazebo and from glass and stick impacts on a real MAV. Across 10 real trials, detection takes approximately 0.18 s and recovery takes less than 1 s.

We chose Air Bumper because it combines collision detection, reaction and mapping in a standard LiDAR stack, using only the IMU for collision sensing, and treats failure as a sensor. It is open source [2] and validated in simulation and on hardware.

Since its preprint in July 2023, follow-up work has cited Air Bumper, including whisker-based tactile navigation in *Nature Communications* [3] and a survey of LiDAR-based aerial vehicles in *IEEE/ASME T-Mech* [4]. Semantic Scholar lists 7 citing papers in Nov. 2026. Related work [5] predicts planner failures from LiDAR geometry before they occur, while [6] adapts edge costs online using contact feedback. Both assume that LiDAR detects every obstacle, an assumption that fails with glass.

Indoor MAVs for inspection, warehouses and search and rescue meet glass, people and moving objects; false reactions interrupt flight, and phantom walls block routes. We keep the paper's caged MAV and pipeline and focus on how a collision is declared and how long it is remembered.

## 2. Environment, benchmark, and dataset

Table I lists the software and simulation setup and why each part was chosen.

**Table I. Software and simulation environment (all free).**

| Component | Choice | Justification |
|---|---|---|
| Middleware | ROS 2 Jazzy [7] in Docker | A free LTS release that provides the same setup on every laptop |
| Autopilot | PX4 SITL [8] via uXRCE-DDS (`px4_msgs`), offboard position/velocity setpoints | Uses the same autopilot as [1]; reaction setpoints go directly to the low-level controller |
| Simulator | Gazebo Harmonic [9] (PX4 `gz` integration), headless batch runs | Uses the same simulator family as [1], provides ground truth at no cost and supports gusts through *WindEffects* |
| Vehicle | PX4 x500 quadrotor with a spherical collision cage (radius l = 0.25 m), 3D LiDAR configured like a Livox Mid-360 (360° × 59°), IMU (250 Hz, noise + bias), cage contact sensor | Matches the paper's caged MAV; the contact sensor provides ground-truth labels and is not an input to the detector |
| Map & planner | Local voxel occupancy map (0.1 m) with EDT [10], A* path search, velocity-limited setpoint follower | A lightweight Python replacement for the paper's GPU mapper and GTO-MPC, with a cost and speed limit for each voxel |
| Invisible obstacles | Models with collision geometry but no visual geometry | The GPU LiDAR renders only visual geometry, so beams pass through while the physics engine registers contact, reproducing the glass setup in [1] |
| Moving / transient | Joint/trajectory-driven panels and poles, doors opening at random times, objects removed after contact, a "stick" hitting from outside the LiDAR FOV | Tests memories of obstacles that have disappeared and reproduces the paper's stick test |

No public benchmark contains invisible and transient obstacles for MAVs, so we will generate the scenario suite procedurally with fixed seeds, including a recreation of the paper's layout.

- **S1: Static glass (30 worlds).** Rooms and corridors with 1–4 glass walls, glass doors (recreating the three-door world of [1]) and windows at random positions and heights. Tests detection and memory for invisible static obstacles.
- **S2: Transient (20 worlds).** A glass door opens 20–120 s after the first contact; a visible panel on the shortest route is removed after contact; a pole hits the cage from below or above the LiDAR FOV (the paper's stick test). Tests phantom-wall failures.
- **S3: False-alarm stress (20 worlds).** Collision-free flights with wind gusts (WindEffects), aggressive stop-and-go and sharp turns, high-speed flight and doubled IMU noise. Measures false alarms per hour.

Each set is split by world into 50/20/30% train/calibration/test subsets, and we fly at v_max ∈ {0.5, 1.0} m/s. A fourth set, **S4**, contains scripted approaches to glass panels at fixed impact speeds for the low-speed contact study (E2). For each speed and angle it has 10 training, 10 calibration and 20 test contacts on separate panel worlds (600 contacts): the calibration split sets v_safe and the test split gives the reported TPR. The core plan needs approximately 2 h of collision-free flight for calibration (Sec. 4), a separate collision-free test set of approximately 10 h and approximately 900 labeled collisions (600 of them in S4). Larger world counts, v_max = 1.5 m/s and a ≥ 50 h test set are additional (Sec. 5).

## 3. Challenges and limitations

Table II lists the limitations of Air Bumper with evidence from the paper.

**Table II. Limitations of Air Bumper [1].**

| # | Limitation (evidence) | Why it matters |
|---|---|---|
| L1 | Fixed, hand-tuned threshold on raw acceleration, a* = 20 m/s² (Sec. IV-A, "experimentally determined"); no false-alarm or miss rates reported | Aggressive maneuvers and wind gusts also cause acceleration spikes, while soft or low-speed contacts stay below a*. The false-alarm rate is unknown and varies with platform, speed and wind. Slowing down near marks (C2) only helps if the detector still senses gentle contacts |
| L2 | Per-axis test \|a_x\| > a* or \|a_y\| > a* (Sec. IV-A) | A diagonal hit splits the acceleration between axes: 25 m/s² at 45° gives 17.7 m/s² per axis, so the detector misses it |
| L3 | Direction from raw acceleration, a_c = −a (Eqs. 1–4) | Commanded acceleration biases the estimated direction, recovery setpoint and mapped patch, especially while braking or turning |
| L4 | Permanent, top-priority marks: "the robot remembers all obstacles it ever collides with" (Sec. V-C) | Permanent marks retain static glass, but also leave phantom walls after people move, objects are removed or doors open. The map also preserves false detections from L1 |
| L5 | LiDAR evidence at the contact is ignored | A LiDAR return distinguishes visible obstacles, which are already mapped and may move, from invisible obstacles that need collision memory |
| L6 | Small, qualitative evaluation: 1 simulated world, 10 real trials | The evaluation provides no TPR, false alarms/hour, latency or direction-error metrics, baselines or statistics |

These limitations raise three questions. Can we give MAV collision detection a guaranteed false-alarm rate in place of a hand-tuned threshold? Does such a detector still sense the gentle, low-speed contacts that fall below the fixed threshold of [1]? Can the map retain invisible static obstacles while forgetting transient obstacles and false detections?

## 4. Proposed method and contributions

We will reimplement Air Bumper as baseline B1 in ROS 2 with PX4 SITL. This port is not a contribution. It includes the per-axis detector (a*, N), the sphere contact model c_c = Ĉ·l, the recovery setpoint p_r = (w·G/‖G‖ − (1−w)·Ĉ)·R_d with R_d = 2l sent directly as a PX4 offboard position setpoint, and permanent, lethal collision voxels in the map.

### C1: Model-aware, calibrated collision detection (L1–L3)

**(a) Residual signal.** We compute r(t) = a_IMU(t) − â(t), where â is the acceleration explained by the MAV's commands. To obtain â, we pass the commanded velocity/acceleration setpoints through a closed-loop response model of the PX4 controller, identified from collision-free flights, then rotate the predicted acceleration into the body frame and remove gravity. This removes the contribution of braking and turning (L1, L3). Model-based residuals are a standard tool for collision detection on manipulators [11]; we apply them to IMU-based detection on MAVs.

**(b) Two detection channels.** A slow contact produces no acceleration spike (L1), so C1 does not rely on spikes alone.

- The **impact** channel uses a window W = 0.1 s: the peak 3D residual norm ‖r‖, which removes the per-axis issue in L2, the peak jerk and the angular-rate residual.
- The **stall** channel uses a window W_s = 0.5 s: the deficit between commanded and measured velocity along the commanded direction and the growth of the position-tracking error. It detects an MAV that keeps pushing against an obstacle it cannot pass, which is how a gentle contact shows up; Air Bumper notes this effect but uses it only to motivate recovery [1, Sec. V-A].

A small, interpretable logistic regression maps each channel's features to a score s ∈ [0, 1]; it is trained on contacts from the training worlds of S1, S2 and S4, which cover impact speeds of 0.1–1.0 m/s. We also test s = ‖r‖ alone as an ablation. We do not relax the threshold for low speeds: every speed uses the same calibrated threshold, so any gain on gentle contacts must come from the features and not from extra false alarms.

**(c) Calibrated threshold.** Both channels make a decision every Δ = 0.1 s. For each channel we apply split conformal calibration [12], [13] to n collision-free decisions from the calibration worlds, setting τ̂ to the ⌈(n+1)(1−α)⌉-th smallest score.

- Under exchangeability, a new collision-free decision triggers with probability ≤ α. Each channel uses α/2, so by the union bound the expected number of false triggers is at most α·3600/Δ per hour, even though the windows overlap.
- An alarm event is the first trigger, followed by a 0.5 s lockout, so the false-alarm *event* rate is lower still.
- The core targets are 5 and 20 false alarms/h: for 5/h, α ≈ 1.4·10⁻⁴ and n ≥ 2/α ≈ 14,400 decisions (0.4 h of flight); we collect approximately 2 h in the S3 calibration worlds, whose gusts and maneuvers also set the stall threshold.
- Because the decisions are temporally correlated, we verify the rates empirically on the 10 h test set with exact Poisson 95% intervals (approximately 50 expected events at 5/h).

**(d) Residual-based estimation.** We compute the direction Ĉ from −r in place of −a, using azimuth and polar angle as in [1]. This removes the MAV's own acceleration from the direction estimate, recovery setpoint and mapped patch (L3).

### C2: Evidence-aware collision memory with forgetting (L4, L5)

**(a) LiDAR evidence.** When the detector triggers, we check LiDAR points in a ±10° cone around the contact direction and assign one of three classes. A *visible* contact has a return within contact distance + 0.15 m; the obstacle is already mapped and may be a person or moving object. An *invisible* contact has beams that pass beyond the contact point, as with glass. An *unseen* contact lies outside the vertical FOV, as with a stick hitting from below.

**(b) Decaying belief.** Each mark k stores its contact patch, hit count h_k and last-hit time t_k. Its belief decays as b_k(t) = exp(−(t − t_k)/τ_class), with τ_invisible = 600 s, τ_unseen = 60 s and τ_visible = 10 s. The visible-contact memory lasts long enough to prevent an immediate repeat hit; LiDAR observations cover the obstacle after that. We tune all three values on calibration worlds and run a sensitivity study. A new hit within 0.3 m merges with the existing mark, increments the hit count (h_k + 1) and resets t_k. Repeated contacts keep glass in memory, while memories of transient obstacles and false alarms fade.

**(c) Graded costs and speed limits.** The voxel cost is c = c_max·b_k, and a mark is lethal only if h_k ≥ 2. An unconfirmed mark has a high cost but remains passable, so a single mark cannot make the goal unreachable. Near decayed or unconfirmed marks, we limit the setpoint speed to v_safe. This is safe only if C1 detects contacts at that speed, which L1 shows a spike threshold cannot. Detection becomes easier as impact speed grows, while a slower contact is gentler. We therefore do not fix v_safe in advance: we set it to the **lowest** impact speed at which C1 reaches TPR ≥ 0.95 within 1 s at 5 false alarms/h in the low-speed study (E2 calibration split: at least 29 of 30 contacts per speed; we expect about 0.3 m/s). Near marks, the follower holds the speed at v_safe rather than below it, so a revisit hits at a speed that E2 has tested. A limit of 1.0 m/s would equal the cruise speed and change nothing, so if no speed up to 0.5 m/s meets this, we drop the speed limit and make invisible marks lethal at the first hit (h_k ≥ 1, as in B1); unseen and visible marks still decay, and E4 reports the cost of this fallback.

We will implement the method as Python (`rclpy`) nodes: `imu_residual`, `collision_detector`, `reaction`, `collision_memory` and `voxel_planner`. Memory only changes voxel costs and speed limits, so it can be added to any voxel-based planner.

We expect the following improvements over [1]: (1) a false-alarm rate set before deployment and verified on test worlds, with robustness to wind and aggressive maneuvers; (2) detection of diagonal and low-speed contacts, with the lowest reliably detected speed measured in E2; (3) smaller direction errors and more accurately placed recovery setpoints; (4) avoidance of phantom walls from transient obstacles and false alarms, at the cost of a small, measured increase in repeated collisions on static glass. RQ3 tests this trade-off.

## 5. Research questions and evaluation plan

- **RQ1 (Detection):** Does C1 achieve a higher true-positive rate (TPR) than Air Bumper's fixed per-axis threshold at the same false-alarm rate, across speeds and wind, and down to which impact speed does it detect contacts reliably? Does the calibrated rate hold on test worlds?
- **RQ2 (Estimation):** How much does residual-based estimation reduce direction error and improve recovery distance?
- **RQ3 (Memory):** Does C2 avoid phantom-wall failures with transient obstacles and false alarms, and how many repeat collisions on static glass does it add compared with permanent memory?
- **RQ4 (System):** Does the full system increase mission success, reduce crashes and shorten time-to-goal compared with the baselines?

Table III lists the configurations; the core compares B1, B2 and Ours. We split the plan into **core** experiments, which we commit to and which answer all four RQs, and **additional** experiments that we run only after the core is complete (Table IV). We will measure detection per collision event using ground truth from the cage contact sensor: TPR (exact binomial 95% intervals), false alarms per hour of collision-free flight (exact Poisson 95% intervals), empirical versus target false-alarm rate, detection latency and ROC-AUC. For estimation, we measure direction error (deg) and post-recovery distance to the obstacle (m).

**Table III. Baselines and ablations.**

| ID | Detection | Memory | Represents |
|---|---|---|---|
| B0 | none (LiDAR-only navigation) | none | Standard MAV stack, which crashes as in [1] Fig. 4b † |
| B1 | Air Bumper [1]: a* = 20 m/s² and a* re-tuned on calibration worlds | permanent, lethal | Primary paper |
| B2 | Oracle (cage contact sensor) | permanent | Perfect detection to isolate the effect of memory |
| B3 | C1 | permanent | C1 alone † |
| B4 | Air Bumper | C2 | C2 alone † |
| Ours | C1 | C2 | Full method |

† additional; all other rows are core.

Memory metrics are phantom volume (m³ of marked cost with no real obstacle, integrated over time), repeated collisions within 0.5 m of an earlier collision, and blocked-goal events. System metrics are mission success, crashes (attitude > 60° or uncommanded altitude loss), collisions per run, time-to-goal and node run time (< 5 ms per cycle).

**Table IV. Planned experiments.**

| # | Experiment | Data | RQ |
|---|---|---|---|
| | ***Core*** | | |
| E1 | Offline detection: ROC, TPR at matched false-alarm rate, B1 vs. C1, per speed and wind level | S1–S3 test logs | RQ1 |
| E2 | Low-speed contacts: TPR and latency vs. impact speed {0.1, 0.2, 0.3, 0.5, 1.0} m/s × 3 angles × 20 repeats (300 test contacts), B1 vs. C1 at 5 and 20/h; sets v_safe on the 150 calibration contacts | S4 | RQ1, RQ3 |
| E3 | Calibration validity: target {5, 20}/h vs. measured | 10 h collision-free test | RQ1 |
| E4 | Memory (closed loop, oracle detector): permanent vs. C2, 3 seeds | S1, S2 test | RQ3 |
| E5 | Full system: B1 vs. Ours at 1.0 m/s, 3 seeds | S1–S3 test | RQ4 |
| E6 | Estimation (offline, no extra flights): raw vs. residual direction; recovery distance | E1 logs | RQ2 |
| | ***Additional*** | | |
| A1 | Target 1/h on a ≥ 50 h test set; unseen gusts and maneuvers | S3 | RQ1 |
| A2 | Full grid B0–B4 vs. Ours × 3 speeds, more worlds | S1–S3 test | RQ4 |
| A3 | Ablations/sensitivity: τ, lethal-after-h, v_safe, LiDAR evidence, W, decay-only memory | Calibration worlds | RQ3, RQ4 |

The core needs approximately 23 h of simulated flight: 13 h collision-free in S3 (1 h of training data, 2 h calibration, 10 h test), 1 h for the 600 S4 contacts, 5 h of S1/S2 episodes for C1 training and E1, and 4 h for E4 and E5 (about 220 episodes of 60 s: 15 and 21 test worlds, 2 configurations, 3 seeds); E6 reuses the E1 logs. At a PX4 SITL real-time factor of about 1, three parallel containers finish this in one night (about 8 h).

Worlds are the unit of statistical analysis. We will report 95% bootstrap confidence intervals over worlds, McNemar tests for success/failure and Wilcoxon signed-rank tests for continuous metrics, with Holm correction. All hyperparameters, including the B1 threshold, will be tuned only on calibration worlds.

Simulated contacts and IMU readings are idealized. We add noise/bias and report results for each noise level. Temporal correlation makes the conformal guarantee approximate, so we also report the empirical false-alarm rate. We do not test sim-to-real transfer.

Before any data collection, we will check whether collision-only models are invisible to the Gazebo `gpu_lidar` sensor and whether the caged x500 survives contacts in SITL without flipping. If the first check fails, we will use a LiDAR visibility mask. If the second fails, we will tune contact stiffness and lower the speed range.

## 6. Team roles and individual contributions

Table V gives each member's role and deliverables.

**Table V. Team roles.**

| Member | Role | Responsibilities and deliverables |
|---|---|---|
| Egemen Çevik | Simulation, scenarios and experiments | Docker/ROS 2/PX4 SITL/Gazebo setup; caged x500 with LiDAR, IMU, contact sensor; invisible-obstacle models; S1–S4 generators; voxel map and planner; episode runner, ground-truth labels; contact trials for E2; batch runs of E5, A2 |
| Cumali Sarı | Detection and estimation (C1) | Air Bumper detector for B1; controller-response model, residual node, impact and stall channels, conformal calibration, residual-based direction; E1–E3, E6, A1; statistics |
| Ahmet Enes Çiğdem | Reaction and memory (C2) | Air Bumper recovery control and permanent memory for B1; collision-memory node, LiDAR evidence check, graded costs, v_safe speed limits; B3/B4 configs; E4, A3; figures |

Each member will write and present their own module. We will document contributions through per-member git history and a weekly `CONTRIBUTIONS.md`.

Timeline (core only): 7–13 Dec, PX4 SITL and ROS 2 running, simulator checks, S1–S4, voxel planner and B1; 14–20 Dec, data collection, controller-response model, C1, E1–E3; 21–27 Dec, C2 with v_safe from E2 (the C1 and C2 owners agree on the E2 result first), E4–E6 and statistics; 28–29 Dec, slides; 30 Dec, presentation. Additional experiments start only after the core is complete. If the core runs late, the fallback is B1 + C1 + E1–E3.

## References

[1] R. Wang, Z. Guo, Y. Chen, X. Wang, and B. M. Chen, "Air Bumper: A collision detection and reaction framework for autonomous MAV navigation," in *Proc. IEEE ICRA*, 2024, pp. 15735–15741, doi: 10.1109/ICRA57147.2024.10611410.
[2] R. Wang et al., "Air Bumper," GitHub repository, 2024. https://github.com/ryrobotics/air_bumper
[3] C. Ye, G. de Croon, and S. Hamaza, "Whisker-based tactile flight for tiny drones," *Nature Communications*, 2025 (arXiv:2510.03119).
[4] Y. Ren, Y. Cai, H. Li, N. Chen, F. Zhu, L. Yin, F. Kong, R. Li, and F. Zhang, "A survey on LiDAR-based autonomous aerial vehicles," *IEEE/ASME Trans. Mechatronics*, 2025, doi: 10.1109/TMECH.2025.3599633.
[5] N. Mohammad, J. Higgins, and N. Bezzo, "A GP-based robust motion planning framework for agile autonomous robot navigation and recovery in unknown environments," in *Proc. IEEE ICRA*, 2024, pp. 2418–2424, doi: 10.1109/ICRA57147.2024.10610382.
[6] B. He, G. Chen, W. Wang, J. Zhang, C. Fermüller, and Y. Aloimonos, "Interactive-FAR: Interactive, fast and adaptable routing for navigation among movable obstacles in complex unknown environments," in *Proc. IEEE/RSJ IROS*, 2024, pp. 5402–5409, doi: 10.1109/IROS58592.2024.10802169.
[7] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Science Robotics*, vol. 7, no. 66, eabm6074, 2022.
[8] L. Meier, D. Honegger, and M. Pollefeys, "PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms," in *Proc. IEEE ICRA*, 2015, pp. 6235–6240.
[9] N. Koenig and A. Howard, "Design and use paradigms for Gazebo, an open-source multi-robot simulator," in *Proc. IEEE/RSJ IROS*, 2004, pp. 2149–2154.
[10] P. F. Felzenszwalb and D. P. Huttenlocher, "Distance transforms of sampled functions," *Theory of Computing*, vol. 8, pp. 415–428, 2012.
[11] S. Haddadin, A. De Luca, and A. Albu-Schäffer, "Robot collisions: A survey on detection, isolation, and identification," *IEEE Trans. Robot.*, vol. 33, no. 6, pp. 1292–1312, 2017.
[12] V. Vovk, A. Gammerman, and G. Shafer, *Algorithmic Learning in a Random World*. Springer, 2005.
[13] A. N. Angelopoulos and S. Bates, "Conformal prediction: A gentle introduction," *Found. Trends Mach. Learn.*, vol. 16, no. 4, pp. 494–591, 2023.
