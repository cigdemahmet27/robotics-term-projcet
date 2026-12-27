# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project status

This is the term project for YZV406E Robotics (Prof. Dr. Sanem Sarıel, Fall 2026–27). It is a **research repo at the proposal stage**: our own code starts in `03_code/` (ROS 2; so far recovery + collision memory with a Gazebo demo); `02_baseline_code/` holds the original (upstream) Air Bumper code. Topic: failure detection & recovery for aerial-robot (MAV) navigation (ROS 2 + PX4 SITL + Gazebo). `README.md` holds the folder map and reading order. Update this file once an implementation exists.

Primary paper (decided 10.11.2026): **Air Bumper** (Wang et al., ICRA 2024). The team confirmed it after the round-1 feedback (06.12.2026); the other papers and the archive (GP direction, Sentinel options) were removed and remain only in the git history.

Layout:
- `00_course/`: `Project Proposal Guidelines.pdf` (the **authoritative source**; read it with `pdftotext`) and `requirements_summary.md`.
- `01_papers/`: the primary paper only: `Air_Bumper_ICRA2024.pdf` and its explanation `Air_Bumper_ICRA2024.md`. Venue and year were verified from the PDF.
- `02_baseline_code/`: the official Air Bumper code (ROS 1 Noetic, C++, GPLv3), copied from `ryrobotics/air_bumper` and `ryrobotics/Collision-Aware-GIE-Mapping` without git history. `UPSTREAM.md` holds the source commits; **record every change to these files in its change table** (GPLv3). `README.md` maps paper sections to files. It runs only in Docker (Ubuntu 20.04 + CUDA 11.8; the host is Ubuntu 26.04). `docker/` is Egemen's CPU image, `docker_nvidia/` the CUDA one with the caged drone (full demo runs).
- `03_code/`: our ROS 2 Jazzy + Gazebo Harmonic code (package `bump_memory`), run through the course's pixi environment. `./ros.sh build`, `./ros.sh test`, `./demo.sh record door|detour`, `./demo.sh live c2 door`. Pure logic is in `bump_memory/core/` (unit-tested, no ROS). The planner, low-level control and worlds are temporary stand-ins; PX4 is not connected yet. E4 (permanent vs. C2) is done with these stand-ins; protocol, results and limits are in `03_code/E4.md` (τ_invisible = 240 s). **All experiment results (E1–E6): `03_code/EXPERIMENTS.md`.** `03_code/README.md` lists the interfaces and the differences from the proposal. **Working on C1 (Cumali's detector)? Read `03_code/C1_HANDOFF.md` first**: open problems, a tested patch, checks and next steps; flight logs are in `03_code/detector_data/logs/`.
- `04_proposal/`: `00_Template_and_Checklist.md` (homework analysis, section template, to-do list) and `Proposal_AirBumper.md` (the submission text, single source of truth). Plan (**aerial robot only**, the team rejected a ground-robot version): ROS 2 Jazzy + PX4 SITL (uXRCE-DDS) + Gazebo Harmonic, caged x500 quadrotor with a Mid-360-like 3D LiDAR; own Python voxel map + EDT + A* planner; glass = collision-only models. C1 = residual-based (IMU minus PX4-command-explained acceleration), conformal-calibrated collision detection, residual-based direction. C2 = LiDAR-evidence-aware, decaying collision memory as graded voxel costs + speed limits. Baseline B1 = Air Bumper reimplemented in ROS 2. **Round-1 TA feedback** (3 points: split core/additional experiments, reference Tables I–V in the text, prove C1 detects gentle 0.3 m/s contacts) is in `04_proposal/TA_Feedback_Round1.md`; the round-2 revision (06.12.2026) addresses all three: Table IV has Core E1–E6 / Additional A1–A3, C1 has impact + stall channels, the C2 speed limit v_safe = the lowest speed C1 detects reliably in E2. It is merged with Cumali's separate draft; only the final version is kept, older drafts are in the git history.
- `05_plan/Project_Plan.md`: the plan from the proposal to the 30.12 presentation (tasks per member following Table V, gates G1–G3, demos D1–D6, slide outline). It is built on the proposal; keep the two consistent.
- `06_report/`: the final report (IEEE conference LaTeX, `main.tex`); red `\todo{owner}{...}` notes mark what each member still has to write. `06_slides/` is a local draft, not in git.
- `GLOSSARY.md`: definitions of terms.

## Final deliverables (⚠️ submission closes 28.12.2026 at 08:00)

Full list and checklist: `00_course/final_deliverables.md`. Report PDF in the IEEE conference LaTeX template, **5–8 pages**, with nine required sections (Team Roles and Individual Contributions is mandatory and must be detailed); presentation video of **max 7 minutes** with all members speaking (YouTube link in a `.txt`); slides as PDF; code as one `.zip`. Every member must be able to explain the implementation in the Q&A. No extensions or late submissions.

## Hard constraints from the guidelines (proposal)

- **Deadlines (guidelines updated 05.11.2026):** first-round proposal is due **10.11.2026**. Not submitting a draft means a VF grade. Round 1 may come back with revision requests, which must be made in round 2 (no date announced yet). Presentations are on 30.12.2026. Late submissions are not accepted, and only one group member submits. The PDF overrides any older announcements.
- **Length:** max 4 pages, plus 1 page for references.
- **Primary paper:** an original research paper (not a survey, review, or tutorial), well-cited, published **2024–2026**, from the approved conference/journal list in the PDF. Always **verify the venue and year of any new paper** against the PDF's list.
- **Required proposal sections, in this order:** Title; Problem Description & Primary Reference Paper; Environment, Benchmark, or Dataset; Challenges & Limitations; Proposed Method & Novel Contributions; Research Questions & Evaluation Plan; Team Roles & Individual Contributions; References. Use one consistent citation style throughout.
- **The project must go beyond reimplementation:** it has to identify a limitation of the primary paper and propose a potentially effective solution (the updated PDF dropped the word "novel"). The evaluation needs research questions, baselines, metrics, and planned experiments. Ablations are no longer required, but include them anyway.
- Each team member needs distinct, documented responsibilities.
- A physical robot is not required. Simulation (MuJoCo, PyBullet, LIBERO, robosuite, and similar) and public benchmarks are acceptable.

## Working notes

- Written documents are Markdown, and the tables use emoji status markers (✅ ⚠️ ❌ ⭐). Keep new documents in the same style and place them in the numbered folders.
- When the method changes, update `04_proposal/Proposal_AirBumper.md` **and** the checklist in `04_proposal/00_Template_and_Checklist.md` together.
- The graders are specialists in failure detection and recovery, so methods and evaluation in that area need to be rigorous.
