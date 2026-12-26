# YZV406E Robotics: Term Project Research Repo

**Topic:** Robot Failure Detection & Recovery for aerial-robot (MAV) navigation
**Primary paper:** ⭐ *Air Bumper* (Wang et al., ICRA 2024): IMU-based collision detection, reaction and collision-aware mapping
**Title:** *Bump Once, Remember Wisely: Calibrated Collision Detection and Forgetting Memory for Aerial Robots Among Invisible Obstacles*
**Team:** Egemen Çevik, Cumali Sarı, Ahmet Enes Çiğdem
**Course:** YZV406E Robotics, Prof. Dr. Sanem Sarıel, Fall 2026–27
**Status:** 📚 Proposal stage; original Air Bumper code copied into `02_baseline_code/` (12.12.2026), our own ROS 2 code started in `03_code/` (25.12.2026)

| Date | Milestone |
|---|---|
| **10.11.2026** | ⚠️ Round-1 proposal deadline (missing it = VF grade) |
| 06.12.2026 | ✅ TA feedback on round 1 received → [`04_proposal/TA_Feedback_Round1.md`](04_proposal/TA_Feedback_Round1.md) |
| 06.12.2026 | ✅ Round-2 revision written (core/additional split, Tables I–V cited, low-speed detection); merged with Cumali's draft; Egemen's review pending |
| TBA | Round-2 (revised) proposal submission |
| **30.12.2026** | Project presentation |
| ⚠️ **28.12.2026, 08:00** | **Final submission closes:** report (5–8 pages), video (max 7 min), slides, code → [`00_course/final_deliverables.md`](00_course/final_deliverables.md) |

---

## 🗺️ How to read this repo (suggested order)

| Step | Read | Why |
|---|---|---|
| 1 | [`00_course/requirements_summary.md`](00_course/requirements_summary.md) | What the instructor wants from us |
| 2 | [`04_proposal/00_Template_and_Checklist.md`](04_proposal/00_Template_and_Checklist.md) | ⭐ What each proposal section needs, and what is still left to do |
| 3 | [`01_papers/Air_Bumper_ICRA2024.md`](01_papers/Air_Bumper_ICRA2024.md) | ⭐ The primary paper explained |
| 4 | [`04_proposal/Proposal_AirBumper.md`](04_proposal/Proposal_AirBumper.md) | ⭐ The full proposal text we submit (≤ 4 pages + 1 page refs) |
| 5 | [`04_proposal/TA_Feedback_Round1.md`](04_proposal/TA_Feedback_Round1.md) | ⚠️ TA feedback to address in round 2 |
| 6 | [`05_plan/Project_Plan.md`](05_plan/Project_Plan.md) | ⭐ Plan from the proposal to the presentation: who builds what, timeline, demos |
| 7 | [`02_baseline_code/README.md`](02_baseline_code/README.md) | The original Air Bumper code: where each part of the paper is, and how the code differs from it |
| 8 | [`06_report/README.md`](06_report/README.md) | ⭐ Final report template: who writes which section |
| — | [`GLOSSARY.md`](GLOSSARY.md) | Any unknown term, explained simply |

## 📁 Folder structure

```
Term_projcet/
├── README.md                     ← you are here
├── GLOSSARY.md                   ← terms explained (A–Z)
├── CLAUDE.md                     ← notes for the AI assistant (you can ignore it)
│
├── 00_course/                    ← what the teacher wants
│   ├── Project Proposal Guidelines.pdf
│   └── requirements_summary.md
│
├── 01_papers/                    ← the primary paper
│   ├── Air_Bumper_ICRA2024.pdf   ⭐ original PDF
│   └── Air_Bumper_ICRA2024.md    ⭐ explained
│
├── 02_baseline_code/             ← original Air Bumper code (ROS 1, GPLv3), basis for baseline B1
│   ├── README.md                 ⭐ paper ↔ code map, code-vs-paper differences
│   ├── UPSTREAM.md               ← source commits + list of our changes
│   ├── air_bumper/               ← detection, recovery, PX4 SITL world
│   └── Collision-Aware-GIE-Mapping/  ← GPU voxel map with collision marks
│
├── 03_code/                      ← our ROS 2 code (recovery + collision memory, Gazebo demo)
│   ├── README.md                 ⭐ how to run the demo, interfaces for the other modules
│   ├── C1_HANDOFF.md             ⭐ what is left to do on C1 (Cumali), with a tested patch
│   ├── detector_data/            ← recorded flights and logs for C1/B1
│   └── demo/                     ← recorded demo videos
│
├── 04_proposal/                  ← what we submit
│   ├── 00_Template_and_Checklist.md  ← ⭐ homework analysis + section template + to-do list
│   ├── Proposal_AirBumper.md         ← ⭐ the proposal text (Markdown copy)
│   ├── Proposal_AirBumper.pdf        ← ⭐ the submitted PDF
│   ├── TA_Feedback_Round1.md         ← TA feedback + what we changed
│   └── latex/                        ← LaTeX source of the PDF
│
└── 05_plan/                      ← how we get from the proposal to the presentation
    └── Project_Plan.md           ⭐ tasks per member, gates, demos, slide outline
```

## 🧭 The project in 30 seconds

1. **The problem:** a robot's LiDAR can't see glass, and can't see things coming from its blind spot. So collisions will happen.
2. **The primary paper (Air Bumper)** detects a collision from an IMU spike (fixed threshold 20 m/s²), bounces away, and draws the obstacle into the map **forever**.
3. **Its weaknesses:**
   - The fixed threshold gives an unknown number of false alarms and misses (e.g., the drone's own braking, wind gusts, diagonal hits).
   - Permanent marks turn people, moved carts, opened doors and false alarms into **phantom walls**.
   - There are no detection statistics.
4. **We will:**
   - **(C1)** detect collisions from the *unexpected* acceleration (measured minus what the robot's own commands explain), with a threshold **calibrated** to a chosen false-alarm rate.
   - **(C2)** use a collision memory that **checks the LiDAR** (glass or a visible object?), **fades over time** unless the obstacle is hit again, and slows the robot near uncertain spots instead of blocking them.
5. **We test it** on a **caged quadrotor drone (as in the paper)** with PX4 SITL + ROS 2 + Gazebo, in generated worlds with glass, moving/removed obstacles, and wind gusts. Zero cost, no real robot.

## 🏷️ Conventions

- Status markers: ✅ done/verified · ⚠️ needs attention · ❌ not available · ⭐ important
- Citations use IEEE style, `[n]`, numbered as in `04_proposal/Proposal_AirBumper.md`.
- Other papers (e.g., the GP and Interactive-FAR papers) appear only as related-work citations in the proposal; their files were removed on 06.12.2026 and remain in the git history.
