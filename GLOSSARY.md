# Glossary (A–Z)

Short, plain-language definitions of the terms used in the proposal and the Air Bumper notes.

| Term | Meaning |
|---|---|
| **A\*** | Grid/graph shortest-path search guided by an estimate of the remaining distance |
| **Ablation** | An experiment that removes or changes one part of the method to measure its contribution |
| **Admissible heuristic** | An A* estimate of remaining cost that never overestimates, so A* stays optimal |
| **AMR** | Autonomous Mobile Robot |
| **AUROC / AUPRC** | Area under the ROC / precision-recall curve. Summarizes detector quality over all thresholds |
| **Bernoulli variable** | A random variable that is 1 with probability p and 0 otherwise |
| **Body frame / world frame** | Coordinate axes attached to the robot vs fixed to the world |
| **Calibration (statistical)** | Making a score/threshold mean what it claims (e.g., "5% false alarms" really gives ~5%) |
| **Conformal prediction** | A distribution-free method to choose thresholds/sets with guaranteed error rates, using a held-out calibration set |
| **Cost-to-go** | The remaining path cost from a point to the goal |
| **Costmap** | A grid of traversal costs (free, inflated, lethal, unknown) used by the planner |
| **EDT** | Euclidean Distance Transform: the distance to the nearest obstacle for every cell |
| **Exchangeability** | A statistical assumption behind conformal guarantees: the data order doesn't matter (like i.i.d.) |
| **False alarm / miss** | The alarm fires without a failure (false positive) / a failure happens without an alarm (false negative) |
| **Feature** | A number computed from raw data that is fed to a model |
| **Gazebo (Harmonic)** | Open-source robot simulator. Harmonic is the version paired with ROS 2 Jazzy |
| **Hysteresis** | Different thresholds to turn ON and OFF, preventing flickering |
| **IMU** | Inertial Measurement Unit (accelerometer + gyroscope) |
| **LiDAR** | A laser range sensor. 2D = one horizontal ring of distances; 3D (e.g., Livox Mid-360) = many rings over a vertical field of view |
| **MAV** | Micro Aerial Vehicle (a small drone) |
| **McNemar / Wilcoxon test** | Paired statistical tests for binary outcomes / continuous values |
| **MPC** | Model Predictive Control: repeatedly optimize the next few seconds and apply the first step |
| **Occlusion** | Something hidden behind another object, invisible to the sensor |
| **Occupancy grid** | A map of cells marked free / occupied / unknown |
| **Odometry** | An estimate of the robot's own motion/pose over time |
| **OOD** | Out-of-distribution: test conditions unlike the training data |
| **Receding horizon** | Plan a short window ahead, execute a bit, re-plan, repeat |
| **ROS 2 (Jazzy / Lyrical)** | Robot Operating System 2. Jazzy = LTS for Ubuntu 24.04; Lyrical = LTS for Ubuntu 26.04 |
| **rosbag2 / mcap** | ROS 2 recording format for logged topics |
| **SDF** | Simulation Description Format (Gazebo world/model files) |
| **Sim-to-real** | Training in simulation and deploying on a real robot |
| **SLAM** | Simultaneous Localization And Mapping (e.g., Gmapping, slam_toolbox) |
| **TPR / FPR** | True positive rate (recall) / false positive rate |
