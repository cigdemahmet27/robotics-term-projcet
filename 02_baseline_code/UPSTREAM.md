# Upstream sources and our changes

The two folders here are copies of the official Air Bumper code [1]. They are licensed under **GPLv3**, and each keeps its original `LICENSE`. We copied the files without the upstream git history so that the whole team can edit them in this repo.

| Folder | Upstream | Commit | Date | License |
|---|---|---|---|---|
| `air_bumper/` | https://github.com/ryrobotics/air_bumper | `6f1b21c99de350fffb33c6b61993b570575fedca` | 2024-09-05 | GPLv3 |
| `Collision-Aware-GIE-Mapping/` | https://github.com/ryrobotics/Collision-Aware-GIE-Mapping | `cd5cb4ec49e69a7a3c7a9683231ebee7521d0793` | 2024-09-05 | GPLv3 |

To see the original code, compare with the upstream repository at the commit above.

## Our changes (GPLv3 §5a: modified files are listed here)

| Date | File(s) | Change | Why |
|---|---|---|---|
| 2026-12-12 | `Collision-Aware-GIE-Mapping/lib/*_nx_*` | Deleted the 4 prebuilt Jetson (`nx`) CUDA libraries | Nobody on the team uses a Jetson; it saves space. The x86 (`pc`) libraries are kept |

Later fixes for running on our machines (CUDA arch, library linking, the PX4 bridge node) are added to this table in the commit that makes them.

[1] R. Wang, Z. Guo, Y. Chen, X. Wang, and B. M. Chen, "Air Bumper: A collision detection and reaction framework for autonomous MAV navigation," in *Proc. IEEE ICRA*, 2024, pp. 15735–15741.
