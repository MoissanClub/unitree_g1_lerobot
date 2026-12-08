# Provenance and troubleshooting

## Evidence boundaries

The original session records qualitative Quest Pro → XRoboToolkit → G1-29
MuJoCo arm response and about three seconds of video, inaccurate pose mapping,
and `ValueError: Seed exceeds joint limits`. The integration worktree was dirty
and its exact pre-run patch was not preserved. Integration `dcdc0d1` and plugin
`5017cc3` are post-run repeat candidates with telemetry/seed improvements.

The seed fix clips finite measured limit excursions up to 0.05 rad, reports them,
and rejects larger ones. It does not solve controller/body/workspace/palm
calibration. Collecting anchors is not solving transforms. This skill does not
implement later calibration branches, G1-23, physical G1, CloudXR equivalence or
a full historical dependency lock.

At this pin, the standard plugin's `is_calibrated` returns true and `calibrate()`
is a no-op. That flag is not geometric calibration evidence. The lab supervisor
composes source, guard and retargeter directly.

## Code map

| Location | Responsibility |
| --- | --- |
| Integration `lab/g1_vr/` | Five wrappers and shared configuration/handoff |
| Integration `tools/install_g1_vr_sim.py` | Scientific stack, LeRobot, model and graphics checks |
| Integration `tools/run_supervised_g1_29_vr.py` | Native simulator/viewer/source/video assembly and logging |
| Integration `unitree_g1_lerobot/xr/supervised_g1_29.py` | Source → guard → retargeter → simulator |
| Integration `tools/quest_video_sender.py` | X11/NVENC and Quest protocol |
| Plugin `xr/xrobotoolkit.py` | SDK, pose normalization and freshness |
| Plugin `interaction.py` | Freshness/re-grip guard |
| Plugin `retargeting.py` | G1 adapter and seed clipping |
| LeRobot `robots/unitree_g1/g1_xr_control.py` | Controller-to-end-effector target construction |
| LeRobot `robots/unitree_g1/g1_cartesian_control.py` | FK/IK and limits |

Plugin paths are beneath `src/lerobot_teleoperator_g1_vr`; LeRobot paths beneath
`src/lerobot`. Use manifest SHAs. Runtime code is not in the labbook. Current
feature/main branches are not interchangeable with this five-script checkpoint.

## Troubleshooting

| Symptom | Next check |
| --- | --- |
| Wrong OS/architecture | Use Ubuntu 24.04 x86_64 or a separately reviewed profile |
| Unowned workspace/wrong source pin | Preserve it and use a new dedicated workspace |
| Interrupted install | Inspect logs/receipts; directory existence is not completion |
| Download hash mismatch | Resolve provenance/download failure; never bypass hash |
| SDK import fails | Python 3.12, SDK 1.1.0, appended site-packages |
| Pinocchio/CasADi errors | Exact interpreter/import origins; avoid mixed pip kinematics |
| Qt service error | Clean desktop shell and specific library error |
| WORKING but zero/stale | Head/Controller/Send, pairing, reconnect and actual device/pose changes |
| First trace passes, second fails | Preserve both; reopen/reconnect app and use new label |
| Fresh input but no engagement | Side grip, initial release and re-grip after recovery |
| Wrong direction/pose | Inspect XR→end-effector mapping before IK |
| Seed overshoot persists | Verify plugin pin/import; excursions beyond 0.05 rad intentionally fail |
| Viewer failure | Actual local display/graphics independently of headset |
| Black video with tracking | TCP 13579/12345, ZEDMINI/Listen, X11/capture region/NVENC |
| Completed process without motion | Source-state/engagement and human observations |
| Missing final JSON | Flushed JSONL and backend exception; retain partial result |

## Primary sources

- [Session](https://github.com/davidwei/robotics-labbook/blob/main/sessions/2026-11-17-g1-29-xrobotoolkit-simulation/session.md)
- [Provenance](https://github.com/davidwei/robotics-labbook/blob/main/sessions/2026-11-17-g1-29-xrobotoolkit-simulation/session.yaml)
- [Pinned lab workflow](https://github.com/MoissanClub/unitree_g1_lerobot/blob/dcdc0d13ff77fa9d0bda2a0e526b59f956242a6d/lab/g1_vr/README.md)
- [Installer](https://github.com/MoissanClub/unitree_g1_lerobot/blob/dcdc0d13ff77fa9d0bda2a0e526b59f956242a6d/tools/install_g1_vr_sim.py)
- [Plugin workflow](https://github.com/MoissanClub/lerobot_teleoperator_g1_vr/blob/5017cc3cf521b32ca01b4f7b9abb2fe20de0c473/docs/g1-29-simulation-workflow.md)
- [Native setup](https://github.com/davidwei/robotics-labbook/blob/main/experiments/EXP-20261115-001/procedure.md)
- [Video procedure](https://github.com/davidwei/robotics-labbook/blob/main/experiments/EXP-20261116-001/procedure.md)
- [Quest UI](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client-Quest/blob/07a28333341629008187e988b73b48bced316092/README.md)
- [Quest 1.0.1 release](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client-Quest/releases/tag/v1.0.1)
- [PC Service 1.0.0 release](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/tag/v1.0.0)
- [Miniforge 26.9.4-2 release](https://github.com/conda-forge/miniforge/releases/tag/26.9.4-2)

Artifact hashes and model/source identities are in `assets/pins.json`. Record
newly resolved packages and installation results. Source review, dry runs,
helper tests and historical observations do not establish a new workstation pass.
