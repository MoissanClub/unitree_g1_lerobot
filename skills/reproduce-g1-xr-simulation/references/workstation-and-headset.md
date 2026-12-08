# Workstation and headset setup

## Contents

1. Target and prerequisites
2. Workspace installation
3. Native service and Quest app
4. Network and display
5. Human actions and resume

## 1. Target and prerequisites

Use Ubuntu 24.04 x86_64, a working NVIDIA driver, local X11 graphics and audible
speakers. The recorded hardware was Quest Pro with two Touch Pro controllers and
two RTX 5090s. Two GPUs are not an established minimum. The shared installer
requires NVIDIA Vulkan/CUDA/EGL graphics; video requires FFmpeg NVENC. Reserve
installation space plus at least 5 GiB for evidence.

Run helpers with Python 3.11+; Ubuntu 24.04 system Python is 3.12. Execute setup on
the actual workstation, not a cloud editor or SSH session without the intended
desktop. Use a clean shell for PC Service to avoid Conda Qt/library environment
contamination. USB/ADB installs the app; tracking/video use the LAN.

`install-system` installs ordinary Ubuntu tools and graphics/Qt runtime libraries
from `assets/pins.json` and requires sudo. Drivers, developer-mode account setup,
firewall rules and LAN changes remain explicit host/operator work. Resolve the
specific reported dependency; do not disable security or replace drivers blindly.
The helper uses `sudo -n` and stops if credentials are unavailable. The operator
can run `sudo -v` and rerun the blocked package subcommand in a local terminal;
password entry stays with the operator. Follow the printed setup log while a
long installer runs, and keep only one installation process per workspace.

## 2. Workspace installation

Use a dedicated empty directory or a workspace owned by this helper. The layout
contains pinned integration/plugin checkouts, the integration's
`.vr-sim/clean-install-verification/{lerobot,env,assets}`, an isolated `xrbt-sdk`
venv, verified native downloads, logs and installation receipts.

`bootstrap.py install` provisions the workspace. It can install checksum-pinned
Miniforge privately when a conda executable is not selected. This Miniforge pin
is packaging tooling selected for this skill, not a recorded component of the
old experiment. Save the actual transitive Python/NumPy resolution.

The integration installer prepares the pinned G1 model/meshes, installs the
shared Isaac Teleop/CloudXR dependencies and runs graphics checks. Its printed
CloudXR launch command is not this profile's command. Do not accept an unrelated
CloudXR EULA to proceed.

Install the VR plugin with `--no-deps`. Keep SDK 1.1.0 in its own Python 3.12 venv.
The plugin appends SDK site-packages so they do not replace the scientific stack.
Avoid LeRobot's separate pip `kinematics` extra in this conda Pinocchio environment.

Resume using receipts/provenance. A directory alone is not a completed install.
Inspect partial environments or choose a new workspace instead of overwriting
them. Never reuse unrelated checkouts solely because their names match.

## 3. Native service and Quest app

Verify native downloads against `assets/pins.json`. Use its Ubuntu 24.04 amd64
service package only on that OS/architecture.

For the headset:

1. Have the operator enable developer mode and accept USB debugging.
2. Read `adb devices -l` and select the exact intended serial.
3. Run `bootstrap.py install-headset --workspace ... --quest-serial ...`.
4. Confirm Quest Pro, app 1.0.1, and two paired/charged controllers.
5. Open XRoboToolkit-Quest.

On authorization/signature errors, inspect and preserve the app. Never uninstall
automatically or select a different device.

Check whether PC Service already runs:

```bash
pgrep -af RoboticsServiceProcess
```

If the intended instance is absent, start it:

```bash
bash /opt/apps/roboticsservice/runService.sh
```

The launcher backgrounds its process; a returned prompt is normal. Verify TCP
listeners 60061 and 63901. Stop only the experiment's intended service instance
when requested.

## 4. Network and display

Use the desktop LAN IPv4 reachable from Quest, not historical lab addresses,
localhost or an unrelated VPN address.

| Connection | Direction | Endpoint |
| --- | --- | --- |
| Head/controller tracking | Quest → desktop | Desktop TCP 63901 |
| SDK | Desktop Python → PC Service | 127.0.0.1:60061 |
| Discovery | PC Service → Quest | UDP 29888 destination |
| Video request | Quest → desktop | Desktop TCP 13579 |
| H.264 stream | Desktop → Quest | Quest TCP 12345 |

Manual entry bypasses discovery, not reachability/client isolation. Keep local
SDK access local. Inspect `ip -brief address`, routing and logs instead of
assuming interface addresses. Tracking and video use separate connections.

Configure with simulator stopped:

| UI setting | Value |
| --- | --- |
| Tracking → Head / Controller | On / On |
| Tracking → Hand / Body Tracking | Off / Off |
| Switch w/ A Button | Off |
| Data & Control → Send | On for capture/live |
| Remote Vision → Listen | Off until live video sender is ready |
| Data Collection → Record | Off; desktop tools record evidence |

Select the discovered PC or Network → PC Service → Enter; use bare IPv4.
`WORKING` indicates a socket, not fresh input. Require changing same-side poses
and correct grips. Keep thumbsticks centered.

Use X11 and the actual `DISPLAY`. The sender captures upper-left 1920×1080; put
the viewer in that region and ensure the desktop is large enough. XWayland's
`DISPLAY` alone is not capture evidence. Inspect the actual received image.

For video select Camera/Remote Vision → ZEDMINI → Listen, enter desktop IPv4 and
confirm. No ZED camera/Orin is involved; the selection identifies the receiver
protocol. The sender duplicates a desktop image into both eyes: monoscopic video,
not calibrated stereo or head-tracked rendering. Check `OPEN_CAMERA`, callback
connection and actual frames in the sender log.

## 5. Human actions and resume

Finish machine preparation before asking for headset readiness. Explain the
next actions beforehand, use an observer on the first attempt and verify audio.
The helper's 30-second donning interval allows reconnect/video setup; record the
change from the original 10 seconds.

The recorder connects to PC Service before its gate; it does not prove that the
Quest device appeared. After sleep/reconnect, require fresh input. Reopen the
Quest app when connected service yields a missing device or zero/stale samples.
Use a new label for failed retries. Never run another SDK probe concurrently.
Do not automatically acknowledge `wearing the headset now` or `headset off`.
