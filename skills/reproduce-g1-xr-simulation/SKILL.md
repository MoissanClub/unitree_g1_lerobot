---
name: reproduce-g1-xr-simulation
description: Install the pinned Ubuntu dependencies and reproduce the Meta/Oculus Quest Pro plus XRoboToolkit G1-29 MuJoCo simulation experiments. Use for a fresh engineer workstation, resuming a verified installation, recording or replaying controller traces, running the guided live control/video test, and diagnosing or reporting reproduction failures. Keep this historical simulation profile separate from later calibration branches and physical robots.
---

# Reproduce G1 XR Simulation

Use the native XRoboToolkit Quest app, desktop PC Service, Moissan VR plugin, and
pinned LeRobot native MuJoCo backend. Reproduce the November 17, 2026 post-run
candidate: integration `dcdc0d1`, plugin `5017cc3`, LeRobot `d5e400bc`.
Read full source identities, artifact hashes and script names from
[assets/pins.json](assets/pins.json); never substitute moving branch tips.

## Resolve the execution target

1. Locate this skill directory and set `G1_SKILL` to its absolute path. Use its
   bundled helpers rather than regenerating installation commands.
2. Choose a dedicated workspace, normally `$HOME/g1-xr-reproduction`, and set
   `G1_WORKSPACE` to that absolute path. Reuse only an owned workspace whose state
   and exact source identities pass the helper checks. Preserve existing user
   checkouts and partially installed environments.
3. Execute installations and experiments on the actual Ubuntu 24.04 x86_64
   simulation workstation. A cloud editor without NVIDIA graphics, X11, audio or
   the headset can prepare/check the skill, but cannot establish experiment
   acceptance. Do not install native packages on an incompatible host.
4. Establish whether the request is planning, installation, capture, replay,
   live operation or diagnosis. Continue work already authorized by that request.
   Ask only for missing choices that cannot be observed, privileged actions the
   environment blocks, and actual operator readiness. Do not repeatedly ask for
   permission to carry out the requested setup.

Read [workstation-and-headset.md](references/workstation-and-headset.md) before
native installation or headset use, and
[experiment-protocol.md](references/experiment-protocol.md) before capture/live
operation. Use [provenance-and-troubleshooting.md](references/provenance-and-troubleshooting.md)
for evidence interpretation, source locations and failed stages.

## Install and verify dependencies

Start with the read-only plan, which prints actions without downloading or
changing the machine:

```bash
python3 "$G1_SKILL/scripts/bootstrap.py" plan --workspace "$G1_WORKSPACE"
```

For a requested fresh installation, execute the required stages:

```bash
python3 "$G1_SKILL/scripts/bootstrap.py" install-system --workspace "$G1_WORKSPACE"
python3 "$G1_SKILL/scripts/bootstrap.py" install --workspace "$G1_WORKSPACE"
python3 "$G1_SKILL/scripts/bootstrap.py" install-service --workspace "$G1_WORKSPACE"
```

Use `--dry-run` to inspect an installation stage. Use `--conda` with an existing
conda executable when deliberately reusing it; otherwise the helper can provision
a private, checksum-verified Miniforge. Let the helper maintain ownership,
completion receipts, logs and dependency records. Resume only verified completed
work. Inspect a reported partial environment; do not reset/delete it or mark it
complete merely because its directory exists.

Long installers write a command log under `setup-logs`. Keep the original
process running and inspect that log for progress; do not start a second install.
Privileged package commands use `sudo -n` so hidden password prompts cannot hang.
If authorization is missing, have the engineer run `sudo -v` and the blocked
subcommand in their local terminal. Never request or collect their password.

The shared simulation installer also installs Isaac Teleop/CloudXR dependencies
and performs its graphics checks. Continue with this skill's XRoboToolkit stages
after it finishes. Do not execute its printed CloudXR launcher or accept an
unrelated EULA as part of this profile. Keep the existing working GPU driver;
this helper does not manage drivers or firewall policy.

Select the actual Quest Pro serial from `adb devices -l`, after the operator
enables developer mode and accepts USB debugging. Never select an arbitrary
first device or silently uninstall an existing app:

```bash
python3 "$G1_SKILL/scripts/bootstrap.py" install-headset \
  --workspace "$G1_WORKSPACE" --quest-serial "$QUEST_SERIAL"
```

Start one intended PC Service instance from a clean desktop shell when absent,
using `/opt/apps/roboticsservice/runService.sh`. Configure app tracking and the
LAN address using the reference. Then inspect the workstation:

```bash
python3 "$G1_SKILL/scripts/experiment.py" doctor --workspace "$G1_WORKSPACE"
```

Treat missing tools/imports, wrong source/model identities, SDK failures and
unusable display/service state as blockers. Check actual import origins, not
only checkout SHAs. Keep SDK 1.1.0 in its separate Python 3.12 environment and
append its site-packages path; never shadow the simulation scientific stack.

## Run the experiment in stages

Use the same workspace throughout. Run one SDK consumer at a time. Execute
headset stages in an interactive foreground terminal with audible prompts and
an operator who can acknowledge the handoffs. Never synthesize a human
readiness acknowledgment or run the live stage unattended.

```bash
python3 "$G1_SKILL/scripts/experiment.py" precheck --workspace "$G1_WORKSPACE"
python3 "$G1_SKILL/scripts/experiment.py" synthetic --workspace "$G1_WORKSPACE"

python3 "$G1_SKILL/scripts/experiment.py" record --workspace "$G1_WORKSPACE" \
  --label idle-released --expect idle --duration-s 10
python3 "$G1_SKILL/scripts/experiment.py" record --workspace "$G1_WORKSPACE" \
  --label right-motion --expect right --duration-s 10
python3 "$G1_SKILL/scripts/experiment.py" record --workspace "$G1_WORKSPACE" \
  --label left-motion --expect left --duration-s 10

python3 "$G1_SKILL/scripts/experiment.py" replay --workspace "$G1_WORKSPACE" \
  --label right-motion --expect right
python3 "$G1_SKILL/scripts/experiment.py" replay --workspace "$G1_WORKSPACE" \
  --label left-motion --expect left

python3 "$G1_SKILL/scripts/experiment.py" live --workspace "$G1_WORKSPACE" \
  --duration-s 60 --donning-s 30
```

The `record` helper validates the result immediately; replay revalidates input.
Use `validate` for an independent check and `--trace /absolute/path` instead of
`--label` to select an earlier trace within this workspace. Preserve failed
attempts and use a new label for recapture. Use `--headless` only for a requested
automated replay; it does not waive original lab precheck requirements.

Require each stage's evidence before advancing:

| Stage | Required observation |
| --- | --- |
| Precheck | Zero failures, audible prompts, expected display and source identities |
| Synthetic | Valid artificial trace and completed native simulation replay |
| Headset input | Fresh same-side motion, tracked controllers, expected grips and passing validation |
| Recorded replay | Correct-side arm response during grip intervals; retain mapping/IK errors |
| Live | Right, left, bimanual and release sequence; changing viewer image received |
| Stop | Relevant control and video processes actually exit |

Keep grips released briefly before motion capture/live engagement. The guard
needs release before a new grip edge. Reconnect the Quest app if the service is
connected but the device is absent or data remains zero/stale. Do not use such
a trace for calibration or a control-pass claim.

The helper uses 30 seconds for first-time donning/setup, compared with the
historical 10. Set `--donning-s 10` when reproducing that timing and record any
changes. Preserve the terminal phrases `wearing the headset now` and `headset off`.

For video, put the viewer inside the upper-left 1920×1080 X11 capture region;
select ZEDMINI, Listen and the desktop's bare IPv4 in the Quest app. Confirm
actual received frames. A listener or completed control process is not a video pass.

## Diagnose and report

Generate a descriptive summary from existing evidence:

```bash
python3 "$G1_SKILL/scripts/experiment.py" report --workspace "$G1_WORKSPACE"
```

Use [assets/result-template.md](assets/result-template.md) for operator findings.
Record installation, synthetic replay, input, replay, live control, video,
shutdown and calibration separately. State failed/blocked/not attempted
explicitly. Retain setup logs, source/model/artifact identities, environment
records, trace integrity files, validation reports, live JSONL and video logs.
Use the actual execution date for new labbook records; leave history unchanged.
Do not send logs/messages to another person without authorization.

Explain the profile's evidence limit: the original session observed qualitative
arm control and about three seconds of video before an IK seed error. The pinned
plugin fixes only small measured seed excursions (≤0.05 rad). It does not solve
frame/workspace/palm calibration or establish latency, reconnect reliability or
physical behavior. Today's transitive resolution is not a historical lockfile.

## Preserve scope and validation integrity

- Run native G1-29 simulation only. Never invoke DDS/physical launchers, change
  simulation flags, switch to G1-23 or substitute CloudXR for this profile.
- Do not switch to newer calibration branches to make a failing run pass. A new
  profile needs pinned source/model identities and its own acceptance record.
- Treat syntax checks, tests and dry runs as software checks. Claim workstation,
  controller/video acceptance only when observed on actual hardware.
- Verify early-stop cleanup by inspecting exact processes. Do not broadly kill
  unrelated tasks or equate frozen video with a stopped simulator.
- Check helpers without installing the robot stack using
  `python3 -B -m unittest discover -s "$G1_SKILL/scripts" -p 'test_*.py'`.
