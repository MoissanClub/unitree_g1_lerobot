# Experiment protocol

## Stage sequence

Run helpers with one workspace throughout. They invoke the historical five
scripts at the manifest's fixed revision.

| Action | Underlying entry point | Gate |
| --- | --- | --- |
| `precheck` | `lab/g1_vr/01_precheck.sh` | Paths/imports/service/GPU/display/audio/evidence space |
| `synthetic` | Generator, scripts 03 and 04 | Valid artificial input and native replay |
| `record` | `02_record_trace.sh`, then 03 | Fresh tracked input, correct grip/motion |
| `validate` | `03_check_trace.sh` | Trace integrity/schema/timing/behavior |
| `replay` | `04_replay_trace.sh` | Recorded input drives simulation |
| `live` | `05_live_e2e.sh` | Control sequence and received video observed |
| `report` | Existing evidence | Descriptive summary; human findings separate |

## Precheck and synthetic replay

Run precheck headset-off and personally confirm audio. It selects a new
`outputs/g1-vr-lab/<timestamp>` session with `current-session` and
`precheck.passed`. Preserve older sessions. Use absolute `--trace` for earlier
traces after selecting a new session.

Generate a four-second bimanual artificial trace and validate/replay in native
G1-29 MuJoCo. Observe the viewer or explicitly select headless software replay.
Synthetic success is not headset or calibration evidence. Headless replay does
not waive original precheck prerequisites.

## Controller traces

Capture released idle, right-only and left-only as separate ten-second attempts.
Optionally capture bimanual input once these pass.

1. Start headset-off and wait for the prepared backend.
2. Type exactly `wearing the headset now`, then don the headset.
3. Confirm connection/Send with grips released.
4. Listen to the entire instruction; capture begins after synchronous speech ends.
5. For motion, stay released for two more seconds, then fully hold that side grip.
6. Use approximately 5–10 cm translations and modest rotations. Keep the other
   controller still/released. Release again near the end.
7. Follow completion prompts, remove the headset and type `headset off`.
8. Require immediate trace validation before replay.

These motion bounds are proposed initial movements, not calibrated robot limits.
Initial release lets the guard see a new engagement edge; a recording beginning
already squeezed may remain disarmed during replay. G1 clutch threshold is 0.5
and translation scale 1.0. Squeeze fully; do not copy older UR5e settings.

About 600 samples in ten seconds is consistent with requested 60 Hz. Inspect actual
rates/source states. Host timestamps or a valid schema alone do not prove fresh
device input. The historical second attempt had 598 valid-structure but zero/stale
samples. Preserve such failures, reconnect Quest, and use a new label.

## Recorded replay

Keep the headset off. Replay right/left passing traces separately. Observe
same-side response, other-arm independence and no target updates from released
controller repositioning. A held target may still settle under dynamics. Retain
axis errors, IK status and limit errors. Validation is input evidence and replay
completion is a software result; neither establishes pose accuracy.

## Live control/video

Use `live --duration-s 60 --donning-s 30` in an interactive foreground terminal.
The pinned script is 05; newer branch numbering is different.

During handoff reconnect as necessary, keep Send on/grips released, then enable
ZEDMINI/Listen to desktop IPv4. Verify a changing viewer image in the capture
region. Video failure may not abort control; readiness is not image acceptance.

| Nominal interval | Action |
| --- | --- |
| 0–15 s | Released briefly, then right grip/motion |
| 15–30 s | Release right; left grip/motion |
| 30–45 s | Both grips and slow movement |
| 45–60 s | Both released; observe hold/video |

Guided mode requires at least 24 seconds. Requested 60 Hz is not measured latency.
Stop on operator request, unexpected jumps, lost tracking/observation or repeated
control errors. Preserve the attempt; do not change transforms/revisions mid-run.

## Stop/evidence

Release while Send stays on. Let the timed backend finish or use Ctrl+C. Verify
exact control/video processes exited and the video listener closed, then Send
off. Inspect remaining PIDs before stopping only that experiment. PC Service may
remain. Window closure, Send off or frozen video is not process termination.

Retain precheck/timeline/session data, trace integrity/raw/normalized records,
validator reports, replay logs, live JSONL/backend logs, video logs/metadata,
operator notes and separately captured recordings. JSONL preserves completed
iterations but is not full synchronized joint/pose telemetry. Final JSON may be
absent after an exception. Video logs are not a headset-view recording.

Fill the result template gate-by-gate with actual evidence. Keep calibration
separate from control/transport. All-stale nominal completion is unsuccessful
live control, not a pass.
