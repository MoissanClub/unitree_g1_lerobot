#!/usr/bin/env python3
"""Run the pinned simulation workflow or inspect its existing evidence."""

from __future__ import annotations

import sys

# A dry run must not even create a local __pycache__ when importing common.
sys.dont_write_bytecode = True

import argparse
from collections import Counter, deque
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
from uuid import uuid4

from common import (
    SkillError, assert_supported_host, build_environment, check_workspace,
    current_session, layout, load_pins, sha256, verify_checkouts,
)


EXPECTATIONS = ("any", "idle", "right", "left", "bimanual", "buttons-head", "reconnect")
MOTION_EXPECTATIONS = ("idle", "right", "left", "bimanual")
CONSUMERS = (
    "record_xrobotoolkit_trace.py", "run_supervised_g1_29_vr.py",
    "teleop_dual_ur5e_mujoco.py",
)
ENV_KEYS = (
    "G1_VR_PLUGIN_ROOT", "G1_VR_LEROBOT_ROOT", "G1_VR_PYTHON", "G1_VR_ASSETS_ROOT",
    "XRBT_SDK_SITE_PACKAGES", "G1_VR_VOICE_RATE", "G1_VR_DONNING_SECONDS",
    "G1_VR_LAB_SESSION_DIR", "G1_VR_TTS_BIN", "PYTHONPATH", "PYTHONDONTWRITEBYTECODE",
    "PYTHONNOUSERSITE", "DISPLAY", "XDG_SESSION_TYPE", "MUJOCO_GL", "PYOPENGL_PLATFORM",
)
LIMITS = {
    "scope": "simulation_only",
    "calibration": "not_established",
    "headset_tracking": "requires_fresh_actual_controller_evidence",
    "headset_view": "requires_operator_observation",
    "duration_and_latency": "not_inferred_from_frame_count_or_process_exit",
    "physical_robot": "not_tested_or_launched",
}


def label(value: str) -> str:
    if not re.fullmatch(r"[a-z0-9][a-z0-9-]*", value):
        raise argparse.ArgumentTypeError("Use only lowercase letters, digits and hyphens; start with a letter or digit.")
    return value


def positive_seconds(value: str) -> float:
    try:
        result = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("Duration must be a positive finite number.") from exc
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("Duration must be a positive finite number.")
    return result


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    commands = result.add_subparsers(dest="action", required=True)
    for action in ("doctor", "precheck", "synthetic", "record", "validate", "replay", "live", "report"):
        sub = commands.add_parser(action)
        sub.add_argument("--workspace", required=True, help="Absolute owned reproduction workspace.")
        sub.add_argument("--dry-run", action="store_true", help="Print the plan without writes, subprocesses or network.")
        if action in ("record", "validate", "replay"):
            if action == "record":
                sub.add_argument("--label", type=label, required=True)
            else:
                source = sub.add_mutually_exclusive_group(required=True)
                source.add_argument("--label", type=label)
                source.add_argument("--trace", help="Absolute trace directory inside this workspace.")
            sub.add_argument("--expect", choices=MOTION_EXPECTATIONS if action == "record" else EXPECTATIONS, required=True)
        if action == "record":
            sub.add_argument("--duration-s", type=positive_seconds, default=10.0)
            sub.add_argument("--donning-s", type=int, default=30)
        if action == "synthetic":
            sub.add_argument("--scenario", choices=MOTION_EXPECTATIONS, default="bimanual")
            sub.add_argument("--duration-s", type=positive_seconds, default=4.0)
        if action in ("synthetic", "replay"):
            sub.add_argument("--headless", action="store_true")
        if action == "live":
            sub.add_argument("--duration-s", type=int, default=60)
            sub.add_argument("--donning-s", type=int, default=30)
        if action == "report":
            sub.add_argument("--session", help="Optional absolute session below the workspace output root, including failed sessions.")
    return result


def confined(path: Path, root: Path, *, name: str = "Path") -> Path:
    resolved = path.resolve()
    if not resolved.is_relative_to(root.resolve()) or resolved == root.resolve():
        raise SkillError(f"{name} must remain beneath {root}: {path}")
    return resolved


def validate_args(args: argparse.Namespace) -> dict[str, Path]:
    workspace = Path(args.workspace).expanduser()
    if not workspace.is_absolute() or workspace.resolve() == Path("/"):
        raise SkillError("--workspace must be an absolute, dedicated directory, not the filesystem root.")
    paths = layout(workspace)
    if getattr(args, "donning_s", 30) <= 0:
        raise SkillError("--donning-s must be a positive whole number.")
    if args.action == "record" and args.duration_s < 4:
        raise SkillError("Record at least four seconds to allow the initial released-grip interval.")
    if args.action == "live" and args.duration_s < 24:
        raise SkillError("The pinned guided live wrapper requires at least 24 seconds.")
    if getattr(args, "trace", None):
        trace = Path(args.trace).expanduser()
        if not trace.is_absolute():
            raise SkillError("--trace must be an absolute path.")
        args.trace = str(confined(trace, paths["root"], name="Trace"))
        try:
            label(Path(args.trace).name)
        except argparse.ArgumentTypeError as exc:
            raise SkillError("The trace directory basename must be lowercase letters, digits and hyphens.") from exc
    if getattr(args, "session", None):
        session = Path(args.session).expanduser()
        if not session.is_absolute():
            raise SkillError("--session must be an absolute path.")
        args.session = str(confined(session, paths["output"], name="Session"))
    return paths


def environment(args: argparse.Namespace) -> dict[str, str]:
    env = build_environment(args.workspace)
    env.update({"PYTHONDONTWRITEBYTECODE": "1", "PYTHONNOUSERSITE": "1", "G1_VR_TTS_BIN": "spd-say"})
    env["G1_VR_DONNING_SECONDS"] = str(getattr(args, "donning_s", 30))
    return env


def instructions(expectation: str) -> str:
    initial = "After this message, keep both grips released for two seconds. "
    movement = {
        "idle": "Keep both grips released and hold both controllers still for the whole recording.",
        "right": "Then hold only the right side grip and move the right controller slowly. Keep the left grip released and left controller still. Release near the end.",
        "left": "Then hold only the left side grip and move the left controller slowly. Keep the right grip released and right controller still. Release near the end.",
        "bimanual": "Then hold both side grips and move both controllers slowly. Release both near the end.",
    }
    return initial + movement[expectation]


def command_plan(args: argparse.Namespace, paths: dict[str, Path]) -> list[list[str]]:
    pins = load_pins()
    scripts = {key: str(paths["integration"] / value) for key, value in pins["scripts"].items()}
    wrapper = lambda key: ["bash", scripts[key]]
    if args.action in ("doctor", "report"):
        return doctor_commands(paths) if args.action == "doctor" else [
            [sys.executable, "-B", str(Path(__file__).resolve()), "report", "--workspace", str(paths["root"])]
            + (["--session", args.session] if args.session else [])
        ]
    if args.action == "precheck":
        return [wrapper("precheck")]
    if args.action == "synthetic":
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
        trace = paths["root"] / "synthetic-traces" / f"synthetic-{args.scenario}-{stamp}-{uuid4().hex[:8]}"
        args.synthetic_trace = str(trace)
        source = ["--trace", str(trace), "--expect", args.scenario]
        return [
            [str(paths["python"]), "-B", scripts["synthesize"], str(trace), "--scenario", args.scenario, "--duration-s", str(args.duration_s)],
            wrapper("validate") + source,
            wrapper("replay") + source + (["--headless"] if args.headless else []),
        ]
    if args.action == "record":
        return [
            wrapper("record") + ["--label", args.label, "--duration-s", str(args.duration_s), "--instruction", instructions(args.expect)],
            wrapper("validate") + ["--label", args.label, "--expect", args.expect],
        ]
    if args.action in ("validate", "replay"):
        source = ["--label", args.label] if args.label else ["--trace", args.trace]
        return [wrapper(args.action) + source + ["--expect", args.expect]
                + (["--headless"] if args.action == "replay" and args.headless else [])]
    return [wrapper("live") + ["--duration-s", str(args.duration_s)]]


IMPORT_PROBE = """import importlib, importlib.metadata, json, os, sys
sys.dont_write_bytecode = True
result = {'python': sys.version, 'executable': sys.executable, 'modules': {}}
for name in ('numpy', 'mujoco', 'pinocchio', 'pinocchio.casadi', 'lerobot', 'lerobot_teleoperator_g1_vr'):
    module = importlib.import_module(name)
    result['modules'][name] = {'version': getattr(module, '__version__', None), 'path': getattr(module, '__file__', None)}
sys.path.append(os.environ['XRBT_SDK_SITE_PACKAGES'])
module = importlib.import_module('xrobotoolkit_sdk')
result['modules']['xrobotoolkit_sdk'] = {'path': getattr(module, '__file__', None)}
result['sdk_version'] = importlib.metadata.version('xrobotoolkit-sdk')
print(json.dumps(result))
"""


def doctor_commands(paths: dict[str, Path]) -> list[list[str]]:
    return [
        ["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"],
        ["ffmpeg", "-hide_banner", "-encoders"],
        ["ss", "-ltn"],
        ["xrandr", "--current"],
        ["xdpyinfo"],
        [str(paths["python"]), "-B", "-c", IMPORT_PROBE],
        ["ps", "-eo", "pid=,args="],
    ]


def capture(argv: list[str], env: dict[str, str] | None = None, timeout: int = 20) -> tuple[int, str]:
    try:
        run = subprocess.run(argv, capture_output=True, text=True, env=env, timeout=timeout, check=False)
    except (OSError, subprocess.SubprocessError) as exc:
        return 1, str(exc)
    return run.returncode, (run.stdout + run.stderr).strip()


def inspect_consumers() -> list[dict]:
    code, text = capture(["ps", "-eo", "pid=,args="])
    if code:
        raise SkillError(f"Could not inspect existing simulation/SDK processes: {text}")
    consumers = []
    for line in text.splitlines():
        fields = line.strip().split(maxsplit=1)
        if len(fields) == 2 and fields[0].isdigit() and int(fields[0]) != os.getpid():
            if any(re.search(r"(?:^|[ /])" + re.escape(name) + r"(?:\s|$)", fields[1]) for name in CONSUMERS):
                consumers.append({"pid": int(fields[0]), "command": fields[1]})
    return consumers


def verify_model(paths: dict[str, Path]) -> dict:
    model = load_pins()["model"]
    path = confined(paths["assets"] / model["filename"], paths["root"], name="Model")
    if not path.is_file():
        raise SkillError(f"Missing pinned model: {path}")
    actual = sha256(path)
    if actual != model["sha256"]:
        raise SkillError(f"Model SHA-256 mismatch at {path}; preserve it and inspect before continuing.")
    mesh = confined(paths["assets"] / "meshes", paths["root"], name="Meshes")
    if not mesh.is_dir():
        raise SkillError(f"Missing model mesh directory: {mesh}")
    return {"path": str(path), "sha256": actual, "meshes": str(mesh)}


def doctor(args: argparse.Namespace, paths: dict[str, Path]) -> dict:
    env = environment(args)
    report = {"workspace": str(paths["root"]), "blockers": [], "warnings": [], "checks": {}, "limits": LIMITS}
    def check(name, function):
        try:
            report["checks"][name] = function()
        except (SkillError, OSError, ValueError) as exc:
            report["blockers"].append(f"{name}: {exc}")
    check("host", lambda: (assert_supported_host(), "Ubuntu 24.04 x86_64")[1])
    check("workspace", lambda: {"profile": check_workspace(args.workspace)["profile"]})
    check("checkouts", lambda: verify_checkouts(args.workspace))
    check("model", lambda: verify_model(paths))
    required = ("bash", "git", "ffmpeg", "spd-say", "ss", "nvidia-smi", "ps")
    report["checks"]["host_tools"] = {tool: shutil.which(tool) for tool in required}
    for tool, location in report["checks"]["host_tools"].items():
        if not location:
            report["blockers"].append(f"Missing host tool: {tool}")
    display = env.get("DISPLAY", "")
    session_type = env.get("XDG_SESSION_TYPE", "")
    report["checks"]["graphics"] = {"display": display, "session_type": session_type, "capture_size": [1920, 1080]}
    if not display:
        report["blockers"].append("DISPLAY is unset; use the actual local X11 desktop terminal.")
    if session_type == "wayland":
        report["blockers"].append("The pinned video sender requires a usable X11 desktop capture; this session reports Wayland.")
    elif session_type != "x11":
        report["warnings"].append("Desktop session type is not confirmed as X11.")
    if env.get("MUJOCO_GL") or env.get("PYOPENGL_PLATFORM"):
        report["warnings"].append("Graphics overrides are inherited; verify they support the visible viewer: " + str({k: env[k] for k in ("MUJOCO_GL", "PYOPENGL_PLATFORM") if k in env}))
    width = height = None
    if display:
        for tool, command, pattern in (
            ("xrandr", ["xrandr", "--current"], r"current\s+(\d+)\s+x\s+(\d+)"),
            ("xdpyinfo", ["xdpyinfo"], r"dimensions:\s+(\d+)x(\d+)"),
        ):
            if not shutil.which(tool):
                continue
            code, text = capture(command, env)
            found = re.search(pattern, text) if code == 0 else None
            if found:
                width, height = map(int, found.groups())
                break
        if width is None:
            report["blockers"].append("Could not verify X display dimensions with xrandr/xdpyinfo; check display access and capture dimensions.")
        elif width < 1920 or height < 1080:
            report["blockers"].append(f"X display {width}x{height} is smaller than the pinned 1920x1080 capture.")
    report["checks"]["graphics"]["observed_dimensions"] = [width, height]
    for name, command in (
        ("gpu", ["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"]),
        ("encoders", ["ffmpeg", "-hide_banner", "-encoders"]),
        ("listeners", ["ss", "-ltn"]),
    ):
        code, text = capture(command, env)
        if code:
            report["blockers"].append(f"{name}: {text}")
        elif name == "encoders":
            available = bool(re.search(r"\bh264_nvenc\b", text))
            report["checks"][name] = {"h264_nvenc_listed": available, "encode_test": "not_run; use_precheck"}
            if not available:
                report["blockers"].append("FFmpeg does not list h264_nvenc.")
        elif name == "listeners":
            ports = {port: bool(re.search(r":" + str(port) + r"\s", text)) for port in (60061, 63901, 13579)}
            report["checks"][name] = ports
            for port in (60061, 63901):
                if not ports[port]:
                    report["blockers"].append(f"Expected PC Service listener TCP {port} is absent.")
            if ports[13579]:
                report["warnings"].append("TCP 13579 is already occupied; inspect the owner before live video.")
        else:
            report["checks"][name] = text
    if "workspace" not in report["checks"] or "checkouts" not in report["checks"]:
        report["warnings"].append("Import probe skipped until workspace ownership and pinned clean checkouts are verified.")
    elif not paths["python"].is_file():
        report["blockers"].append(f"Missing simulation Python: {paths['python']}")
    else:
        code, text = capture([str(paths["python"]), "-B", "-c", IMPORT_PROBE], env, timeout=45)
        try:
            if code:
                raise ValueError(text)
            payload = json.loads(text.splitlines()[-1])
            report["checks"]["imports"] = payload
            if not payload["python"].startswith(load_pins()["platform"]["python"] + "."):
                report["blockers"].append("Unexpected simulation Python major/minor version.")
            if payload["sdk_version"] != load_pins()["versions"]["sdk"]:
                report["blockers"].append("Unexpected imported XRoboToolkit SDK version.")
            for module in ("mujoco", "pinocchio"):
                if payload["modules"][module]["version"] != load_pins()["versions"][module]:
                    report["blockers"].append(f"Unexpected imported {module} version.")
            for module, root in (("lerobot", paths["lerobot"]), ("lerobot_teleoperator_g1_vr", paths["plugin"]), ("xrobotoolkit_sdk", paths["sdk_site_packages"])):
                module_path = payload["modules"][module]["path"]
                if not module_path or not Path(module_path).resolve().is_relative_to(root.resolve()):
                    report["blockers"].append(f"Unexpected import path for {module}: {module_path}")
        except (ValueError, IndexError, KeyError, TypeError) as exc:
            report["blockers"].append(f"Import probe failed: {exc}")
    check("known_sdk_consumers", inspect_consumers)
    if report["checks"].get("known_sdk_consumers"):
        report["blockers"].append("A known SDK/simulation consumer is active; end it deliberately before a new input run.")
    report["warnings"].append("Read-only checks do not verify speech audibility, NVENC encoding, Quest tracking, displayed video, or calibrated pose mapping.")
    report["status"] = "blocked" if report["blockers"] else "software_checks_available; headset_and_live_checks_not_run"
    return report


@contextmanager
def stage_lock(paths: dict[str, Path]):
    import fcntl
    lock_path = paths["root"] / ".experiment-stage.lock"
    if lock_path.is_symlink():
        raise SkillError("Refusing a symlinked stage lock.")
    lock = confined(lock_path, paths["root"], name="Stage lock")
    descriptor = os.open(lock, os.O_RDWR | os.O_CREAT | getattr(os, "O_NOFOLLOW", 0), 0o600)
    try:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise SkillError("Another stage is running in this workspace; let it finish before continuing.") from exc
        yield
    finally:
        os.close(descriptor)


def protect_session(session: Path, paths: dict[str, Path]) -> None:
    confined(session, paths["output"], name="Current session")
    for name in ("traces", "checks", "recordings", "telemetry", "live", "timeline.tsv", "precheck.passed"):
        confined(session / name, session, name=f"Session {name}")


def preserve_check(session: Path, name: str) -> None:
    existing = session / "checks" / f"{name}.json"
    if not existing.exists():
        return
    confined(existing, session, name="Existing check")
    history = confined(session / "checks" / "history", session, name="Check history")
    history.mkdir(parents=True, exist_ok=True)
    destination = history / f"{name}-{datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S')}-{uuid4().hex[:8]}.json"
    with existing.open("rb") as source, destination.open("xb") as output:
        shutil.copyfileobj(source, output)


def execute(args: argparse.Namespace, paths: dict[str, Path], commands: list[list[str]]) -> int:
    check_workspace(args.workspace)
    assert_supported_host()
    verify_checkouts(args.workspace)
    verify_model(paths)
    for key in ("python", "sdk_site_packages"):
        confined(paths[key], paths["root"], name=key)
        if not paths[key].exists():
            raise SkillError(f"Missing {key}: {paths[key]}; complete bootstrap first.")
    if args.action in ("record", "live") and not sys.stdin.isatty():
        raise SkillError("This stage needs an interactive terminal and the human headset handoff. Do not pipe or automate the acknowledgment.")
    with stage_lock(paths):
        env = environment(args)
        session = None
        if args.action != "precheck":
            session = current_session(args.workspace)
            protect_session(session, paths)
            env["G1_VR_LAB_SESSION_DIR"] = str(session)
        if args.action in ("record", "live", "replay", "synthetic"):
            active = inspect_consumers()
            if active:
                raise SkillError("Known simulation/SDK consumers are already running; inspect and end them deliberately: " + json.dumps(active))
        if args.action == "record":
            trace = confined(session / "traces" / args.label, session, name="Recording")
            if trace.exists():
                raise SkillError(f"Trace already exists and will be preserved: {trace}. Choose a new label.")
        if args.action in ("validate", "replay"):
            trace = Path(args.trace) if args.trace else session / "traces" / args.label
            trace = confined(trace, paths["root"], name="Trace")
            if not trace.is_dir():
                raise SkillError(f"Trace directory does not exist: {trace}")
        if args.action == "synthetic":
            trace = confined(Path(args.synthetic_trace), paths["root"], name="Synthetic trace")
            if trace.exists():
                raise SkillError(f"Synthetic trace already exists: {trace}")
            trace.parent.mkdir(parents=True, exist_ok=True)
        for command in commands:
            if session and any(Path(part).name in ("03_check_trace.sh", "04_replay_trace.sh") for part in command):
                trace_name = args.label if getattr(args, "label", None) else Path(getattr(args, "trace", None) or args.synthetic_trace).name
                preserve_check(session, trace_name)
            print("Running:", shlex.join(command), flush=True)
            completed = subprocess.run(command, cwd=paths["integration"], env=env, check=False)
            if completed.returncode:
                print("Stage stopped with an error. Existing traces, logs and partial telemetry are preserved; inspect the report before retrying.", file=sys.stderr)
                return completed.returncode if completed.returncode > 0 else 128 - completed.returncode
        print("Requested commands completed. Inspect actual input, engagement, video and stop evidence; process exit alone is not an experiment pass.")
    return 0


def safe_read(path: Path, root: Path) -> str:
    confined(path, root, name="Evidence")
    if path.stat().st_size > 64 * 1024 * 1024:
        raise SkillError(f"Evidence file exceeds the 64 MiB inspection limit: {path}")
    return path.read_text(encoding="utf-8", errors="replace")


def read_json(path: Path, root: Path):
    return json.loads(safe_read(path, root), parse_constant=lambda value: (_ for _ in ()).throw(ValueError(f"Nonfinite JSON value: {value}")))


def telemetry_summary(jsonl: Path, root: Path) -> dict:
    final = jsonl.with_suffix(".json")
    result = {"path": str(jsonl), "record_count": 0, "source_states": {}, "left_engaged_records": 0,
              "right_engaged_records": 0, "held_records": 0, "seed_clipped_records": 0,
              "maximum_command_delta_rad": None, "maximum_seed_limit_violation_rad": None,
              "ik_statuses": {}, "errors": [], "warnings": [], "completion": "missing_telemetry"}
    states, ik_states = Counter(), Counter()
    sequences = []
    records = []
    if jsonl.exists():
        try:
            for number, line in enumerate(safe_read(jsonl, root).splitlines(), 1):
                if not line.strip():
                    continue
                try:
                    record = json.loads(line)
                    if not isinstance(record, dict) or not isinstance(record.get("source_state"), str):
                        raise ValueError("Expected a telemetry object with source_state")
                    if not isinstance(record.get("sequence"), int) or isinstance(record.get("sequence"), bool):
                        raise ValueError("Missing/invalid sequence")
                    for key in ("left_engaged", "right_engaged", "held", "seed_clipped"):
                        if not isinstance(record.get(key), bool):
                            raise ValueError(f"Missing/invalid {key}")
                    for key in ("maximum_command_delta_rad", "maximum_seed_limit_violation_rad"):
                        value = record.get(key)
                        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                            raise ValueError(f"Missing/nonfinite {key}")
                    records.append(record)
                except (ValueError, TypeError) as exc:
                    result["errors"].append(f"Line {number}: {exc}")
        except (OSError, SkillError) as exc:
            result["errors"].append(str(exc))
    for record in records:
        states[record["source_state"]] += 1
        ik_states[str(record.get("ik_status"))] += 1
        sequences.append(record["sequence"])
        for source, target in (("left_engaged", "left_engaged_records"), ("right_engaged", "right_engaged_records"), ("held", "held_records"), ("seed_clipped", "seed_clipped_records")):
            result[target] += int(record[source])
        for key in ("maximum_command_delta_rad", "maximum_seed_limit_violation_rad"):
            result[key] = record[key] if result[key] is None else max(result[key], record[key])
    result.update(record_count=len(records), source_states=dict(states), ik_statuses=dict(ik_states))
    result["all_stale_or_disconnected"] = bool(records) and all(value in ("stale", "disconnected") for value in states)
    result["any_arm_engagement"] = bool(result["left_engaged_records"] or result["right_engaged_records"])
    if not records:
        result["warnings"].append("No valid incremental control telemetry was found.")
    elif result["all_stale_or_disconnected"]:
        result["warnings"].append("Every valid sample is stale/disconnected; this is not evidence of usable live tracking.")
    elif not result["any_arm_engagement"]:
        result["warnings"].append("No arm engagement was recorded; process completion does not establish control.")
    if sequences and any(b <= a for a, b in zip(sequences, sequences[1:])):
        result["warnings"].append("Telemetry sequences are not strictly increasing.")
    if jsonl.exists():
        result["completion"] = "incremental_only"
    if final.exists():
        try:
            payload = read_json(final, root)
            if not isinstance(payload, list) or any(not isinstance(x, dict) for x in payload):
                raise ValueError("Final telemetry must be an array of objects")
            result["final_record_count"] = len(payload)
            if not jsonl.exists():
                result["completion"] = "final_only; incremental_file_missing"
                result["warnings"].append("Final telemetry is present but incremental evidence is missing; compare it manually.")
            elif payload != records:
                result["completion"] = "final_snapshot_mismatch"
                result["errors"].append("Final telemetry differs from valid incremental records.")
            else:
                result["completion"] = "final_snapshot_present"
        except (OSError, SkillError, ValueError, TypeError) as exc:
            result["errors"].append(f"Final telemetry: {exc}")
    if result["errors"]:
        result["completion"] = "partial_or_malformed"
    result["duration_verified"] = False
    return result


def log_summary(path: Path, root: Path, *, video: bool = False) -> dict:
    result = {"path": str(path), "exists": path.exists(), "errors": []}
    if video:
        result.update(listener_seen=False, open_camera_seen=False, receiver_connected=False, first_access_unit_sent=False,
                      operator_view_confirmed=False, sustained_video_verified=False)
    if not path.exists():
        return result
    try:
        text = safe_read(path, root)
        result["errors"] = list(deque((line for line in text.splitlines() if re.search(r"\b(?:Traceback|\w*Error|\w*Exception|failed)\b", line, re.I)), maxlen=20))
        if video:
            result.update(
                listener_seen="control server listening" in text,
                open_camera_seen="control command OPEN_CAMERA" in text,
                receiver_connected="connected to Quest video receiver" in text,
                first_access_unit_sent="first H.264 access unit sent" in text,
            )
    except (OSError, SkillError) as exc:
        result["errors"].append(str(exc))
    return result


def inspect_session(session: Path, paths: dict[str, Path]) -> dict:
    protect_session(session, paths)
    if not session.is_dir():
        raise SkillError(f"Session directory is missing: {session}")
    report = {"session": str(session), "precheck_pass_marker": (session / "precheck.passed").is_file(),
              "checks": [], "replays": [], "live_runs": [], "errors": [], "limits": LIMITS,
              "interpretation": "Descriptive artifact summary; no overall human-observed or calibration pass is inferred."}
    for path in sorted((session / "checks").glob("*.json")):
        entry = {"path": str(path)}
        try:
            payload = read_json(path, session)
            if not isinstance(payload, dict) or not isinstance(payload.get("passed"), bool):
                raise ValueError("Expected a validation object with boolean passed")
            entry.update(passed=payload["passed"], expectation=payload.get("expectation"),
                         measurements=payload.get("measurements"), issues=payload.get("issues", []))
        except (OSError, SkillError, ValueError, TypeError) as exc:
            entry["error"] = str(exc)
            report["errors"].append(f"Malformed check: {path}")
        report["checks"].append(entry)
    replay_bases = {path.with_suffix("") for pattern in ("replay-*.json", "replay-*.jsonl", "replay-*.log") for path in (session / "telemetry").glob(pattern)}
    for base in sorted(replay_bases):
        report["replays"].append({"telemetry": telemetry_summary(base.with_suffix(".jsonl"), session), "log": log_summary(base.with_suffix(".log"), session),
                                  "headset_evidence": "Trace provenance must be inspected; synthetic replay is not headset evidence."})
    for run in sorted((session / "live").glob("live-e2e-*")):
        if not run.is_dir():
            continue
        confined(run, session, name="Live evidence")
        report["live_runs"].append({
            "path": str(run), "telemetry": telemetry_summary(run / "telemetry.jsonl", session),
            "backend": log_summary(run / "backend.log", session),
            "video": [log_summary(path, session, video=True) for path in sorted((run / "video").glob("quest-video-*/sender.log"))],
        })
    if not report["checks"] and not report["replays"] and not report["live_runs"]:
        report["errors"].append("No validation, replay or live artifacts were found in this session.")
    report["precheck_log"] = log_summary(session / "precheck.log", session)
    return report


def report_action(args: argparse.Namespace, paths: dict[str, Path]) -> dict:
    check_workspace(args.workspace)
    if args.session:
        session = Path(args.session)
    else:
        pointer = paths["output"] / "current-session"
        lines = safe_read(pointer, paths["output"]).splitlines() if pointer.is_file() else []
        if not lines or not Path(lines[0]).is_absolute():
            raise SkillError("No valid current-session pointer; use --session with an existing session path.")
        session = confined(Path(lines[0]), paths["output"], name="Session")
    return inspect_session(session, paths)


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        paths = validate_args(args)
        if args.dry_run:
            # Path/state reads are allowed; none of the subprocess or mkdir paths run.
            if paths["state"].exists():
                check_workspace(args.workspace)
            commands = command_plan(args, paths)
            env = environment(args)
            print(json.dumps({"dry_run": True, "action": args.action,
                "workspace": str(paths["root"]), "paths": {key: str(value) for key, value in paths.items()},
                "environment": {key: env[key] for key in ENV_KEYS if key in env},
                "commands": [{"argv": command, "shell": shlex.join(command)} for command in commands],
                "cwd": str(paths["integration"]), "subprocesses_started": False, "files_written": False,
                "requires_passing_precheck": args.action in ("synthetic", "record", "validate", "replay", "live"),
                "doctor_note": "Doctor uses available xrandr or xdpyinfo, never starts PC Service or connects the SDK." if args.action == "doctor" else None,
                "operator_handoff": "Human terminal acknowledgment required; never supplied automatically." if args.action in ("record", "live") else None,
                "limits": LIMITS}, indent=2, sort_keys=True))
            return 0
        if args.action == "doctor":
            result = doctor(args, paths)
            print(json.dumps(result, indent=2, sort_keys=True))
            return 1 if result["blockers"] else 0
        if args.action == "report":
            print(json.dumps(report_action(args, paths), indent=2, sort_keys=True))
            return 0
        return execute(args, paths, command_plan(args, paths))
    except (SkillError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("Interrupted. Inspect experiment processes and preserved artifacts before another stage.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
