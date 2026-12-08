"""Shared paths and provenance checks for the pinned simulation skill."""

from __future__ import annotations

import hashlib
import json
import os
import platform
import shlex
import subprocess
from pathlib import Path


SKILL_ROOT = Path(__file__).resolve().parents[1]


class SkillError(RuntimeError):
    """An actionable preparation or evidence error."""


def load_pins() -> dict:
    return json.loads((SKILL_ROOT / "assets" / "pins.json").read_text())


def layout(workspace: str | Path) -> dict[str, Path]:
    root = Path(workspace).expanduser().resolve()
    integration = root / "unitree_g1_lerobot"
    prefix = integration / ".vr-sim" / "clean-install-verification"
    sdk = root / "xrbt-sdk"
    return {
        "root": root,
        "state": root / "repro-state.json",
        "integration": integration,
        "plugin": root / "lerobot_teleoperator_g1_vr",
        "prefix": prefix,
        "lerobot": prefix / "lerobot",
        "python": prefix / "env" / "bin" / "python",
        "assets": prefix / "assets",
        "sdk": sdk,
        "sdk_python": sdk / "bin" / "python",
        "sdk_site_packages": sdk / "lib" / "python3.12" / "site-packages",
        "downloads": root / "downloads",
        "conda": root / "miniforge" / "bin" / "conda",
        "logs": root / "setup-logs",
        "output": integration / "outputs" / "g1-vr-lab",
    }


def build_environment(workspace: str | Path) -> dict[str, str]:
    paths = layout(workspace)
    env = os.environ.copy()
    for key in ("G1_VR_LAB_SESSION_DIR", "G1_VR_LAB_OUTPUT_ROOT", "G1_VR_URDF", "G1_VR_MESH_DIR"):
        env.pop(key, None)
    env.update({
        "G1_VR_PLUGIN_ROOT": str(paths["plugin"]),
        "G1_VR_LEROBOT_ROOT": str(paths["lerobot"]),
        "G1_VR_PYTHON": str(paths["python"]),
        "G1_VR_ASSETS_ROOT": str(paths["assets"]),
        "XRBT_SDK_SITE_PACKAGES": str(paths["sdk_site_packages"]),
        "G1_VR_VOICE_RATE": "-35",
        "G1_VR_DONNING_SECONDS": "30",
        "PYTHONPATH": os.pathsep.join(str(p) for p in (
            paths["integration"], paths["plugin"] / "src", paths["lerobot"] / "src"
        )),
    })
    return env


def sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def output(argv: list[str], *, cwd: Path | None = None, timeout: float = 30) -> str:
    try:
        result = subprocess.run(argv, cwd=cwd, text=True, capture_output=True,
                                check=True, timeout=timeout)
    except (OSError, subprocess.SubprocessError) as exc:
        detail = getattr(exc, "stderr", None) or str(exc)
        raise SkillError(f"{shlex.join(argv)} failed: {detail.strip()}") from exc
    return result.stdout.strip()


def assert_supported_host() -> None:
    pins = load_pins()["platform"]
    if platform.system() != pins["system"] or platform.machine() != pins["machine"]:
        raise SkillError("This profile requires Linux x86_64 on the actual simulation workstation.")
    release = {}
    for line in Path("/etc/os-release").read_text().splitlines():
        key, separator, value = line.partition("=")
        if separator:
            release[key] = value.strip('"')
    if release.get("ID") != pins["os_id"] or release.get("VERSION_ID") != pins["version_id"]:
        raise SkillError("This profile requires Ubuntu 24.04; do not install its native package on a different OS.")


def check_workspace(workspace: str | Path) -> dict:
    paths = layout(workspace)
    if not paths["state"].resolve().is_relative_to(paths["root"]):
        raise SkillError("Workspace state leaves its root; preserve it and inspect before continuing.")
    if not paths["state"].is_file():
        raise SkillError(f"No owned reproduction workspace at {paths['root']}; run bootstrap.py install first.")
    try:
        state = json.loads(paths["state"].read_text())
    except (OSError, ValueError) as exc:
        raise SkillError("Workspace state is unreadable; preserve it and inspect before continuing.") from exc
    if not isinstance(state, dict):
        raise SkillError("Workspace state must be a JSON object; preserve it and inspect before continuing.")
    if state.get("profile") != load_pins()["profile"] or state.get("workspace") != str(paths["root"]):
        raise SkillError("Workspace ownership/profile does not match; use a new workspace.")
    for key in ("state", "integration", "plugin", "prefix", "lerobot", "python", "assets", "sdk", "downloads", "logs", "output"):
        path = paths[key]
        if not path.resolve().is_relative_to(paths["root"]):
            raise SkillError(f"Workspace path escapes its root: {path}")
    return state


def verify_checkouts(workspace: str | Path, *, include_lerobot: bool = True) -> dict[str, str]:
    paths = layout(workspace)
    pins = load_pins()["repositories"]
    revisions = {}
    for key in (("integration", "plugin", "lerobot") if include_lerobot else ("integration", "plugin")):
        checkout = paths[key]
        if not checkout.is_dir():
            raise SkillError(f"Missing {key} checkout: {checkout}")
        top = Path(output(["git", "-C", str(checkout), "rev-parse", "--show-toplevel"])).resolve()
        if top != checkout.resolve():
            raise SkillError(f"{checkout} is not its own Git checkout.")
        revision = output(["git", "-C", str(checkout), "rev-parse", "HEAD"])
        if revision != pins[key]["revision"]:
            raise SkillError(f"{key} revision mismatch: expected {pins[key]['revision']}, found {revision}.")
        dirty = output(["git", "-C", str(checkout), "status", "--porcelain"])
        if dirty:
            raise SkillError(f"Preserving modified {key} checkout. Use a new workspace or explicitly resolve its changes.")
        revisions[key] = revision
    return revisions


def current_session(workspace: str | Path) -> Path:
    paths = layout(workspace)
    pointer = paths["output"] / "current-session"
    if not pointer.resolve().is_relative_to(paths["output"].resolve()):
        raise SkillError("Current-session pointer file leaves the evidence directory.")
    if not pointer.is_file():
        raise SkillError("No current session; run the precheck stage first.")
    lines = pointer.read_text().splitlines()
    if len(lines) != 1 or not lines[0].strip() or not Path(lines[0]).is_absolute():
        raise SkillError("Current-session pointer must contain exactly one absolute path.")
    session = Path(lines[0]).resolve()
    if not session.is_relative_to(paths["output"].resolve()):
        raise SkillError("Current-session pointer leaves this reproduction workspace.")
    if not (session / "precheck.passed").is_file():
        raise SkillError("Current session has no passing precheck.")
    return session
