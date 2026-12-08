#!/usr/bin/env python3
"""Prepare the pinned Quest Pro/G1 simulation workspace without touching other projects.

Planning is deliberately side-effect free. Installation is resumable only when
the owned workspace and the completed steps still match their provenance.
Native packages and headset installation are separate, explicit subcommands.
"""

from __future__ import annotations

import sys

sys.dont_write_bytecode = True

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import urllib.request
import uuid

import common


SCHEMA_VERSION = 1
SYSTEM_PYTHON = "/usr/bin/python3.12"
PROBE_PREFIX = "G1_REPRO_PROBE="
ENV_KEYS = (
    "G1_VR_PLUGIN_ROOT", "G1_VR_LEROBOT_ROOT", "G1_VR_PYTHON",
    "G1_VR_ASSETS_ROOT", "XRBT_SDK_SITE_PACKAGES", "G1_VR_VOICE_RATE",
    "G1_VR_DONNING_SECONDS", "PYTHONPATH",
)


def now() -> str:
    return datetime.now(timezone.utc).isoformat()


def manifest_digest(pins: dict) -> str:
    encoded = json.dumps(pins, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()


def workspace_path(value: str | Path) -> Path:
    path = Path(value).expanduser()
    if not path.is_absolute() or ".." in path.parts:
        raise common.SkillError("--workspace must be an absolute path without '..'.")
    # Do this before common.layout(), which resolves and hides symlink ancestors.
    for candidate in (path, *path.parents):
        if candidate.is_symlink():
            raise common.SkillError(f"Use a direct workspace path, not a symlink: {candidate}")
    return path.resolve()


def safe_path(root: Path, path: Path) -> Path:
    """Check a managed write/directory path, including existing ancestors."""
    if not path.is_absolute() or not path.is_relative_to(root):
        raise common.SkillError(f"Managed path leaves the workspace: {path}")
    current = path
    while current != root:
        if current.is_symlink():
            raise common.SkillError(f"Preserving symlink at managed path: {current}")
        current = current.parent
    if not path.resolve().is_relative_to(root):
        raise common.SkillError(f"Managed path resolves outside the workspace: {path}")
    return path


def atomic_text(root: Path, path: Path, content: str) -> None:
    safe_path(root, path)
    if path.exists() and not path.is_file():
        raise common.SkillError(f"Expected an ordinary file, preserving: {path}")
    temporary = path.with_name(f".{path.name}.{uuid.uuid4().hex}.tmp")
    with temporary.open("x", encoding="utf-8") as stream:
        stream.write(content)
    # Only the helper's owned state/metadata files are replaced, never checkouts.
    os.replace(temporary, path)


class Runner:
    """Run argv directly, retaining a separate log for every command."""

    def __init__(self, root: Path, logs: Path):
        self.root, self.logs = root, logs

    def _log(self, argv: list[str]) -> Path:
        safe_path(self.root, self.logs)
        self.logs.mkdir(exist_ok=True)
        path = self.logs / f"{datetime.now(timezone.utc):%Y%m%dT%H%M%S}-{uuid.uuid4().hex[:8]}.log"
        with path.open("x", encoding="utf-8") as stream:
            stream.write(f"Started: {now()}\n$ {shlex.join(argv)}\n")
        return path

    def run(self, argv: list[str], *, cwd: Path | None = None, env: dict | None = None) -> None:
        log = self._log(argv)
        print(f"$ {shlex.join(argv)}\n  Log: {log}", flush=True)
        try:
            with log.open("a", encoding="utf-8") as stream:
                result = subprocess.run(argv, cwd=cwd, env=env, stdout=stream,
                                        stderr=subprocess.STDOUT, check=False)
        except OSError as exc:
            raise common.SkillError(f"Could not start {argv[0]}: {exc}; log: {log}") from exc
        if result.returncode:
            if argv[0] == "sudo":
                raise common.SkillError(
                    f"Privileged command exited {result.returncode}; inspect {log}. "
                    "Run sudo -v in a local terminal, then rerun this bootstrap subcommand "
                    "in that terminal. The helper does not request or collect passwords."
                )
            raise common.SkillError(f"Command exited {result.returncode}; inspect {log}. Existing files were preserved.")

    def capture(self, argv: list[str], *, cwd: Path | None = None,
                env: dict | None = None, check: bool = True) -> str:
        log = self._log(argv)
        try:
            result = subprocess.run(argv, cwd=cwd, env=env, text=True,
                                    capture_output=True, check=False, timeout=120)
        except (OSError, subprocess.SubprocessError) as exc:
            raise common.SkillError(f"Inspection failed for {argv[0]}: {exc}; log: {log}") from exc
        with log.open("a", encoding="utf-8") as stream:
            stream.write(result.stdout)
            stream.write(result.stderr)
            stream.write(f"\nExit code: {result.returncode}\n")
        if check and result.returncode:
            raise common.SkillError(f"Inspection exited {result.returncode}; inspect {log}.")
        return result.stdout.strip()


def probe_result(text: str) -> dict:
    for line in reversed(text.splitlines()):
        if line.startswith(PROBE_PREFIX):
            try:
                result = json.loads(line[len(PROBE_PREFIX):])
            except ValueError as exc:
                raise common.SkillError("Invalid interpreter provenance response.") from exc
            if isinstance(result, dict):
                return result
    raise common.SkillError("Interpreter did not return a provenance record; inspect its command log.")


def isolation_env() -> dict[str, str]:
    env = os.environ.copy()
    for name in ("PYTHONPATH", "PYTHONHOME", "PIP_USER"):
        env.pop(name, None)
    env["PYTHONNOUSERSITE"] = "1"
    return env


class Bootstrap:
    def __init__(self, workspace: str | Path, *, pins: dict | None = None,
                 runner: Runner | None = None):
        self.root = workspace_path(workspace)
        self.paths = common.layout(self.root)
        self.pins = pins if pins is not None else common.load_pins()
        self.runner = runner or Runner(self.root, self.paths["logs"])
        self.state: dict = {}

    def own_workspace(self) -> None:
        state_path = self.paths["state"]
        if self.root.exists() and not self.root.is_dir():
            raise common.SkillError(f"Workspace is not a directory: {self.root}")
        safe_path(self.root, state_path)
        if state_path.exists():
            try:
                state = json.loads(state_path.read_text())
            except (OSError, ValueError) as exc:
                raise common.SkillError("Preserving unreadable workspace state; inspect it or use a new workspace.") from exc
            if not isinstance(state, dict):
                raise common.SkillError("Workspace state must be an object; preserve it for inspection.")
            expected = {
                "schema_version": SCHEMA_VERSION, "profile": self.pins["profile"],
                "workspace": str(self.root), "manifest_sha256": manifest_digest(self.pins),
            }
            if any(state.get(key) != value for key, value in expected.items()):
                raise common.SkillError("Workspace ownership, profile or pins differ. Preserve it and choose a new workspace.")
            if not isinstance(state.get("steps"), dict):
                raise common.SkillError("Workspace step receipts are invalid; preserve the state for inspection.")
            self.state = state
        else:
            if self.root.exists() and any(self.root.iterdir()):
                raise common.SkillError("Refusing an unowned nonempty workspace. Choose a new empty directory.")
            self.root.mkdir(parents=True, exist_ok=True)
            self.state = {
                "schema_version": SCHEMA_VERSION, "profile": self.pins["profile"],
                "workspace": str(self.root), "manifest_sha256": manifest_digest(self.pins),
                "created_at": now(), "scope": "simulation_only", "steps": {},
            }
            self.save_state()
        for key in ("integration", "plugin", "prefix", "lerobot", "assets", "sdk",
                    "downloads", "logs", "output"):
            safe_path(self.root, self.paths[key])
        for key in ("downloads", "logs"):
            self.paths[key].mkdir(exist_ok=True)

    def save_state(self) -> None:
        self.state["updated_at"] = now()
        atomic_text(self.root, self.paths["state"], json.dumps(self.state, indent=2) + "\n")

    def receipt(self, key: str) -> dict | None:
        value = self.state["steps"].get(key)
        return value if isinstance(value, dict) and value.get("status") == "complete" else None

    def mark(self, key: str, **data) -> None:
        self.state["steps"][key] = {"status": "complete", "completed_at": now(), **data}
        self.save_state()

    def started(self, key: str) -> None:
        self.state["steps"][key] = {"status": "started", "started_at": now()}
        self.save_state()

    def artifact(self, key: str) -> Path:
        spec = self.pins["artifacts"][key]
        if Path(spec["filename"]).name != spec["filename"] or not re.fullmatch(r"[0-9a-f]{64}", spec["sha256"]):
            raise common.SkillError(f"Invalid pinned artifact specification: {key}")
        path = safe_path(self.root, self.paths["downloads"] / spec["filename"])
        if not path.exists():
            if not spec["url"].startswith("https://"):
                raise common.SkillError("Artifact downloads must use the manifest's HTTPS URLs.")
            print(f"Download {spec['url']}\n  To: {path}", flush=True)
            # Exclusive creation preserves partial or competing files. A failed
            # download is retained, and a subsequent attempt refuses its bad hash.
            try:
                with urllib.request.urlopen(spec["url"], timeout=60) as response:
                    with path.open("xb") as target:
                        shutil.copyfileobj(response, target, length=1024 * 1024)
            except (OSError, ValueError) as exc:
                raise common.SkillError(f"Download failed; preserve/inspect any partial file at {path}: {exc}") from exc
        if not path.is_file() or common.sha256(path) != spec["sha256"]:
            raise common.SkillError(f"SHA-256 mismatch for {path}; it was preserved and will not be installed or overwritten.")
        self.mark(f"artifact:{key}", path=str(path), sha256=spec["sha256"], url=spec["url"])
        return path

    def inspect_repo(self, key: str, path: Path | None = None) -> dict:
        path = safe_path(self.root, path or self.paths[key])
        if not path.is_dir():
            raise common.SkillError(f"Missing {key} checkout: {path}")
        top = self.runner.capture(["git", "-C", str(path), "rev-parse", "--show-toplevel"])
        if Path(top).resolve() != path.resolve():
            raise common.SkillError(f"{path} is not its own checkout; preserving it.")
        revision = self.runner.capture(["git", "-C", str(path), "rev-parse", "HEAD"])
        dirty = self.runner.capture(["git", "-C", str(path), "status", "--porcelain", "--untracked-files=all"])
        origin = self.runner.capture(["git", "-C", str(path), "remote", "get-url", "origin"])
        spec = self.pins["repositories"][key]
        if revision != spec["revision"] or origin != spec["url"] or dirty:
            raise common.SkillError(f"Preserving {key}: different revision/origin or dirty checkout at {path}. No reset or clean was attempted.")
        return {"path": str(path), "revision": revision, "url": origin}

    def repository(self, key: str) -> dict:
        destination = safe_path(self.root, self.paths[key])
        if not destination.exists():
            staging_root = safe_path(self.root, self.root / ".bootstrap-staging")
            staging_root.mkdir(exist_ok=True)
            staging = safe_path(self.root, staging_root / key)
            if staging.exists():
                raise common.SkillError(f"Preserving partial checkout at {staging}; inspect it or use a new workspace.")
            spec = self.pins["repositories"][key]
            self.started(f"repository:{key}")
            self.runner.run(["git", "clone", spec["url"], str(staging)])
            # Checkout is allowed only in this invocation's new staging clone.
            if self.runner.capture(["git", "-C", str(staging), "status", "--porcelain"]):
                raise common.SkillError(f"New clone unexpectedly has changes; preserving {staging}.")
            self.runner.run(["git", "-C", str(staging), "checkout", "--detach", spec["revision"]])
            self.inspect_repo(key, staging)
            if destination.exists() or destination.is_symlink():
                raise common.SkillError(f"Destination appeared during cloning; preserving both paths: {destination}")
            staging.rename(destination)
        record = self.inspect_repo(key)
        self.mark(f"repository:{key}", **record)
        return record

    def conda(self, requested: str | None) -> Path:
        previous = self.receipt("conda")
        if previous and not isinstance(previous.get("path"), str):
            raise common.SkillError("Conda receipt has no valid path; preserve it for inspection.")
        if requested:
            path = Path(requested).expanduser()
            if not path.is_absolute():
                raise common.SkillError("--conda must be an absolute executable path.")
        elif previous:
            path = Path(previous["path"])
        else:
            detected = os.environ.get("CONDA_EXE") or shutil.which("conda")
            path = Path(detected) if detected else self.paths["conda"]
        path = path.absolute()
        if previous and Path(previous["path"]).resolve() != path.resolve():
            raise common.SkillError("Conda selection differs from workspace provenance; preserve the existing environment.")
        local = path == self.paths["conda"]
        if local:
            prefix = safe_path(self.root, self.root / "miniforge")
            safe_path(self.root, path)
            if not previous:
                if prefix.exists():
                    raise common.SkillError(f"Partial/unrecorded Miniforge prefix exists at {prefix}; it will not be overwritten.")
                installer = self.artifact("miniforge")
                self.started("conda")
                self.runner.run(["bash", str(installer), "-b", "-p", str(prefix)])
        if not path.is_file() or not os.access(path, os.X_OK):
            raise common.SkillError(f"Conda executable unavailable: {path}. Supply --conda with an installed executable.")
        version = self.runner.capture([str(path), "--version"])
        record = {"path": str(path), "version": version, "managed": local}
        if local:
            record["installer_sha256"] = self.pins["artifacts"]["miniforge"]["sha256"]
        self.mark("conda", **record)
        return path

    def runtime_env(self) -> dict[str, str]:
        env = common.build_environment(self.root)
        env.pop("PYTHONHOME", None)
        env.pop("PIP_USER", None)
        env["PYTHONNOUSERSITE"] = "1"
        return env

    def runtime_probe(self, *, with_sdk: bool = False) -> dict:
        python = self.paths["python"]
        safe_path(self.root, python.parent)
        # Conda commonly uses an internal python -> python3.12 symlink.
        # It is read/executed, not a write destination, and must stay contained.
        if not python.resolve().is_relative_to(self.root):
            raise common.SkillError("Runtime interpreter resolves outside the owned workspace.")
        if not python.is_file():
            raise common.SkillError(f"Incomplete runtime; missing interpreter: {python}")
        code = """
import json, os, sys
import numpy, mujoco, pinocchio, tkinter, zmq, lerobot
from pinocchio import casadi
from lerobot.robots.unitree_g1 import UnitreeG1
record = {'python': sys.version.split()[0], 'numpy': numpy.__version__,
          'mujoco': mujoco.__version__, 'pinocchio': pinocchio.__version__,
          'lerobot_file': lerobot.__file__}
"""
        if with_sdk:
            code += """
sys.path.append(os.environ['XRBT_SDK_SITE_PACKAGES'])
import xrobotoolkit_sdk
record['sdk_file'] = xrobotoolkit_sdk.__file__
"""
        code += f"\nprint({PROBE_PREFIX!r} + json.dumps(record))\n"
        record = probe_result(self.runner.capture([str(python), "-c", code], env=self.runtime_env()))
        for name in ("mujoco", "pinocchio"):
            if record.get(name) != self.pins["versions"][name]:
                raise common.SkillError(f"Runtime {name} version mismatch: {record.get(name)}")
        if not str(record.get("python", "")).startswith("3.12."):
            raise common.SkillError("Runtime Python must be 3.12.")
        if not Path(record.get("lerobot_file", "/")).resolve().is_relative_to(self.paths["lerobot"] / "src"):
            raise common.SkillError("Runtime imports LeRobot from a different checkout.")
        if with_sdk and not Path(record.get("sdk_file", "/")).resolve().is_relative_to(self.paths["sdk_site_packages"]):
            raise common.SkillError("Runtime imports XRoboToolkit SDK from an unexpected environment.")
        return record

    def verify_runtime(self) -> dict:
        repository = self.inspect_repo("lerobot")
        assets = safe_path(self.root, self.paths["assets"])
        model = safe_path(self.root, assets / self.pins["model"]["filename"])
        if not model.is_file() or common.sha256(model) != self.pins["model"]["sha256"]:
            raise common.SkillError("G1-29 URDF is missing or its pinned SHA-256 does not match.")
        if not safe_path(self.root, assets / "meshes").is_dir():
            raise common.SkillError("G1 meshes are missing; the runtime installation is incomplete.")
        config_path = safe_path(self.root, self.paths["integration"] / ".vr-sim.json")
        try:
            config = json.loads(config_path.read_text())
        except (OSError, ValueError) as exc:
            raise common.SkillError("Runtime installer configuration is missing/unreadable.") from exc
        if not isinstance(config, dict):
            raise common.SkillError("Runtime installer configuration must be a JSON object; preserve it for inspection.")
        expected = {"python": str(self.paths["python"]), "lerobot": str(self.paths["lerobot"]),
                    "assets": str(assets), "commit": self.pins["repositories"]["lerobot"]["revision"]}
        if any(config.get(key) != value for key, value in expected.items()):
            raise common.SkillError("Runtime configuration points at different paths or a different LeRobot revision.")
        return {"repository": repository, "model_sha256": self.pins["model"]["sha256"],
                "imports": self.runtime_probe()}

    def runtime(self, conda: Path) -> dict:
        if self.receipt("runtime"):
            record = self.verify_runtime()
            print("Verified completed runtime; skipping installer.")
            return record
        prefix = safe_path(self.root, self.paths["prefix"])
        config_path = safe_path(self.root, self.paths["integration"] / ".vr-sim.json")
        if prefix.exists() or config_path.exists():
            raise common.SkillError(f"Partial/unrecorded runtime exists at {prefix}. It will not be reinstalled or overwritten.")
        self.started("runtime")
        self.runner.run(["bash", str(self.paths["integration"] / "install_g1_vr_sim.sh"),
                         "--prefix", str(prefix), "--conda", str(conda)],
                        cwd=self.paths["integration"], env=self.runtime_env())
        record = self.verify_runtime()
        self.mark("runtime", **record)
        return record

    def plugin_probe(self) -> dict:
        code = f"""
import importlib.metadata as m, json
try:
    d = m.distribution('lerobot_teleoperator_g1_vr')
except m.PackageNotFoundError:
    record = {{'installed': False}}
else:
    import lerobot_teleoperator_g1_vr as p
    record = {{'installed': True, 'version': d.version, 'file': p.__file__,
               'direct_url': json.loads(d.read_text('direct_url.json') or '{{}}')}}
print({PROBE_PREFIX!r} + json.dumps(record))
"""
        return probe_result(self.runner.capture([str(self.paths["python"]), "-c", code], env=self.runtime_env()))

    def verify_plugin(self, record: dict) -> None:
        expected_url = self.paths["plugin"].as_uri()
        direct = record.get("direct_url", {})
        if not isinstance(direct, dict) or not isinstance(direct.get("dir_info", {}), dict):
            raise common.SkillError("Plugin installation provenance is malformed; preserve it for inspection.")
        if (not record.get("installed") or record.get("version") != "0.1.0"
                or direct.get("url") != expected_url or not direct.get("dir_info", {}).get("editable")
                or not Path(record.get("file", "/")).resolve().is_relative_to(self.paths["plugin"] / "src")):
            raise common.SkillError("Preserving a missing/different plugin installation; expected this workspace's pinned editable package.")

    def plugin(self) -> dict:
        record = self.plugin_probe()
        if self.receipt("plugin"):
            self.verify_plugin(record)
            print("Verified completed plugin installation; skipping pip install.")
            return record
        if record.get("installed"):
            self.verify_plugin(record)
        else:
            self.started("plugin")
            self.runner.run([str(self.paths["python"]), "-m", "pip", "install", "--no-deps",
                             "-e", str(self.paths["plugin"])], env=self.runtime_env())
            record = self.plugin_probe()
            self.verify_plugin(record)
        self.mark("plugin", **record)
        return record

    def sdk_probe(self) -> dict:
        # Standard-library venv's python links/copies are legitimate interpreter
        # plumbing. The venv directory and writable package paths stay contained.
        safe_path(self.root, self.paths["sdk"])
        safe_path(self.root, self.paths["sdk_site_packages"])
        code = f"""
import importlib.metadata as m, json, sys, xrobotoolkit_sdk
print({PROBE_PREFIX!r} + json.dumps({{'python': sys.version.split()[0],
      'version': m.version('xrobotoolkit-sdk'), 'file': xrobotoolkit_sdk.__file__}}))
"""
        record = probe_result(self.runner.capture([str(self.paths["sdk_python"]), "-c", code], env=isolation_env()))
        if (record.get("version") != self.pins["versions"]["sdk"]
                or not str(record.get("python", "")).startswith("3.12.")
                or not Path(record.get("file", "/")).resolve().is_relative_to(self.paths["sdk_site_packages"])):
            raise common.SkillError("SDK version, interpreter or import location differs from this workspace's pin.")
        return record

    def sdk(self) -> dict:
        if self.receipt("sdk"):
            record = self.sdk_probe()
            print("Verified completed SDK environment; skipping venv/pip installation.")
            return record
        path = safe_path(self.root, self.paths["sdk"])
        if path.exists():
            raise common.SkillError(f"Partial/unrecorded SDK environment exists at {path}; it will not be overwritten.")
        self.started("sdk")
        self.runner.run([SYSTEM_PYTHON, "-m", "venv", "--copies", str(path)], env=isolation_env())
        self.runner.run([str(self.paths["sdk_python"]), "-m", "pip", "install", "--only-binary=:all:",
                         f"xrobotoolkit-sdk=={self.pins['versions']['sdk']}"], env=isolation_env())
        record = self.sdk_probe()
        self.mark("sdk", **record)
        return record

    def snapshot(self, filename: str, content: str) -> str:
        path = safe_path(self.root, self.root / filename)
        content = content.rstrip() + "\n"
        if path.exists():
            if not path.is_file() or path.read_text() != content:
                raise common.SkillError(f"Provenance changed since setup: {path}. The previous snapshot was preserved.")
        else:
            with path.open("x", encoding="utf-8") as stream:
                stream.write(content)
        return common.sha256(path)

    def finish(self, conda: Path) -> None:
        repos = {key: self.inspect_repo(key) for key in ("integration", "plugin", "lerobot")}
        imports = self.runtime_probe(with_sdk=True)
        snapshots = {
            "simulation-pip-freeze.txt": self.runner.capture(
                [str(self.paths["python"]), "-m", "pip", "freeze"], env=self.runtime_env()),
            "sdk-pip-freeze.txt": self.runner.capture(
                [str(self.paths["sdk_python"]), "-m", "pip", "freeze"], env=isolation_env()),
            "conda-explicit.txt": self.runner.capture(
                [str(conda), "list", "--explicit", "--prefix", str(self.paths["prefix"] / "env")]),
            "pins-used.json": json.dumps(self.pins, indent=2, sort_keys=True),
        }
        hashes = {name: self.snapshot(name, content) for name, content in snapshots.items()}
        env = self.runtime_env()
        exports = {"G1_REPRO_ROOT": str(self.root), "XRBT_DOWNLOADS": str(self.paths["downloads"]),
                   **{key: env[key] for key in ENV_KEYS}, "PYTHONNOUSERSITE": "1"}
        lines = ["# Source this file from a local X11 desktop terminal.",
                 "unset G1_VR_LAB_SESSION_DIR G1_VR_LAB_OUTPUT_ROOT G1_VR_URDF G1_VR_MESH_DIR PYTHONHOME"]
        lines.extend(f"export {key}={shlex.quote(value)}" for key, value in exports.items())
        self.snapshot("repro.env", "\n".join(lines))
        provenance = {"profile": self.pins["profile"], "workspace": str(self.root),
                      "manifest_sha256": manifest_digest(self.pins), "repositories": repos,
                      "imports": imports, "snapshots_sha256": hashes,
                      "model_sha256": self.pins["model"]["sha256"],
                      "scope": "simulation_only", "evidence_limit": self.pins["evidence_limit"]}
        self.snapshot("provenance.json", json.dumps(provenance, indent=2, sort_keys=True))
        self.mark("installation", provenance_sha256=common.sha256(self.root / "provenance.json"))
        print("\nPinned software preparation completed. No headset or robot experiment was run.")
        print(f"source {shlex.quote(str(self.root / 'repro.env'))}")
        print(f"cd {shlex.quote(str(self.paths['integration']))}")
        print("Use the skill's precheck/capture/replay/live stages; the shared installer's CloudXR launcher is a different workflow.")

    def install(self, conda: str | None) -> None:
        if not shutil.which("git") or not Path(SYSTEM_PYTHON).is_file():
            raise common.SkillError("Git and /usr/bin/python3.12 are required. Use install-system explicitly for the manifest's host packages.")
        selected = self.conda(conda)
        self.repository("integration")
        self.repository("plugin")
        self.runtime(selected)
        self.plugin()
        self.sdk()
        self.artifact("quest_apk")
        self.artifact("pc_service")
        self.finish(selected)

    def package_versions(self) -> dict[str, str]:
        result = self.runner.capture(["dpkg-query", "-W", "-f=${binary:Package}\t${db:Status-Abbrev}\t${Version}\n",
                                      *self.pins["system_packages"]], check=False)
        versions = {}
        for line in result.splitlines():
            fields = line.split("\t")
            if len(fields) == 3 and fields[1].startswith("ii"):
                versions[fields[0].split(":", 1)[0]] = fields[2]
        return versions

    def install_system(self) -> None:
        versions = self.package_versions()
        if not all(name in versions for name in self.pins["system_packages"]):
            self.started("system_packages")
            self.runner.run(["sudo", "-n", "apt-get", "update"])
            self.runner.run(["sudo", "-n", "apt-get", "install", "-y", *self.pins["system_packages"]])
            versions = self.package_versions()
            missing = set(self.pins["system_packages"]) - versions.keys()
            if missing:
                raise common.SkillError(f"Host package installation incomplete: {', '.join(sorted(missing))}")
        self.mark("system_packages", packages=versions)
        print("Manifest host packages are installed. GPU drivers and firewall settings were not changed.")

    def install_service(self) -> None:
        deb = self.artifact("pc_service")
        fields = {name: self.runner.capture(["dpkg-deb", "--field", str(deb), name])
                  for name in ("Package", "Version", "Architecture")}
        if fields["Package"] != "roboticsservice" or fields["Architecture"] != "amd64":
            raise common.SkillError("Verified archive has unexpected native package metadata; preserve it for inspection.")
        current = self.runner.capture(["dpkg-query", "-W", "-f=${db:Status-Abbrev}\t${Version}", "roboticsservice"], check=False)
        installed = current.split("\t", 1)[1] if current.startswith("ii") and "\t" in current else None
        if installed and installed != fields["Version"]:
            raise common.SkillError(f"Existing roboticsservice {installed} differs from the pinned archive ({fields['Version']}); preserve and reconcile that installation explicitly.")
        if not installed:
            self.started("pc_service")
            self.runner.run(["sudo", "-n", "apt-get", "install", "-y", str(deb)])
            check = self.runner.capture(["dpkg-query", "-W", "-f=${db:Status-Abbrev}\t${Version}", "roboticsservice"])
            if not check.startswith("ii") or check.split("\t", 1)[-1] != fields["Version"]:
                raise common.SkillError("PC Service package installation could not be verified.")
        self.mark("pc_service", package=fields["Package"], version=fields["Version"],
                  archive_sha256=self.pins["artifacts"]["pc_service"]["sha256"])
        print("Pinned PC Service package verified. Start one service instance during precheck setup.")

    def headset_version(self, serial: str) -> str | None:
        dump = self.runner.capture(["adb", "-s", serial, "shell", "dumpsys", "package",
                                    self.pins["android_package"]], check=False)
        match = re.search(r"\bversionName=([^\s]+)", dump)
        return match.group(1) if match else None

    def install_headset(self, serial: str | None) -> None:
        if not serial or serial.strip() != serial:
            raise common.SkillError("install-headset requires --quest-serial copied from adb devices -l.")
        listing = self.runner.capture(["adb", "devices", "-l"])
        matches = [line.split() for line in listing.splitlines() if line.split() and line.split()[0] == serial]
        if len(matches) != 1 or len(matches[0]) < 2 or matches[0][1] != "device":
            raise common.SkillError("The selected Quest serial is absent, offline or unauthorized. Complete USB debugging authorization on that headset.")
        model = self.runner.capture(["adb", "-s", serial, "shell", "getprop", "ro.product.model"])
        if model not in ("Quest Pro", "Meta Quest Pro"):
            raise common.SkillError(f"Selected device reports {model!r}; this profile requires Quest Pro.")
        apk = self.artifact("quest_apk")
        match = re.fullmatch(r"XRoboToolkit-Quest-([0-9.]+)\.apk", apk.name)
        if not match:
            raise common.SkillError("Cannot identify the pinned APK version from its manifest filename.")
        expected = match.group(1)
        key = f"headset:{serial}"
        receipt = self.receipt(key)
        current = self.headset_version(serial)
        if receipt:
            if receipt.get("apk_sha256") != self.pins["artifacts"]["quest_apk"]["sha256"] or current != expected:
                raise common.SkillError("Headset installation differs from its receipt; preserve it and inspect before reinstalling.")
            print("Verified recorded headset app version; skipping installation.")
            return
        self.started(key)
        try:
            result = self.runner.capture(["adb", "-s", serial, "install", "-r", str(apk)])
        except common.SkillError as exc:
            raise common.SkillError(f"Headset installation failed. No uninstall or downgrade was attempted; inspect the signature/version error. {exc}") from exc
        if "Success" not in result or self.headset_version(serial) != expected:
            raise common.SkillError("Headset install/version verification failed. Preserve the current app; no uninstall was attempted.")
        self.mark(key, serial=serial, model=model, package=self.pins["android_package"], version=expected,
                  apk_sha256=self.pins["artifacts"]["quest_apk"]["sha256"])
        print(f"XRoboToolkit-Quest {expected} installed and verified on the selected Quest Pro.")


def plan(args: argparse.Namespace, pins: dict) -> None:
    """Print actions only; no subprocess, directory creation, writes or network."""
    root = workspace_path(args.workspace)
    paths = common.layout(root)
    previous_conda = None
    if paths["state"].is_file() and not paths["state"].is_symlink():
        try:
            state = json.loads(paths["state"].read_text())
            if isinstance(state, dict) and isinstance(state.get("steps"), dict):
                receipt = state["steps"].get("conda")
                if isinstance(receipt, dict) and receipt.get("status") == "complete" and isinstance(receipt.get("path"), str):
                    previous_conda = receipt["path"]
        except (OSError, ValueError):
            pass  # Execution will refuse unreadable state; planning never repairs it.
    selected = args.conda or previous_conda or os.environ.get("CONDA_EXE") or shutil.which("conda") or str(paths["conda"])
    selected = str(Path(selected).expanduser().absolute())
    if args.conda and not Path(args.conda).expanduser().is_absolute():
        raise common.SkillError("--conda must be an absolute executable path.")
    print(f"PLAN ONLY — profile {pins['profile']}\nWorkspace: {root}")
    print("Execution requires Ubuntu 24.04 x86_64. Refuse unowned nonempty paths, symlink escapes, changed pins and dirty/different checkouts.")
    print("Completed steps are verified and skipped. Partial environments are preserved and cause a stop.")

    def command(argv: list[str]) -> None:
        print("  $ " + shlex.join(argv))

    def download(key: str) -> Path:
        spec = pins["artifacts"][key]
        path = paths["downloads"] / spec["filename"]
        print(f"  Download only if absent: {spec['url']}\n  Destination: {path}\n  Require SHA-256: {spec['sha256']}")
        return path

    action = args.action
    if action == "plan":
        action = "install"
    print(f"Action: {action}; create/verify ownership marker and retain command logs under {paths['logs']}.")
    if action == "install-system":
        command(["dpkg-query", "-W", *pins["system_packages"]])
        print("  If any manifest package is missing:")
        command(["sudo", "-n", "apt-get", "update"])
        command(["sudo", "-n", "apt-get", "install", "-y", *pins["system_packages"]])
    elif action == "install-service":
        deb = download("pc_service")
        for field in ("Package", "Version", "Architecture"):
            command(["dpkg-deb", "--field", str(deb), field])
        command(["dpkg-query", "-W", "roboticsservice"])
        print("  If absent, install; preserve an existing different version:")
        command(["sudo", "-n", "apt-get", "install", "-y", str(deb)])
    elif action == "install-headset":
        serial = args.quest_serial or "CHOSEN_AUTHORIZED_QUEST_PRO_SERIAL"
        command(["adb", "devices", "-l"])
        command(["adb", "-s", serial, "shell", "getprop", "ro.product.model"])
        print("  Require the exact selected authorized serial and model Quest Pro.")
        apk = download("quest_apk")
        command(["adb", "-s", serial, "install", "-r", str(apk)])
        command(["adb", "-s", serial, "shell", "dumpsys", "package", pins["android_package"]])
        print("  Stop on a signature/version error; never uninstall or add a downgrade flag.")
    else:
        if selected == str(paths["conda"]):
            installer = download("miniforge")
            command(["bash", str(installer), "-b", "-p", str(root / "miniforge")])
        print(f"  Conda: {selected}; a completed workspace reuses its recorded Conda selection.")
        command([selected, "--version"])
        for key in ("integration", "plugin"):
            staging = root / ".bootstrap-staging" / key
            command(["git", "clone", pins["repositories"][key]["url"], str(staging)])
            command(["git", "-C", str(staging), "checkout", "--detach", pins["repositories"][key]["revision"]])
            print(f"  Verify clean exact checkout/origin, then rename {staging} to {paths[key]} if destination is absent.")
        command(["bash", str(paths["integration"] / "install_g1_vr_sim.sh"),
                 "--prefix", str(paths["prefix"]), "--conda", selected])
        command([str(paths["python"]), "-m", "pip", "install", "--no-deps", "-e", str(paths["plugin"])])
        command([SYSTEM_PYTHON, "-m", "venv", "--copies", str(paths["sdk"])])
        command([str(paths["sdk_python"]), "-m", "pip", "install", "--only-binary=:all:", f"xrobotoolkit-sdk=={pins['versions']['sdk']}"])
        download("quest_apk")
        download("pc_service")
        print(f"  Verify LeRobot {pins['repositories']['lerobot']['revision']}, native imports and model SHA-256 {pins['model']['sha256']}.")
        print("  Verify editable plugin and isolated SDK imports; append SDK package path after simulation packages.")
        command([str(paths["python"]), "-m", "pip", "freeze"])
        command([str(paths["sdk_python"]), "-m", "pip", "freeze"])
        command([selected, "list", "--explicit", "--prefix", str(paths["prefix"] / "env")])
        print("  Save immutable dependency/provenance snapshots, repro.env, and completed receipts.")
        print("  The shared installer also installs CloudXR dependencies; use the pinned lab scripts for XRoboToolkit.")
        print("  PC Service installation, headset installation, experiment execution, driver changes and firewall changes are not part of this command.")
    print("No actions were executed.")


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("action", choices=("plan", "install", "install-system", "install-service", "install-headset"))
    result.add_argument("--workspace", required=True, help="Dedicated absolute empty or previously owned workspace")
    result.add_argument("--conda", help="Existing absolute conda executable; otherwise detect or install pinned private Miniforge")
    result.add_argument("--quest-serial", help="Exact authorized Quest Pro serial from adb devices -l")
    result.add_argument("--dry-run", action="store_true", help="Print the selected action without any write, subprocess or network")
    return result


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    try:
        pins = common.load_pins()
        if args.action == "plan" or args.dry_run:
            plan(args, pins)
            return 0
        common.assert_supported_host()
        helper = Bootstrap(args.workspace, pins=pins)
        helper.own_workspace()
        if args.action == "install":
            helper.install(args.conda)
        elif args.action == "install-system":
            helper.install_system()
        elif args.action == "install-service":
            helper.install_service()
        else:
            helper.install_headset(args.quest_serial)
        return 0
    except (common.SkillError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
