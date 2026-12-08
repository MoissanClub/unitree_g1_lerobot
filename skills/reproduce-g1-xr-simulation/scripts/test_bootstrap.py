"""Focused provenance/idempotence tests; no packages or devices are installed."""

from __future__ import annotations

from contextlib import redirect_stdout
import copy
import hashlib
import io
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest import mock

import bootstrap
import common


class BootstrapTests(unittest.TestCase):
    def setUp(self):
        # Keep all test writes under the skill; clean only this owned temporary tree.
        self.temporary = tempfile.TemporaryDirectory(prefix=".bootstrap-test-", dir=common.SKILL_ROOT)
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name)
        self.root = self.base / "workspace"
        self.pins = copy.deepcopy(common.load_pins())
        self.runner = mock.Mock(spec=bootstrap.Runner)
        self.helper = bootstrap.Bootstrap(self.root, pins=self.pins, runner=self.runner)

    def own(self):
        self.helper.own_workspace()

    def test_plan_and_all_dry_runs_never_execute_or_write(self):
        actions = ("plan", "install", "install-system", "install-service", "install-headset")
        with mock.patch.object(bootstrap.subprocess, "run") as run, \
             mock.patch.object(bootstrap.urllib.request, "urlopen") as network, \
             mock.patch.object(common, "assert_supported_host") as host:
            for action in actions:
                args = [action, "--workspace", str(self.root)]
                if action != "plan":
                    args.append("--dry-run")
                with redirect_stdout(io.StringIO()):
                    self.assertEqual(bootstrap.main(args), 0)
                self.assertFalse(self.root.exists())
            run.assert_not_called()
            network.assert_not_called()
            host.assert_not_called()

    def test_plan_does_not_change_existing_owned_state(self):
        self.own()
        state = self.helper.paths["state"].read_bytes()
        files = set(self.root.rglob("*"))
        with redirect_stdout(io.StringIO()):
            self.assertEqual(bootstrap.main(["plan", "--workspace", str(self.root)]), 0)
        self.assertEqual(self.helper.paths["state"].read_bytes(), state)
        self.assertEqual(set(self.root.rglob("*")), files)

    def test_unowned_nonempty_workspace_is_preserved(self):
        self.root.mkdir()
        sentinel = self.root / "operator-notes.txt"
        sentinel.write_text("Keep this\n")
        with self.assertRaisesRegex(common.SkillError, "unowned nonempty"):
            self.own()
        self.assertEqual(sentinel.read_text(), "Keep this\n")
        self.assertFalse(self.helper.paths["state"].exists())

    def test_owned_workspace_resume_preserves_receipts(self):
        self.own()
        self.helper.mark("example", token="verified")
        resumed = bootstrap.Bootstrap(self.root, pins=self.pins, runner=self.runner)
        resumed.own_workspace()
        self.assertEqual(resumed.receipt("example")["token"], "verified")

    def test_changed_profile_or_manifest_is_rejected(self):
        self.own()
        original = self.helper.paths["state"].read_bytes()
        changed = copy.deepcopy(self.pins)
        changed["versions"]["sdk"] = "9.9.9"
        resumed = bootstrap.Bootstrap(self.root, pins=changed, runner=self.runner)
        with self.assertRaisesRegex(common.SkillError, "ownership, profile or pins differ"):
            resumed.own_workspace()
        self.assertEqual(self.helper.paths["state"].read_bytes(), original)

    def test_non_object_state_is_rejected_without_rewriting(self):
        self.root.mkdir()
        state_path = self.helper.paths["state"]
        state_path.write_text("[]\n")
        with self.assertRaisesRegex(common.SkillError, "state must be an object"):
            self.own()
        self.assertEqual(state_path.read_text(), "[]\n")

    def test_relative_and_symlink_workspace_are_rejected(self):
        with self.assertRaises(common.SkillError):
            bootstrap.workspace_path("relative/path")
        self.root.symlink_to(self.base / "outside", target_is_directory=True)
        with self.assertRaisesRegex(common.SkillError, "symlink"):
            bootstrap.Bootstrap(self.root)

    def test_nested_symlink_escape_is_refused(self):
        self.own()
        outside = self.base / "outside"
        outside.mkdir()
        (self.root / "miniforge").symlink_to(outside, target_is_directory=True)
        with self.assertRaisesRegex(common.SkillError, "symlink"):
            self.helper.conda(str(self.helper.paths["conda"]))
        self.runner.run.assert_not_called()

    def artifact_fixture(self, data=b"verified artifact", key="quest_apk"):
        self.pins["artifacts"][key]["sha256"] = hashlib.sha256(data).hexdigest()
        # Fixture is configured before ownership so its manifest is consistent.
        self.own()
        path = self.helper.paths["downloads"] / self.pins["artifacts"][key]["filename"]
        return path, data

    def test_valid_existing_artifact_is_idempotent_without_network(self):
        path, data = self.artifact_fixture()
        path.write_bytes(data)
        with mock.patch.object(bootstrap.urllib.request, "urlopen") as network:
            self.assertEqual(self.helper.artifact("quest_apk"), path)
            self.assertEqual(self.helper.artifact("quest_apk"), path)
            network.assert_not_called()
        self.assertEqual(path.read_bytes(), data)
        self.assertEqual(self.helper.receipt("artifact:quest_apk")["sha256"], hashlib.sha256(data).hexdigest())

    def test_existing_bad_hash_is_preserved_and_never_installed(self):
        path, _ = self.artifact_fixture(key="miniforge")
        path.write_bytes(b"incorrect existing bytes")
        with mock.patch.object(bootstrap.urllib.request, "urlopen") as network:
            with self.assertRaisesRegex(common.SkillError, "SHA-256 mismatch"):
                self.helper.conda(str(self.helper.paths["conda"]))
            network.assert_not_called()
        self.runner.run.assert_not_called()
        self.assertEqual(path.read_bytes(), b"incorrect existing bytes")

    def test_download_hash_mismatch_retains_bytes_without_receipt(self):
        path, _ = self.artifact_fixture()
        with mock.patch.object(bootstrap.urllib.request, "urlopen", return_value=io.BytesIO(b"wrong bytes")):
            with self.assertRaisesRegex(common.SkillError, "SHA-256 mismatch"):
                self.helper.artifact("quest_apk")
        self.assertEqual(path.read_bytes(), b"wrong bytes")
        self.assertIsNone(self.helper.receipt("artifact:quest_apk"))

    def test_download_success_and_second_call_uses_hash_receipt(self):
        path, data = self.artifact_fixture()
        with mock.patch.object(bootstrap.urllib.request, "urlopen", return_value=io.BytesIO(data)) as network:
            self.assertEqual(self.helper.artifact("quest_apk"), path)
            self.assertEqual(self.helper.artifact("quest_apk"), path)
            self.assertEqual(network.call_count, 1)

    def test_partial_runtime_is_not_reinstalled(self):
        self.own()
        self.helper.paths["prefix"].mkdir(parents=True)
        sentinel = self.helper.paths["prefix"] / "partial-user-data"
        sentinel.write_text("preserve")
        with self.assertRaisesRegex(common.SkillError, "Partial/unrecorded runtime"):
            self.helper.runtime(Path("/opt/conda/bin/conda"))
        self.runner.run.assert_not_called()
        self.assertEqual(sentinel.read_text(), "preserve")

    def test_unrecorded_installer_configuration_is_not_replaced(self):
        self.own()
        self.helper.paths["integration"].mkdir()
        configuration = self.helper.paths["integration"] / ".vr-sim.json"
        configuration.write_text('{"python":"/existing/environment/bin/python"}\n')
        original = configuration.read_bytes()
        with self.assertRaisesRegex(common.SkillError, "Partial/unrecorded runtime"):
            self.helper.runtime(Path("/opt/conda/bin/conda"))
        self.runner.run.assert_not_called()
        self.assertEqual(configuration.read_bytes(), original)

    def test_completed_runtime_verifies_and_skips_expensive_installer(self):
        self.own()
        self.helper.mark("runtime", imports={"mujoco": "3.12.0"})
        expected = {"imports": {"mujoco": "3.12.0"}}
        with mock.patch.object(self.helper, "verify_runtime", return_value=expected) as verify:
            for _ in range(2):
                self.assertEqual(self.helper.runtime(Path("/opt/conda/bin/conda")), expected)
            self.assertEqual(verify.call_count, 2)
        self.runner.run.assert_not_called()

    def test_invalid_completed_runtime_is_preserved(self):
        self.own()
        self.helper.mark("runtime")
        with mock.patch.object(self.helper, "verify_runtime", side_effect=common.SkillError("model mismatch")):
            with self.assertRaisesRegex(common.SkillError, "model mismatch"):
                self.helper.runtime(Path("/opt/conda/bin/conda"))
        self.runner.run.assert_not_called()

    def test_non_object_runtime_configuration_is_rejected(self):
        model_data = b"test model"
        self.pins["model"]["sha256"] = hashlib.sha256(model_data).hexdigest()
        self.own()
        (self.helper.paths["assets"] / "meshes").mkdir(parents=True)
        (self.helper.paths["assets"] / self.pins["model"]["filename"]).write_bytes(model_data)
        config = self.helper.paths["integration"] / ".vr-sim.json"
        config.write_text("[]\n")
        with mock.patch.object(self.helper, "inspect_repo", return_value={}), \
             mock.patch.object(self.helper, "runtime_probe") as probe:
            with self.assertRaisesRegex(common.SkillError, "configuration must be a JSON object"):
                self.helper.verify_runtime()
            probe.assert_not_called()
        self.assertEqual(config.read_text(), "[]\n")

    def test_partial_sdk_is_not_recreated(self):
        self.own()
        self.helper.paths["sdk"].mkdir()
        with self.assertRaisesRegex(common.SkillError, "Partial/unrecorded SDK"):
            self.helper.sdk()
        self.runner.run.assert_not_called()

    def test_completed_sdk_skips_venv_and_pip(self):
        self.own()
        self.helper.mark("sdk", version="1.1.0")
        expected = {"version": "1.1.0"}
        with mock.patch.object(self.helper, "sdk_probe", return_value=expected):
            self.assertEqual(self.helper.sdk(), expected)
        self.runner.run.assert_not_called()

    def test_different_plugin_is_not_replaced(self):
        self.own()
        record = {"installed": True, "version": "0.1.0", "file": "/elsewhere/plugin.py",
                  "direct_url": {"url": "file:///elsewhere", "dir_info": {"editable": True}}}
        with mock.patch.object(self.helper, "plugin_probe", return_value=record):
            with self.assertRaisesRegex(common.SkillError, "different plugin installation"):
                self.helper.plugin()
        self.runner.run.assert_not_called()

    def test_snapshot_drift_is_rejected_without_rewriting(self):
        self.own()
        self.helper.snapshot("simulation-pip-freeze.txt", "mujoco==3.12.0")
        with self.assertRaisesRegex(common.SkillError, "Provenance changed"):
            self.helper.snapshot("simulation-pip-freeze.txt", "mujoco==99.0")
        self.assertEqual((self.root / "simulation-pip-freeze.txt").read_text(), "mujoco==3.12.0\n")

    def test_selected_headset_must_be_authorized_before_download(self):
        self.own()
        self.runner.capture.return_value = "List of devices attached\nCHOSEN unauthorized\nOTHER device\n"
        with mock.patch.object(self.helper, "artifact") as artifact:
            with self.assertRaisesRegex(common.SkillError, "unauthorized"):
                self.helper.install_headset("CHOSEN")
            artifact.assert_not_called()
        self.runner.run.assert_not_called()

    def test_wrong_headset_model_is_preserved(self):
        self.own()
        self.runner.capture.side_effect = ["List of devices attached\nCHOSEN device\n", "Quest 3"]
        with mock.patch.object(self.helper, "artifact") as artifact:
            with self.assertRaisesRegex(common.SkillError, "requires Quest Pro"):
                self.helper.install_headset("CHOSEN")
            artifact.assert_not_called()

    def test_signature_error_never_triggers_uninstall_or_downgrade(self):
        path, data = self.artifact_fixture()
        path.write_bytes(data)
        self.runner.capture.side_effect = ["List of devices attached\nCHOSEN device\n", "Quest Pro", "",
                                           common.SkillError("INSTALL_FAILED_UPDATE_INCOMPATIBLE")]
        with self.assertRaisesRegex(common.SkillError, "No uninstall or downgrade"):
            self.helper.install_headset("CHOSEN")
        commands = [call.args[0] for call in self.runner.capture.call_args_list]
        self.assertFalse(any("uninstall" in command or "-d" in command for command in commands))
        self.assertIsNone(self.helper.receipt("headset:CHOSEN"))

    def test_existing_different_pc_service_is_preserved(self):
        path, data = self.artifact_fixture(key="pc_service")
        path.write_bytes(data)
        self.runner.capture.side_effect = ["roboticsservice", "1.0.0", "amd64", "ii \t9.0.0"]
        with self.assertRaisesRegex(common.SkillError, "differs from the pinned archive"):
            self.helper.install_service()
        self.runner.run.assert_not_called()

    def test_privileged_commands_use_noninteractive_sudo(self):
        path, data = self.artifact_fixture(key="pc_service")
        path.write_bytes(data)
        versions = {name: "fixture" for name in self.pins["system_packages"]}
        with mock.patch.object(self.helper, "package_versions", side_effect=[{}, versions]):
            self.helper.install_system()
        self.runner.capture.side_effect = ["roboticsservice", "1.0.0", "amd64", "", "ii \t1.0.0"]
        self.helper.install_service()
        commands = [call.args[0] for call in self.runner.run.call_args_list]
        self.assertEqual(len(commands), 3)
        for command in commands:
            self.assertEqual(command[:3], ["sudo", "-n", "apt-get"])

    def test_sudo_failure_requests_local_authorization_without_password_prompt(self):
        self.own()
        runner = bootstrap.Runner(self.root, self.helper.paths["logs"])
        argv = ["sudo", "-n", "apt-get", "update"]
        with mock.patch.object(bootstrap.subprocess, "run",
                               return_value=subprocess.CompletedProcess(argv, 1)) as execute, \
             redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(common.SkillError, "sudo -v in a local terminal"):
                runner.run(argv)
        self.assertEqual(execute.call_args.args[0], argv)
        self.assertNotIn("input", execute.call_args.kwargs)

    def test_privileged_dry_run_plans_include_sudo_noninteractive_flag(self):
        for action in ("install-system", "install-service"):
            output = io.StringIO()
            with redirect_stdout(output):
                self.assertEqual(bootstrap.main([action, "--workspace", str(self.root), "--dry-run"]), 0)
            self.assertIn("sudo -n apt-get", output.getvalue())
            self.assertNotIn("sudo apt-get", output.getvalue())
        self.assertFalse(self.root.exists())


@unittest.skipUnless(shutil.which("git"), "Git is required for local preservation tests")
class GitPreservationTests(unittest.TestCase):
    """Use local repos to test real Git status semantics; never access network."""

    setUp = BootstrapTests.setUp
    own = BootstrapTests.own

    def local_repo(self):
        source = self.base / "source"
        source.mkdir()
        def git(*args):
            return subprocess.run(["git", "-C", str(source), *args], check=True,
                                  text=True, capture_output=True).stdout.strip()
        git("init")
        git("config", "user.name", "Bootstrap Test")
        git("config", "user.email", "bootstrap-test@example.invalid")
        (source / "README.md").write_text("original\n")
        git("add", "README.md")
        git("commit", "-m", "fixture")
        self.pins["repositories"]["integration"] = {"url": str(source), "revision": git("rev-parse", "HEAD")}
        self.helper = bootstrap.Bootstrap(self.root, pins=self.pins)
        self.own()
        return source

    def test_exact_existing_repo_is_reused_without_clone_or_checkout(self):
        self.local_repo()
        with redirect_stdout(io.StringIO()):
            first = self.helper.repository("integration")
        with mock.patch.object(self.helper.runner, "run") as mutations:
            second = self.helper.repository("integration")
            mutations.assert_not_called()
        self.assertEqual(first, second)

    def test_dirty_checkout_and_untracked_notes_are_not_reset_or_removed(self):
        self.local_repo()
        with redirect_stdout(io.StringIO()):
            self.helper.repository("integration")
        checkout = self.helper.paths["integration"]
        readme = checkout / "README.md"
        notes = checkout / "operator-notes.txt"
        readme.write_text("operator edit\n")
        notes.write_text("untracked notes\n")
        with mock.patch.object(self.helper.runner, "run") as mutations:
            with self.assertRaisesRegex(common.SkillError, "dirty checkout"):
                self.helper.repository("integration")
            mutations.assert_not_called()
        self.assertEqual(readme.read_text(), "operator edit\n")
        self.assertEqual(notes.read_text(), "untracked notes\n")

    def test_wrong_pinned_revision_does_not_checkout_over_existing_tree(self):
        self.local_repo()
        with redirect_stdout(io.StringIO()):
            self.helper.repository("integration")
        checkout = self.helper.paths["integration"]
        original = self.helper.runner.capture(["git", "-C", str(checkout), "rev-parse", "HEAD"])
        self.pins["repositories"]["integration"]["revision"] = "0" * 40
        with mock.patch.object(self.helper.runner, "run") as mutations:
            with self.assertRaisesRegex(common.SkillError, "different revision"):
                self.helper.repository("integration")
            mutations.assert_not_called()
        self.assertEqual(self.helper.runner.capture(["git", "-C", str(checkout), "rev-parse", "HEAD"]), original)


if __name__ == "__main__":
    unittest.main()
