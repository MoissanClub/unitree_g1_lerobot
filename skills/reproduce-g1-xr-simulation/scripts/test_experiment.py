#!/usr/bin/env python3
"""Hardware-free behavior tests for experiment planning and evidence review."""

import sys
sys.dont_write_bytecode = True

from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest import mock

import experiment as experiment


def record(sequence=0, state="ready", left=False, right=False, clipped=False):
    return {"sequence": sequence, "source_state": state, "left_engaged": left,
            "right_engaged": right, "held": not (left or right),
            "maximum_command_delta_rad": 0.1, "ik_status": "converged",
            "seed_clipped": clipped, "maximum_seed_limit_violation_rad": 0.02 if clipped else 0.0}


class WorkspaceTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name) / "owned-workspace"

    def fixture(self):
        paths = experiment.layout(self.root)
        paths["root"].mkdir()
        paths["state"].write_text(json.dumps({"profile": experiment.load_pins()["profile"], "workspace": str(paths["root"])}))
        for key in ("integration", "plugin", "lerobot", "sdk_site_packages", "assets"):
            paths[key].mkdir(parents=True, exist_ok=True)
        paths["python"].parent.mkdir(parents=True, exist_ok=True)
        paths["python"].write_text("not-an-executable-fixture")
        (paths["assets"] / "g1_29.urdf").write_text("fixture")
        (paths["assets"] / "meshes").mkdir()
        session = paths["output"] / "20261208-010203"
        session.mkdir(parents=True)
        (session / "precheck.passed").write_text("passed\n")
        (paths["output"] / "current-session").write_text(str(session) + "\n")
        return paths, session

    def invoke(self, *arguments):
        stdout, stderr = io.StringIO(), io.StringIO()
        with redirect_stdout(stdout), redirect_stderr(stderr):
            status = experiment.main(list(arguments))
        return status, stdout.getvalue(), stderr.getvalue()

    def test_every_dry_run_starts_no_process_and_creates_no_workspace(self):
        cases = [
            ["doctor"], ["precheck"], ["synthetic", "--headless"],
            ["record", "--label", "right-01", "--expect", "right"],
            ["validate", "--label", "right-01", "--expect", "right"],
            ["replay", "--trace", str(self.root / "prior" / "right-01"), "--expect", "right", "--headless"],
            ["live"], ["report"],
        ]
        with mock.patch.object(experiment.subprocess, "run", side_effect=AssertionError("Dry-run launched a subprocess")), \
             mock.patch.object(Path, "mkdir", side_effect=AssertionError("Dry-run created a directory")), \
             mock.patch.object(Path, "write_text", side_effect=AssertionError("Dry-run wrote a file")), \
             mock.patch.object(experiment.os, "open", side_effect=AssertionError("Dry-run opened a lock/output")):
            for arguments in cases:
                with self.subTest(arguments=arguments):
                    status, text, error = self.invoke(*arguments, "--workspace", str(self.root), "--dry-run")
                    self.assertEqual(status, 0, error)
                    plan = json.loads(text)
                    self.assertFalse(plan["files_written"])
                    self.assertFalse(plan["subprocesses_started"])
                    self.assertTrue(plan["commands"])
                    self.assertTrue(all(entry["argv"] and entry["shell"] for entry in plan["commands"]))
        self.assertFalse(self.root.exists())

    def test_real_cli_dry_run_and_default_live_donning(self):
        completed = subprocess.run([sys.executable, "-B", str(Path(experiment.__file__)), "live",
                                    "--workspace", str(self.root), "--dry-run"],
                                   capture_output=True, text=True, check=False)
        self.assertEqual(completed.returncode, 0, completed.stderr)
        plan = json.loads(completed.stdout)
        self.assertIn("05_live_e2e.sh", plan["commands"][0]["shell"])
        self.assertEqual(plan["commands"][0]["argv"][-2:], ["--duration-s", "60"])
        self.assertEqual(plan["environment"]["G1_VR_DONNING_SECONDS"], "30")
        self.assertFalse(self.root.exists())

    def test_record_instruction_and_automatic_validation(self):
        args = experiment.parser().parse_args(["record", "--workspace", str(self.root), "--label", "left-01", "--expect", "left"])
        commands = experiment.command_plan(args, experiment.validate_args(args))
        self.assertEqual(len(commands), 2)
        self.assertIn("02_record_trace.sh", commands[0][1])
        self.assertIn("released for two seconds", commands[0][-1])
        self.assertIn("right controller still", commands[0][-1])
        self.assertIn("03_check_trace.sh", commands[1][1])
        self.assertEqual(commands[1][-2:], ["--expect", "left"])

    def test_synthetic_commands_are_concrete_lowercase_and_headless(self):
        args = experiment.parser().parse_args(["synthetic", "--workspace", str(self.root), "--headless"])
        commands = experiment.command_plan(args, experiment.validate_args(args))
        self.assertEqual(len(commands), 3)
        path = Path(args.synthetic_trace)
        self.assertTrue(path.is_relative_to(self.root))
        self.assertEqual(experiment.label(path.name), path.name)
        self.assertIn("synthesize_g1_vr_trace.py", commands[0][2])
        self.assertEqual(commands[2][-1], "--headless")

    def test_invalid_arguments_do_not_start_processes(self):
        cases = [
            ["precheck", "--workspace", "relative"],
            ["live", "--workspace", str(self.root), "--duration-s", "10"],
            ["live", "--workspace", str(self.root), "--donning-s", "0"],
            ["record", "--workspace", str(self.root), "--label", "r", "--expect", "right", "--duration-s", "1"],
            ["replay", "--workspace", str(self.root), "--trace", str(Path(self.temporary.name) / "outside"), "--expect", "right"],
        ]
        with mock.patch.object(experiment.subprocess, "run", side_effect=AssertionError("Unexpected process")):
            for arguments in cases:
                with self.subTest(arguments=arguments):
                    status, _, error = self.invoke(*arguments, "--dry-run")
                    self.assertEqual(status, 2)
                    self.assertIn("ERROR", error)

    def test_owned_state_and_symlink_boundaries(self):
        paths, session = self.fixture()
        outside = Path(self.temporary.name) / "outside"
        outside.mkdir()
        (self.root / "escape").symlink_to(outside, target_is_directory=True)
        status, _, _ = self.invoke("replay", "--workspace", str(self.root), "--trace", str(self.root / "escape"), "--expect", "right", "--dry-run")
        self.assertEqual(status, 2)
        (paths["output"] / "current-session").write_text(str(outside) + "\n")
        status, _, error = self.invoke("report", "--workspace", str(self.root))
        self.assertEqual(status, 2)
        self.assertIn("beneath", error)
        paths["state"].write_text('{"profile":"wrong", "workspace":"wrong"}')
        with mock.patch.object(experiment.subprocess, "run", side_effect=AssertionError("Unexpected process")):
            status, _, error = self.invoke("live", "--workspace", str(self.root), "--dry-run")
        self.assertEqual(status, 2)
        self.assertIn("ownership/profile", error)

    def test_malformed_state_is_actionable(self):
        paths, _ = self.fixture()
        paths["state"].write_text("{broken")
        status, _, error = self.invoke("report", "--workspace", str(self.root))
        self.assertEqual(status, 2)
        self.assertIn("state is unreadable", error)

    def test_model_hash_mismatch_refuses_execution(self):
        paths, _ = self.fixture()
        with self.assertRaisesRegex(experiment.SkillError, "SHA-256 mismatch"):
            experiment.verify_model(paths)

    def test_stage_lock_blocks_competing_stage(self):
        paths, _ = self.fixture()
        with experiment.stage_lock(paths):
            with self.assertRaisesRegex(experiment.SkillError, "Another stage"):
                with experiment.stage_lock(paths):
                    self.fail("Competing stage acquired lock")

    def test_existing_trace_is_preserved_and_handoff_requires_tty(self):
        paths, session = self.fixture()
        existing = session / "traces" / "right-01"
        existing.mkdir(parents=True)
        (existing / "data").write_text("do not replace")
        args = experiment.parser().parse_args(["record", "--workspace", str(self.root), "--label", "right-01", "--expect", "right"])
        plan = experiment.command_plan(args, paths)
        with mock.patch.object(experiment, "assert_supported_host"), \
             mock.patch.object(experiment, "verify_checkouts"), \
             mock.patch.object(experiment, "verify_model"), \
             mock.patch.object(experiment, "inspect_consumers", return_value=[]), \
             mock.patch.object(experiment.sys.stdin, "isatty", return_value=True), \
             mock.patch.object(experiment.subprocess, "run", side_effect=AssertionError("Unexpected launch")):
            with self.assertRaisesRegex(experiment.SkillError, "Trace already exists"):
                experiment.execute(args, paths, plan)
        self.assertEqual((existing / "data").read_text(), "do not replace")
        with mock.patch.object(experiment, "assert_supported_host"), \
             mock.patch.object(experiment, "verify_checkouts"), \
             mock.patch.object(experiment, "verify_model"), \
             mock.patch.object(experiment.sys.stdin, "isatty", return_value=False):
            with self.assertRaisesRegex(experiment.SkillError, "interactive terminal"):
                experiment.execute(args, paths, plan)

    def test_preexisting_validation_is_archived_even_when_new_command_fails(self):
        paths, session = self.fixture()
        (session / "traces" / "right-01").mkdir(parents=True)
        (session / "checks").mkdir()
        previous = '{"passed":false,"issues":["all stale"]}'
        (session / "checks" / "right-01.json").write_text(previous)
        args = experiment.parser().parse_args(["validate", "--workspace", str(self.root), "--label", "right-01", "--expect", "right"])
        with mock.patch.object(experiment, "assert_supported_host"), \
             mock.patch.object(experiment, "verify_checkouts"), \
             mock.patch.object(experiment, "verify_model"), \
             mock.patch.object(experiment.subprocess, "run", return_value=subprocess.CompletedProcess([], 1)), \
             redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            status = experiment.execute(args, paths, experiment.command_plan(args, paths))
        self.assertEqual(status, 1)
        archived = list((session / "checks" / "history").glob("right-01-*.json"))
        self.assertEqual(len(archived), 1)
        self.assertEqual(archived[0].read_text(), previous)

    def test_sdk_consumer_inspection(self):
        text = "1234 python3 /some/path/record_xrobotoolkit_trace.py --label right\n1235 /usr/bin/bash\n1236 python3 /other/run_supervised_g1_29_vr.py\n"
        with mock.patch.object(experiment, "capture", return_value=(0, text)):
            self.assertEqual([entry["pid"] for entry in experiment.inspect_consumers()], [1234, 1236])

    def test_doctor_checks_import_origins_and_sdk_version_without_writes(self):
        paths, _ = self.fixture()
        payload = {"python": "3.12.14", "executable": str(paths["python"]), "sdk_version": "1.0.0", "modules": {
            "mujoco": {"version": "3.12.0"}, "pinocchio": {"version": "3.9.0"},
            "lerobot": {"path": str(paths["lerobot"] / "src/lerobot/__init__.py")},
            "lerobot_teleoperator_g1_vr": {"path": "/unexpected/plugin/__init__.py"},
            "xrobotoolkit_sdk": {"path": str(paths["sdk_site_packages"] / "xrobotoolkit_sdk.so")},
        }}
        commands = []
        def probe(argv, *unused, **kwargs):
            commands.append(argv)
            if argv[0] == "xrandr":
                return 0, "Screen 0: minimum 8 x 8, current 1920 x 1080, maximum 32767 x 32767"
            if argv[0] == "ffmpeg":
                return 0, "V....D h264_nvenc NVIDIA encoder"
            if argv[0] == "ss":
                return 0, "LISTEN 0 4096 127.0.0.1:60061 0.0.0.0:*\nLISTEN 0 4096 0.0.0.0:63901 0.0.0.0:*"
            if argv[0] == str(paths["python"]):
                return 0, json.dumps(payload)
            return 0, "NVIDIA test GPU, 000.00"
        args = experiment.parser().parse_args(["doctor", "--workspace", str(self.root)])
        with mock.patch.object(experiment, "assert_supported_host"), \
             mock.patch.object(experiment, "verify_checkouts", return_value={"plugin": "pinned"}), \
             mock.patch.object(experiment, "verify_model"), \
             mock.patch.object(experiment, "inspect_consumers", return_value=[]), \
             mock.patch.object(experiment, "capture", side_effect=probe), \
             mock.patch.object(experiment.shutil, "which", side_effect=lambda tool: "/usr/bin/" + tool), \
             mock.patch.dict(experiment.os.environ, {"DISPLAY": ":1", "XDG_SESSION_TYPE": "x11"}), \
             mock.patch.object(Path, "mkdir", side_effect=AssertionError("Doctor wrote a directory")), \
             mock.patch.object(Path, "write_text", side_effect=AssertionError("Doctor wrote a file")):
            result = experiment.doctor(args, paths)
        self.assertTrue(any("SDK version" in blocker for blocker in result["blockers"]))
        self.assertTrue(any("import path for lerobot_teleoperator" in blocker for blocker in result["blockers"]))
        self.assertEqual(result["checks"]["graphics"]["observed_dimensions"], [1920, 1080])
        self.assertTrue(any(argv[0] == str(paths["python"]) for argv in commands))

    def test_doctor_does_not_execute_python_in_unowned_workspace(self):
        paths, _ = self.fixture()
        paths["state"].write_text('{"profile":"other","workspace":"other"}')
        commands = []
        def probe(argv, *unused, **kwargs):
            commands.append(argv)
            return 1, "not available in fixture"
        args = experiment.parser().parse_args(["doctor", "--workspace", str(self.root)])
        with mock.patch.object(experiment, "assert_supported_host"), \
             mock.patch.object(experiment, "verify_checkouts", return_value={}), \
             mock.patch.object(experiment, "verify_model"), \
             mock.patch.object(experiment, "inspect_consumers", return_value=[]), \
             mock.patch.object(experiment, "capture", side_effect=probe):
            result = experiment.doctor(args, paths)
        self.assertFalse(any(argv[0] == str(paths["python"]) for argv in commands))
        self.assertTrue(any("Import probe skipped" in warning for warning in result["warnings"]))

    def test_partial_and_malformed_telemetry_keeps_good_records(self):
        paths, session = self.fixture()
        run = session / "live" / "live-e2e-20261208-010203"
        run.mkdir(parents=True)
        valid = [record(0, right=True), record(1, left=True, clipped=True)]
        (run / "telemetry.jsonl").write_text("\n".join(json.dumps(x) for x in valid) + '\n{"sequence":2\n')
        (run / "telemetry.json").write_text("{not-json")
        result = experiment.inspect_session(session, paths)["live_runs"][0]["telemetry"]
        self.assertEqual(result["record_count"], 2)
        self.assertEqual(result["seed_clipped_records"], 1)
        self.assertEqual(result["right_engaged_records"], 1)
        self.assertEqual(result["left_engaged_records"], 1)
        self.assertEqual(result["completion"], "partial_or_malformed")
        self.assertEqual(len(result["errors"]), 2)
        self.assertFalse(result["duration_verified"])

    def test_all_stale_final_snapshot_does_not_claim_control(self):
        paths, session = self.fixture()
        run = session / "live" / "live-e2e-20261208-010203"
        run.mkdir(parents=True)
        data = [record(0, state="stale"), record(1, state="stale")]
        (run / "telemetry.jsonl").write_text("\n".join(json.dumps(x) for x in data) + "\n")
        (run / "telemetry.json").write_text(json.dumps(data))
        result = experiment.inspect_session(session, paths)
        telemetry = result["live_runs"][0]["telemetry"]
        self.assertEqual(telemetry["completion"], "final_snapshot_present")
        self.assertTrue(telemetry["all_stale_or_disconnected"])
        self.assertFalse(telemetry["any_arm_engagement"])
        self.assertTrue(any("not evidence" in warning for warning in telemetry["warnings"]))
        self.assertEqual(result["limits"]["calibration"], "not_established")

    def test_missing_telemetry_and_video_listener_only_are_not_a_pass(self):
        paths, session = self.fixture()
        run = session / "live" / "live-e2e-20261208-010203"
        video = run / "video" / "quest-video-20261208T010203Z"
        video.mkdir(parents=True)
        (video / "sender.log").write_text("INFO control server listening on 0.0.0.0:13579\n")
        (run / "backend.log").write_text("ValueError: Seed exceeds joint limits\n")
        result = experiment.inspect_session(session, paths)["live_runs"][0]
        self.assertEqual(result["telemetry"]["completion"], "missing_telemetry")
        self.assertTrue(result["video"][0]["listener_seen"])
        self.assertFalse(result["video"][0]["first_access_unit_sent"])
        self.assertFalse(result["video"][0]["operator_view_confirmed"])
        self.assertFalse(result["video"][0]["sustained_video_verified"])
        self.assertIn("Seed exceeds joint limits", result["backend"]["errors"][0])

    def test_malformed_check_and_incomplete_session_are_reported(self):
        paths, session = self.fixture()
        (session / "precheck.passed").unlink()
        (session / "checks").mkdir()
        (session / "checks" / "broken.json").write_text('{"passed":"true"}')
        status, text, error = self.invoke("report", "--workspace", str(self.root), "--session", str(session))
        self.assertEqual(status, 0, error)
        result = json.loads(text)
        self.assertFalse(result["precheck_pass_marker"])
        self.assertTrue(result["checks"][0]["error"])
        self.assertTrue(result["errors"])

    def test_report_refuses_evidence_directory_symlink_outside_session(self):
        paths, session = self.fixture()
        outside = Path(self.temporary.name) / "external-evidence"
        outside.mkdir()
        (session / "checks").symlink_to(outside, target_is_directory=True)
        with self.assertRaisesRegex(experiment.SkillError, "beneath"):
            experiment.inspect_session(session, paths)


if __name__ == "__main__":
    unittest.main()
