"""Bounded CPU fixtures for the R1 Linux resource guard."""

from datetime import datetime, timedelta, timezone
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/r1_resource_guard.py"
MIB = 1024 * 1024


class GpuSampleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location("r1_resource_guard", SCRIPT)
        cls.guard = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.guard)

    def test_sample_attributes_only_owned_compute_pids(self):
        responses = [[['GPU-one', '5080']], [['GPU-one', '22', '3600'], ['GPU-one', '33', '900']]]
        stream = io.StringIO()
        with mock.patch.object(self.guard, "gpu_query", side_effect=responses), mock.patch.object(
            self.guard, "members", return_value={11, 22},
        ):
            self.guard.gpu_sample(Path("/unused"), Path("/unused"), {11}, stream)
        evidence = json.loads(stream.getvalue())
        self.assertEqual(evidence["global_mib_total"], 5080)
        self.assertEqual(evidence["owned_compute_mib"], 3600)

    def test_global_overrun_is_recorded_before_stop_and_skips_per_pid_query(self):
        stream = io.StringIO()
        with mock.patch.object(self.guard, "gpu_query", return_value=[['GPU-one', '10241']]) as query, mock.patch.object(
            self.guard, "members", return_value={11, 22},
        ):
            with self.assertRaisesRegex(RuntimeError, "exceeded"):
                self.guard.gpu_sample(Path("/unused"), Path("/unused"), {11}, stream)
        self.assertEqual(query.call_count, 1)
        evidence = json.loads(stream.getvalue())
        self.assertEqual(evidence["global_mib_total"], 10241)
        self.assertIsNone(evidence["owned_compute_mib"])


def has_user_systemd():
    if sys.platform != "linux" or not Path("/sys/fs/cgroup/cgroup.controllers").is_file():
        return False
    try:
        result = subprocess.run(
            ["systemctl", "--user", "show", "-p", "Version"],
            capture_output=True, timeout=2, check=False,
        )
        return result.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


@unittest.skipUnless(has_user_systemd(), "requires a Linux cgroup-v2 systemd user manager")
class ResourceGuardTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="sitp-r1-test-")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.spec = self.root / "spec.json"
        self.output = self.root / "evidence"

    def prepare(self, code, **changes):
        spec = {
            "command": [sys.executable, "-c", code],
            "cwd": str(self.root),
            "output": str(self.output),
            "timeout_s": 5,
            "memory_max_bytes": 64 * MIB,
            "finish_before": (datetime.now(timezone.utc) + timedelta(seconds=30)).isoformat(),
        }
        spec.update(changes)
        self.spec.write_text(json.dumps(spec), encoding="utf-8")
        return [sys.executable, str(SCRIPT), str(self.spec)]

    def run_job(self, code, **changes):
        return subprocess.run(self.prepare(code, **changes), capture_output=True, text=True, timeout=10)

    def receipt(self):
        return json.loads((self.output / "receipt.json").read_text(encoding="utf-8"))

    def wait_for(self, path, timeout=6):
        deadline = time.monotonic() + timeout
        while not path.exists() and time.monotonic() < deadline:
            time.sleep(.03)
        self.assertTrue(path.exists(), str(path))

    def test_success_binds_inputs_and_records_effective_memory_and_cleanup(self):
        source = self.root / "source.bin"
        source.write_bytes(b"frozen fixture")
        inputs = {str(source): hashlib.sha256(source.read_bytes()).hexdigest()}
        result = self.run_job("print('guarded output')", input_sha256=inputs)
        self.assertEqual(result.returncode, 0, result.stderr)
        state = self.receipt()
        self.assertEqual(state["spec_sha256"], hashlib.sha256(self.spec.read_bytes()).hexdigest())
        self.assertEqual(state["verified_input_sha256"], inputs)
        self.assertEqual(state["memory_max_bytes"], 64 * MIB)
        self.assertEqual(state["memory_swap_max_bytes"], 0)
        self.assertGreater(state["memory_peak_bytes"], 0)
        self.assertTrue(state["tree_cleaned"])
        self.assertIn("guarded output", (self.output / "workload.log").read_text(encoding="utf-8"))

    def test_nonzero_workload_preserves_status_and_drains_detached_child(self):
        code = (
            "import subprocess,sys; "
            "subprocess.Popen([sys.executable,'-c',"
            "\"import time; time.sleep(.6); open('escaped','w').close()\"], start_new_session=True); "
            "raise SystemExit(17)"
        )
        result = self.run_job(code)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.receipt()["workload_exit_code"], 17)
        self.assertTrue(self.receipt()["tree_cleaned"])
        time.sleep(.7)
        self.assertFalse((self.root / "escaped").exists())

    def test_timeout_cleans_proven_detached_grandchild(self):
        code = (
            "import subprocess,sys,time; "
            "subprocess.Popen([sys.executable,'-c',"
            "\"import time; open('grandchild','w').close(); time.sleep(3); "
            "open('escaped','w').close()\"], start_new_session=True); time.sleep(20)"
        )
        result = self.run_job(code, timeout_s=2.5)
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue((self.root / "grandchild").exists())
        self.assertTrue(self.receipt()["timed_out"])
        self.assertTrue(self.receipt()["tree_cleaned"])
        time.sleep(2)
        self.assertFalse((self.root / "escaped").exists())

    def test_launcher_sigkill_leaves_independent_deadline_and_receipt(self):
        code = (
            "import subprocess,sys,time; "
            "subprocess.Popen([sys.executable,'-c',"
            "\"import time; open('grandchild','w').close(); time.sleep(3); "
            "open('escaped','w').close()\"], start_new_session=True); time.sleep(20)"
        )
        before = time.monotonic()
        with subprocess.Popen(self.prepare(code, timeout_s=2.5), start_new_session=True) as launcher:
            self.wait_for(self.root / "grandchild")
            os.killpg(launcher.pid, signal.SIGKILL)
            launcher.wait(timeout=1)
        self.wait_for(self.output / "receipt.json")
        self.assertLess(time.monotonic() - before, 2.5)
        self.assertTrue(self.receipt()["timed_out"])
        self.assertTrue(self.receipt()["tree_cleaned"])
        time.sleep(2)
        self.assertFalse((self.root / "escaped").exists())

    def test_systemd_runtime_kills_tree_when_guard_worker_is_stopped(self):
        code = (
            "import os,signal,time; open('entered','w').close(); "
            "os.kill(os.getppid(),signal.SIGSTOP); time.sleep(10); open('escaped','w').close()"
        )
        result = self.run_job(code, timeout_s=2.5)
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue((self.root / "entered").exists())
        state = self.receipt()
        self.assertEqual(state["service_result"], "timeout")
        self.assertLess(state["elapsed_s"], 2.5)
        self.assertTrue(state["tree_cleaned"])
        self.assertTrue(state["timed_out"])
        self.assertFalse((self.root / "escaped").exists())

    def test_absolute_end_survives_late_service_activation_dead_launcher_and_stopped_worker(self):
        code = (
            "import os,signal,time; os.kill(os.getppid(),signal.SIGSTOP); "
            "open('entered','w').close(); time.sleep(8); open('escaped','w').close()"
        )
        cutoff = datetime.now(timezone.utc) + timedelta(seconds=4.2)
        self.prepare(code, finish_before=cutoff.isoformat())
        controlled_launch = """
import importlib.util, sys, time
spec = importlib.util.spec_from_file_location('guard', sys.argv[1])
guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guard)
original = guard.subprocess.run
def delay_service_request(command, *args, **kwargs):
    if command[0].endswith('systemctl'):
        raise AssertionError('launcher systemctl IPC deliberately unavailable')
    if '--wait' in command and command[0].endswith('systemd-run'):
        time.sleep(1.8)
    return original(command, *args, **kwargs)
guard.subprocess.run = delay_service_request
raise SystemExit(guard.main([sys.argv[2]]))
"""
        with subprocess.Popen(
            [sys.executable, "-c", controlled_launch, str(SCRIPT), str(self.spec)], start_new_session=True,
        ) as launcher:
            self.wait_for(self.root / "entered")
            plan = json.loads((self.output / "launch.json").read_text(encoding="utf-8"))
            stopper = f"{plan['timer_base']}.service"
            self.addCleanup(
                subprocess.run,
                ["systemctl", "--user", "stop", f"{plan['timer_base']}.timer", stopper],
                capture_output=True, check=False, timeout=2,
            )
            os.killpg(launcher.pid, signal.SIGKILL)
            launcher.wait(timeout=1)
        self.wait_for(self.output / "receipt.json")
        state = self.receipt()
        self.assertLess(datetime.fromisoformat(state["finished_at"]), cutoff)
        self.assertTrue(state["timed_out"])
        self.assertTrue(state["tree_cleaned"])
        limit = time.monotonic() + 1
        while True:
            properties = subprocess.run(
                ["systemctl", "--user", "show", stopper, "-p", "SubState", "-p", "ExecStart",
                 "-p", "Conflicts", "-p", "Before"],
                capture_output=True, text=True, timeout=1, check=False,
            ).stdout
            if "SubState=exited" in properties or time.monotonic() >= limit:
                break
            time.sleep(.03)
        self.assertIn("SubState=exited", properties)
        self.assertIn("ExecStart={ path=/bin/true", properties)
        for name in ("Conflicts", "Before"):
            values = next(line.split("=", 1)[1].split() for line in properties.splitlines() if line.startswith(name + "="))
            self.assertIn(plan["unit"], values)
        self.assertFalse((self.root / "escaped").exists())

    def test_dead_monitor_retains_lock_until_detached_child_is_gone(self):
        lock = self.root / "shared.lock"
        self.prepare(
            """import os, pathlib, signal, subprocess, sys, time
watcher = """ + repr("""import os, pathlib, time
lock = pathlib.Path('shared.lock')
pathlib.Path('detached-pid').write_text(str(os.getpid()))
for _ in range(15000):
    if not lock.is_file():
        pathlib.Path('unlocked-while-alive').touch()
        break
    time.sleep(.001)
""") + """
subprocess.Popen([sys.executable, '-c', watcher], start_new_session=True)
while not pathlib.Path('kill-monitor').exists():
    time.sleep(.01)
os.kill(os.getppid(), signal.SIGKILL)
time.sleep(8)
""",
            lock=str(lock),
        )
        with subprocess.Popen([sys.executable, str(SCRIPT), str(self.spec)]) as launcher:
            self.wait_for(self.root / "detached-pid")
            self.assertTrue(lock.is_file())
            (self.root / "kill-monitor").touch()
            launcher.wait(timeout=7)
        state = self.receipt()
        self.assertTrue(state["tree_cleaned"])
        self.assertTrue(state["lock_held_at_tree_cleanup"])
        self.assertTrue(state["lock_released"])
        self.assertFalse(lock.exists())
        self.assertFalse((self.root / "unlocked-while-alive").exists())

    def test_finalizer_preserves_a_foreign_replacement_lock(self):
        lock = self.root / "shared.lock"
        result = self.run_job(
            "import os,pathlib; pathlib.Path('new-lock').write_text('foreign'); "
            "os.replace('new-lock','shared.lock')",
            lock=str(lock),
        )
        self.assertNotEqual(result.returncode, 0)
        state = self.receipt()
        self.assertTrue(state["tree_cleaned"])
        self.assertFalse(state["lock_released"])
        self.assertEqual(lock.read_text(encoding="utf-8"), "foreign")

    def test_memory_cap_applies_to_children_in_aggregate_and_records_oom(self):
        code = (
            "import subprocess,sys,time; "
            "allocation='import time; data=bytearray(32*1024*1024); time.sleep(10)'; "
            "child=subprocess.Popen([sys.executable,'-c',allocation]); time.sleep(.12); "
            "exec(allocation)"
        )
        result = self.run_job(code, memory_max_bytes=56 * MIB)
        self.assertNotEqual(result.returncode, 0)
        state = self.receipt()
        self.assertEqual(state["memory_max_bytes"], 56 * MIB)
        self.assertGreater(state["memory_events"]["oom_kill"], 0)
        self.assertTrue(state["tree_cleaned"])

    def test_oom_kills_finalizer_and_launcher_recovers_only_the_owned_lock(self):
        fixture = self.root / "guard-finalizer-oom.py"
        source = SCRIPT.read_text(encoding="utf-8")
        original = "def finish(plan, group):\n"
        self.assertEqual(source.count(original), 1)
        fixture.write_text(source.replace(original, original + (
            "    (Path(plan['output']) / 'finalizer-entered').touch()\n"
            "    pressure = bytearray(96 * 1024 * 1024)\n"
            "    for offset in range(0, len(pressure), 4096):\n"
            "        pressure[offset] = 1\n"
        )), encoding="utf-8")
        lock = self.root / "shared.lock"
        code = (
            "import pathlib,subprocess,sys,time; "
            "subprocess.Popen([sys.executable,'-c',"
            "\"import os,pathlib,time; pathlib.Path('detached-pid').write_text(str(os.getpid())); "
            "time.sleep(4); pathlib.Path('escaped').touch()\"],start_new_session=True); "
            "exec(\"while not pathlib.Path('detached-pid').exists(): time.sleep(.01)\"); "
            "pressure=bytearray(96*1024*1024)"
        )
        self.prepare(code, lock=str(lock), memory_max_bytes=56 * MIB)
        result = subprocess.run([sys.executable, str(fixture), str(self.spec)],
                                capture_output=True, text=True, timeout=8)
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue((self.root / "detached-pid").is_file())
        plan = json.loads((self.output / "launch.json").read_text(encoding="utf-8"))
        journal = subprocess.run(
            ["journalctl", "--user", "-u", plan["unit"], "--no-pager", "-o", "cat"],
            capture_output=True, text=True, timeout=2, check=False,
        ).stdout
        if journal.strip():
            self.assertIn("Failed with result 'oom-kill'", journal)
            self.assertIn("Control process exited, code=killed, status=9/KILL", journal)
        else:
            self.assertTrue((self.output / "finalizer-entered").is_file())
        self.assertFalse((self.output / "receipt.json").exists())
        report = self.output / "fallback-receipt.json"
        self.assertTrue(report.is_file(), result.stderr)
        state = json.loads(report.read_text(encoding="utf-8"))
        self.assertFalse(state["accepted"])
        self.assertTrue(state["tree_cleaned"])
        self.assertTrue(state["lock_released"])
        self.assertIsNone(state["memory_peak_bytes"])
        self.assertFalse(lock.exists())
        self.assertEqual(state["remaining_cgroup_pids"], [])
        pid = int((self.root / "detached-pid").read_text())
        try:
            process_status = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
        except FileNotFoundError:
            pass
        else:
            self.assertEqual(process_status.rsplit(")", 1)[1].split()[0], "Z")

    def test_existing_output_and_symlink_component_prevent_launch(self):
        self.output.mkdir()
        keep = self.output / "keep"
        keep.write_text("existing", encoding="utf-8")
        result = self.run_job("open('unexpected','w').close()")
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(keep.read_text(encoding="utf-8"), "existing")
        alias = self.root / "alias"
        alias.symlink_to(self.output, target_is_directory=True)
        result = self.run_job("open('unexpected','w').close()", output=str(alias / "new"))
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse((self.root / "unexpected").exists())
        self.assertFalse((self.output / "new").exists())

    def test_evidence_path_with_special_characters_is_a_literal(self):
        self.output = self.root / 'space $HOME %n "quoted"'
        result = self.run_job("print('guarded output')")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(self.receipt()["tree_cleaned"])

    def test_hash_mismatch_and_expired_start_prevent_launch(self):
        source = self.root / "source.bin"
        source.write_bytes(b"changed fixture")
        result = self.run_job("open('unexpected','w').close()", input_sha256={str(source): "0" * 64})
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("sha256", self.receipt()["error"])
        result = self.run_job(
            "open('unexpected','w').close()",
            output=str(self.root / "late"),
            start_before=(datetime.now(timezone.utc) - timedelta(seconds=1)).isoformat(),
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse((self.root / "late").exists())
        self.assertFalse((self.root / "unexpected").exists())

    def test_busy_lock_declines_gpu_path_before_sampling(self):
        lock = self.root / "shared.lock"
        lock.write_text("another owner", encoding="utf-8")
        result = self.run_job("open('unexpected','w').close()", lock=str(lock), monitor_gpu=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(lock.read_text(encoding="utf-8"), "another owner")
        self.assertFalse((self.root / "unexpected").exists())
        self.assertFalse((self.output / "gpu-samples.jsonl").exists())
        self.assertTrue(self.receipt()["tree_cleaned"])


if __name__ == "__main__":
    unittest.main()
