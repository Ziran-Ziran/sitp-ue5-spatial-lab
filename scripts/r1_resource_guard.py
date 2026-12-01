"""Run one explicit R1 argv in a transient Linux systemd user service.

Pass an absolute-path JSON spec with command, cwd, output, timeout_s and
finish_before. Optional keys are start_before, memory_max_bytes, input_sha256,
env, lock and monitor_gpu. Output must be a new directory. The workload receives
SITP_R1_ARTIFACTS for its own files. A GPU monitor requires the shared lock.
Linux and the cgroup-v2 user manager are required.

Memory and process-tree limits are kernel enforced. GPU measurements are NVML
samples, with a stop on a sampled overrun or a failed global query. They cannot
enforce a hardware allocation limit or establish an unsampled GPU peak.
"""

import csv
from datetime import datetime, timedelta, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import stat
import subprocess
import sys
import time
import uuid


SCRIPT = Path(__file__).resolve()
CGROUP_ROOT = Path("/sys/fs/cgroup")
MAX_MEMORY = 24 * 1024**3
MAX_WALL_S = 600
GPU_LIMIT_MIB = 10 * 1024
START_S = .35
STOP_S = .4
CLEANUP_S = 1.4
ABSOLUTE_STOP_RESERVE_S = .9
SPEC_KEYS = {
    "command", "cwd", "output", "timeout_s", "finish_before", "start_before",
    "memory_max_bytes", "input_sha256", "env", "lock", "monitor_gpu",
}


def clock():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def utc_now():
    return datetime.now(timezone.utc)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def save_new(path, content):
    """Write a complete receipt before making its final name visible."""
    pending = path.with_name(f".{path.name}.pending")
    with pending.open("x", encoding="utf-8") as stream:
        json.dump(content, stream, indent=2)
        stream.write("\n")
    os.link(pending, path, follow_symlinks=False)
    pending.unlink()


def local_path(value, kind):
    if not isinstance(value, str) or any(ord(char) < 32 for char in value):
        raise ValueError(f"invalid {kind} path")
    path = Path(value)
    if not path.is_absolute() or ".." in path.parts:
        raise ValueError(f"{kind} needs an absolute path without parent traversal")
    for part in [*reversed(path.parents), path]:
        if part.is_symlink():
            raise ValueError(f"{kind} contains a symlink: {part}")
    return path


def deadline(value):
    if not isinstance(value, str):
        raise ValueError("expected an ISO timestamp with timezone")
    result = datetime.fromisoformat(value)
    if result.utcoffset() is None:
        raise ValueError("deadline needs a timezone")
    return result


def load_plan(spec_path, started, start_utc):
    spec_path = local_path(str(spec_path), "spec")
    if not spec_path.is_file():
        raise ValueError("spec must be a regular JSON file")
    source = spec_path.read_bytes()
    spec = json.loads(source.decode("utf-8-sig"))
    if not isinstance(spec, dict) or spec.keys() - SPEC_KEYS:
        raise ValueError("invalid or unknown spec fields")
    command = spec["command"]
    if not isinstance(command, list) or not command or not all(
        isinstance(arg, str) and "\0" not in arg for arg in command
    ):
        raise ValueError("command must be a nonempty argv array")
    if not Path(command[0]).is_absolute() or not Path(command[0]).is_file():
        raise ValueError("command executable must be an explicit absolute file")
    cwd = local_path(spec["cwd"], "cwd")
    output = local_path(spec["output"], "output")
    if not cwd.is_dir() or not output.parent.is_dir():
        raise ValueError("cwd and output parent must already exist")
    if output.exists():
        raise ValueError("output directory already exists")
    timeout = spec["timeout_s"]
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or not 0 < timeout <= MAX_WALL_S:
        raise ValueError(f"timeout_s must be finite and within (0, {MAX_WALL_S}]")
    memory = spec.get("memory_max_bytes", MAX_MEMORY)
    if type(memory) is not int or not 0 < memory <= MAX_MEMORY:
        raise ValueError("memory_max_bytes must be a positive integer at most 24 GiB")
    finish = deadline(spec["finish_before"])
    first = deadline(spec.get("start_before", spec["finish_before"]))
    if utc_now() >= min(first, finish):
        raise ValueError("start or finish deadline already reached")
    inputs = spec.get("input_sha256", {})
    if not isinstance(inputs, dict):
        raise ValueError("input_sha256 must map paths to expected SHA-256 hashes")
    for name, digest in inputs.items():
        if (not local_path(name, "input").is_file() or not isinstance(digest, str)
                or not re.fullmatch(r"[0-9a-f]{64}", digest)):
            raise ValueError("input_sha256 needs regular files and lowercase SHA-256 digests")
    env = spec.get("env", {})
    if not isinstance(env, dict) or not all(
        re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name) and isinstance(value, str) and "\0" not in value
        for name, value in env.items()
    ):
        raise ValueError("env must map environment variable names to string values")
    monitor = spec.get("monitor_gpu", False)
    if type(monitor) is not bool or (monitor and "lock" not in spec):
        raise ValueError("monitor_gpu must be Boolean and require the shared lock when true")
    if "lock" in spec:
        lock = local_path(spec["lock"], "lock")
        if not lock.parent.is_dir() or (lock.exists() and not lock.is_file()):
            raise ValueError("lock needs an existing parent and, if occupied, a regular file")
    end_at = min(finish, start_utc + timedelta(seconds=timeout))
    unit_id = f"sitp-r1-{uuid.uuid4().hex}"
    return {
        **spec, "cwd": str(cwd), "output": str(output), "memory_max_bytes": memory,
        "input_sha256": inputs, "env": env, "monitor_gpu": monitor,
        "start_before": first.isoformat(), "finish_before": finish.isoformat(),
        "started_at": start_utc.isoformat(), "started_clock": started,
        "end_clock": started + (end_at - start_utc).total_seconds(), "end_at": end_at.isoformat(),
        "spec_sha256": hashlib.sha256(source).hexdigest(),
        "guard_sha256": hashlib.sha256(SCRIPT.read_bytes()).hexdigest(),
        "unit": f"{unit_id}.service", "timer_base": f"{unit_id}-deadline",
        "lock_token": uuid.uuid4().hex,
    }


def cgroup_for(pid):
    for line in Path(f"/proc/{pid}/cgroup").read_text(encoding="utf-8").splitlines():
        if line.startswith("0::/"):
            return CGROUP_ROOT / line[4:]
    raise ValueError("unified cgroup membership unavailable")


def owned_group(plan):
    group = cgroup_for("self")
    if group.name != plan["unit"] or os.environ.get("INVOCATION_ID") is None:
        raise ValueError("not running in the expected transient user service")
    return group


def members(group):
    return {int(pid) for pid in (group / "cgroup.procs").read_text(encoding="ascii").split()}


def measure(group):
    def number(name):
        value = (group / name).read_text(encoding="ascii").strip()
        return int(value) if value != "max" else None

    events = (group / "memory.events").read_text(encoding="ascii").splitlines()
    return {
        "memory_max_bytes": number("memory.max"),
        "memory_swap_max_bytes": number("memory.swap.max"),
        "memory_peak_bytes": number("memory.peak"),
        "memory_events": {row.split()[0]: int(row.split()[1]) for row in events},
    }


def hash_before_launch(plan):
    verified = {}
    for name, expected in plan["input_sha256"].items():
        path = local_path(name, "input")
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, "rb") as stream:
            before = os.fstat(stream.fileno())
            if not stat.S_ISREG(before.st_mode):
                raise ValueError(f"input_sha256 file is not regular: {name}")
            actual = hashlib.file_digest(stream, "sha256").hexdigest()
            after = os.fstat(stream.fileno())
        if actual != expected or before.st_mtime_ns != after.st_mtime_ns or before.st_size != after.st_size:
            raise ValueError(f"input_sha256 mismatch: {name}")
        verified[name] = actual
    return verified


def assert_admission(plan):
    if utc_now() >= deadline(plan["start_before"]) or clock() >= plan["end_clock"] - CLEANUP_S:
        raise TimeoutError("start deadline or cleanup reserve reached before workload launch")


def claim_lock(plan):
    path = local_path(plan["lock"], "lock")
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump({
            "owner": "sitp-r1-resource-guard", "token": plan["lock_token"],
            "unit": plan["unit"], "invocation_id": os.environ["INVOCATION_ID"],
            "pid": os.getpid(), "host": os.uname().nodename, "started_at": utc_now().isoformat(),
        }, stream)
        stream.flush()
        os.fsync(stream.fileno())


def finalize_lock(plan, tree_cleaned, invocation_id):
    if "lock" not in plan or not tree_cleaned:
        return False, False
    matched = False
    try:
        path = local_path(plan["lock"], "lock")
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, "r", encoding="utf-8") as stream:
            owner_stat = os.fstat(stream.fileno())
            if not stat.S_ISREG(owner_stat.st_mode):
                return False, False
            owner = json.loads(stream.read(16384))
        matched = (isinstance(owner, dict) and owner.get("owner") == "sitp-r1-resource-guard"
                   and owner.get("token") == plan["lock_token"] and owner.get("unit") == plan["unit"]
                   and owner.get("invocation_id") == invocation_id)
        if matched and os.path.samestat(owner_stat, path.lstat()):
            path.unlink()
            return True, True
    except (OSError, ValueError):
        pass  # A missing, incomplete or foreign ownership record cannot be removed.
    return matched, False


def stop_owned(group, keep):
    remaining = members(group) - keep
    while remaining:
        for pid in remaining:
            try:
                fd = os.pidfd_open(pid)
                try:
                    if cgroup_for(pid) == group:
                        signal.pidfd_send_signal(fd, signal.SIGKILL)
                finally:
                    os.close(fd)
            except (FileNotFoundError, ProcessLookupError):
                continue
        time.sleep(.02)
        remaining = members(group) - keep


def gpu_query(tool, subject):
    result = subprocess.run(
        [str(tool), subject, "--format=csv,noheader,nounits"],
        capture_output=True, check=True, text=True, timeout=.75,
    )
    return list(csv.reader(result.stdout.splitlines(), skipinitialspace=True))


def gpu_sample(tool, group, keep, stream):
    rows = gpu_query(tool, "--query-gpu=uuid,memory.used")
    used = {device.strip(): int(mib) for device, mib in rows}
    if not used or len(used) != len(rows) or any(not device or mib < 0 for device, mib in used.items()):
        raise ValueError("nvidia-smi returned incomplete global GPU memory")
    total = sum(used.values())
    sample = {"at": utc_now().isoformat(), "global_mib_by_uuid": used, "global_mib_total": total,
              "owned_compute_mib": None}
    try:
        pids = members(group) - keep
        if pids and total <= GPU_LIMIT_MIB:
            apps = gpu_query(tool, "--query-compute-apps=gpu_uuid,pid,used_gpu_memory")
            matched = [int(mib) for device, pid, mib in apps if device.strip() in used and int(pid) in pids]
            if matched:
                sample["owned_compute_mib"] = sum(matched)
    except (ValueError, OSError, subprocess.SubprocessError):
        pass  # WSL drivers can omit per-process memory; preserve it as unknown.
    stream.write(json.dumps(sample) + "\n")
    stream.flush()
    if total > GPU_LIMIT_MIB:
        raise RuntimeError(f"sampled global GPU memory exceeded {GPU_LIMIT_MIB} MiB: {total} MiB")


def payload(plan, group):
    out = Path(plan["output"])
    keep = {os.getpid()}
    child = None
    gpu_log = None
    state = {"workload_exit_code": None, "timed_out": False, "verified_input_sha256": {}}
    try:
        assert_admission(plan)
        if "lock" in plan:
            claim_lock(plan)
        state["verified_input_sha256"] = hash_before_launch(plan)
        if plan["monitor_gpu"]:
            tool = next((path for path in (Path("/usr/lib/wsl/lib/nvidia-smi"), Path("/usr/bin/nvidia-smi"))
                         if path.is_file()), None)
            if tool is None:
                raise FileNotFoundError("nvidia-smi unavailable")
            gpu_log = (out / "gpu-samples.jsonl").open("x", encoding="utf-8")
            gpu_sample(tool, group, keep, gpu_log)
        with (out / "workload.log").open("xb") as log:
            assert_admission(plan)
            env = {**os.environ, **plan["env"], "SITP_R1_ARTIFACTS": str(out / "artifacts")}
            child = subprocess.Popen(plan["command"], cwd=plan["cwd"], env=env,
                                     stdin=subprocess.DEVNULL, stdout=log, stderr=log)
            state["workload_pid"] = child.pid
            while child.poll() is None:
                if clock() >= plan["end_clock"] - CLEANUP_S:
                    state["timed_out"] = True
                    break
                if gpu_log is not None:
                    gpu_sample(tool, group, keep, gpu_log)
                time.sleep(.1 if gpu_log is None else .2)
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        state["error"] = f"{type(error).__name__}: {error}"
        state["timed_out"] = isinstance(error, TimeoutError)
    finally:
        try:
            stop_owned(group, keep)
        except (OSError, ValueError) as error:
            # Only the systemd finalizer can release the lock after a drain.
            print(f"cgroup drain could not be verified: {error}", file=sys.stderr, flush=True)
            while True:
                time.sleep(.1)
        if child is not None:
            state["workload_exit_code"] = child.wait(timeout=STOP_S)
        if gpu_log is not None:
            gpu_log.close()
        save_new(out / "payload.json", state)
    success = state["workload_exit_code"] == 0 and not state.get("error") and not state["timed_out"]
    return 0 if success else 1


def worker(plan, group):
    actual = measure(group)
    if (actual["memory_max_bytes"] != plan["memory_max_bytes"] or actual["memory_swap_max_bytes"] != 0
            or (group / "memory.oom.group").read_text(encoding="ascii").strip() != "1"):
        raise ValueError("systemd memory or swap limit did not take effect")
    assert_admission(plan)
    # Publish ownership before any workload or lock claim can occur.
    save_new(Path(plan["output"]) / "cgroup-start.json", {
        "unit": plan["unit"], "invocation_id": os.environ["INVOCATION_ID"],
        "cgroup": str(group.relative_to(CGROUP_ROOT)),
    })
    return payload(plan, group)


def finish(plan, group):
    out = Path(plan["output"])
    state = read_json(out / "payload.json") if (out / "payload.json").exists() else {}
    result = os.environ.get("SERVICE_RESULT")
    residual = members(group) - {os.getpid()}
    held_lock, released_lock = finalize_lock(plan, not residual, os.environ["INVOCATION_ID"])
    deadline_fired = clock() >= plan["end_clock"] - ABSOLUTE_STOP_RESERVE_S and not state
    samples = out / "gpu-samples.jsonl"
    global_peak = None
    owned_peak = None
    sample_count = 0
    if samples.exists():
        with samples.open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    sample = json.loads(line)
                except json.JSONDecodeError:
                    break  # the service may have died during its last sample
                sample_count += 1
                total = sample["global_mib_total"]
                global_peak = total if global_peak is None else max(global_peak, total)
                owned = sample["owned_compute_mib"]
                if owned is not None:
                    owned_peak = owned if owned_peak is None else max(owned_peak, owned)
    save_new(out / "receipt.json", {
        "schema_version": 1, "unit": plan["unit"], "invocation_id": os.environ["INVOCATION_ID"],
        "cgroup": str(group.relative_to(CGROUP_ROOT)),
        "spec_sha256": plan["spec_sha256"], "guard_sha256": plan["guard_sha256"],
        "started_at": plan["started_at"], "finished_at": utc_now().isoformat(),
        "elapsed_s": round(clock() - plan["started_clock"], 3),
        "service_result": result, "service_exit_code": os.environ.get("EXIT_CODE"),
        "service_exit_status": os.environ.get("EXIT_STATUS"),
        "workload_exit_code": None, "verified_input_sha256": {}, **state, **measure(group),
        "timed_out": bool(state.get("timed_out") or result == "timeout" or deadline_fired),
        "tree_cleaned": not residual, "remaining_cgroup_pids": sorted(residual),
        "lock_held_at_tree_cleanup": held_lock, "lock_released": released_lock,
        "gpu_sample_count": sample_count, "gpu_global_sampled_peak_mib": global_peak,
        "gpu_owned_compute_sampled_peak_mib": owned_peak,
    })
    return 1 if residual else 0


def drained_after_wait(group, until):
    while clock() < until:
        try:
            events = dict(line.split() for line in (group / "cgroup.events").read_text(encoding="ascii").splitlines())
        except FileNotFoundError:
            try:
                group.stat()
            except FileNotFoundError:
                return "cgroup_absent"
        else:
            if events.get("populated") == "0":
                return "cgroup_unpopulated"
        time.sleep(.02)
    return None


def fallback_after_wait(plan, systemd_run_exit_code):
    """Outside the workload cap, recover cleanup evidence without accepting the run."""
    out = Path(plan["output"])
    until = min(plan["end_clock"], clock() + .7)
    try:
        identity = read_json(local_path(str(out / "cgroup-start.json"), "cgroup identity"))
        invocation = identity["invocation_id"]
        relative = Path(identity["cgroup"])
        if (identity["unit"] != plan["unit"] or not re.fullmatch(r"[0-9a-f]{32}", invocation)
                or relative.is_absolute() or relative.name != plan["unit"]):
            return None
        group = local_path(str(CGROUP_ROOT / relative), "recorded cgroup")
        budget = min(.25, until - clock())
        if budget <= 0:
            return None
        query = subprocess.run(
            ["/usr/bin/systemctl", "--user", "show", "-p", "LoadState", "-p", "ActiveState",
             "-p", "ControlGroup", "-p", "InvocationID", "-p", "Result", plan["unit"]],
            capture_output=True, text=True, check=False, timeout=budget,
        )
        if query.returncode:
            return None
        state = dict(line.split("=", 1) for line in query.stdout.splitlines())
        if (state["LoadState"] not in {"loaded", "not-found"} or state["ActiveState"] not in {"inactive", "failed"}
                or state["InvocationID"] not in {"", invocation}
                or state["ControlGroup"] not in {"", f"/{relative}"}):
            return None
        evidence = drained_after_wait(group, until)
        if evidence is None or clock() >= until:
            return None
        held, released = finalize_lock(plan, True, invocation)
        receipt = out / "fallback-receipt.json"
        save_new(receipt, {
            "schema_version": 1, "accepted": False, "reason": "missing_service_cgroup_receipt",
            **identity, "spec_sha256": plan["spec_sha256"], "guard_sha256": plan["guard_sha256"],
            "finished_at": utc_now().isoformat(), "elapsed_s": round(clock() - plan["started_clock"], 3),
            "systemd_run_exit_code": systemd_run_exit_code,
            "service_result": state.get("Result") if state["InvocationID"] == invocation else None,
            "workload_exit_code": None, "timed_out": None,
            "memory_peak_bytes": None, "memory_events": None,
            "tree_cleaned": True, "cleanup_evidence": evidence, "remaining_cgroup_pids": [],
            "lock_held_at_tree_cleanup": held, "lock_released": released,
        })
        return receipt
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError):
        return None


def arm_deadline(plan, log):
    stop_at = deadline(plan["end_at"]) - timedelta(seconds=ABSOLUTE_STOP_RESERVE_S)
    calendar = stop_at.astimezone(timezone.utc).strftime("%Y-%m-%d %H:%M:%S.%f UTC")
    unit = plan["unit"]
    # Starting the stopper queues the conflicting workload's stop in systemd.
    # The ordering dependency makes that stop finish before the no-op starts.
    result = subprocess.run([
        "/usr/bin/systemd-run", "--user", "--quiet", "--no-ask-password", "--collect",
        f"--unit={plan['timer_base']}", f"--on-calendar={calendar}",
        "--timer-property=AccuracySec=1us", "--timer-property=RemainAfterElapse=no",
        "--property=Type=oneshot", "--property=RemainAfterExit=yes",
        f"--property=Conflicts={unit}", f"--property=Before={unit}", "/bin/true",
    ], stdin=subprocess.DEVNULL, stdout=log, stderr=log, timeout=1, check=False)
    if result.returncode:
        raise RuntimeError("could not arm the absolute systemd deadline")


def disarm_deadline(plan):
    remaining = min(.2, plan["end_clock"] - clock())
    if remaining <= 0:
        return
    try:
        subprocess.run(
            ["/usr/bin/systemctl", "--user", "stop", "--no-block",
             f"{plan['timer_base']}.timer", f"{plan['timer_base']}.service"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False, timeout=remaining,
        )
    except (OSError, subprocess.TimeoutExpired):
        pass  # Workload cleanup has already been verified.


def unit_quote(value):
    return '"' + value.replace("\\", "\\\\").replace('"', '\\"') + '"'


def run(spec_path):
    if sys.platform != "linux" or not (CGROUP_ROOT / "cgroup.controllers").is_file():
        raise ValueError("the resource guard requires Linux cgroup v2")
    started = clock()
    plan = load_plan(spec_path, started, utc_now())
    assert_admission(plan)
    out = Path(plan["output"])
    out.mkdir(mode=0o700)
    (out / "artifacts").mkdir(mode=0o700)
    plan_path = out / "launch.json"
    save_new(plan_path, plan)
    with (out / "launcher.log").open("xb") as log:
        arm_deadline(plan, log)
        assert_admission(plan)
        finish_command = ":" + " ".join(unit_quote(value) for value in (
            sys.executable, str(SCRIPT), "_finish", str(plan_path),
        ))
        runtime = plan["end_clock"] - clock() - START_S - 2 * STOP_S - .1
        args = [
            "/usr/bin/systemd-run", "--user", "--quiet", "--no-ask-password", "--wait", "--collect",
            "--expand-environment=no", f"--unit={plan['unit']}", "--property=Type=exec",
            f"--property=MemoryMax={plan['memory_max_bytes']}", "--property=MemorySwapMax=0",
            "--property=OOMPolicy=kill", "--property=Delegate=no", "--property=KillMode=control-group",
            "--property=KillSignal=SIGKILL", f"--property=TimeoutStartSec={START_S}s",
            f"--property=TimeoutStopSec={STOP_S}s", f"--property=RuntimeMaxSec={runtime:.6f}s",
            "--property=ExecStopPost=" + finish_command,
            sys.executable, str(SCRIPT), "_worker", str(plan_path),
        ]
        result = subprocess.run(args, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                timeout=max(.001, plan["end_clock"] - clock()), check=False)
    receipt_path = out / "receipt.json"
    if not receipt_path.is_file():
        fallback = fallback_after_wait(plan, result.returncode)
        if fallback is not None:
            disarm_deadline(plan)
            print(f"guarded workload rejected with cleanup evidence: {fallback}", file=sys.stderr)
            return 1
        raise RuntimeError(f"systemd service returned without a cgroup receipt: {out / 'launcher.log'}")
    state = read_json(receipt_path)
    disarm_deadline(plan)
    if (result.returncode or not state["tree_cleaned"] or state["workload_exit_code"] != 0
            or deadline(state["finished_at"]) > deadline(plan["end_at"])
            or ("lock" in plan and not state["lock_released"])):
        print(f"guarded workload stopped: {receipt_path}", file=sys.stderr)
        return 1
    return 0


def main(argv):
    if len(argv) == 1 and argv[0] not in ("-h", "--help"):
        return run(Path(argv[0]))
    if len(argv) == 2 and argv[0] in ("_worker", "_finish"):
        path = local_path(argv[1], "launch record")
        plan = read_json(path)
        group = owned_group(plan)
        if argv[0] == "_worker":
            return worker(plan, group)
        return finish(plan, group)
    print(f"usage: {SCRIPT.name} /absolute/spec.json\n\n{__doc__}", file=sys.stderr)
    return 0 if argv in (["-h"], ["--help"]) else 2


if __name__ == "__main__":
    try:
        raise SystemExit(main(sys.argv[1:]))
    except (OSError, ValueError, KeyError, OverflowError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"{type(error).__name__}: {error}", file=sys.stderr)
        raise SystemExit(2)
