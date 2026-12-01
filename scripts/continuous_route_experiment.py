"""Prepare or explicitly run the three frozen S1c UE routes in a new evidence root.

Preparation never launches UE. A later --run rechecks the same prepared evidence
and claims it once. Actual capture uses the caller's shared bounded_job lock.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import stat
import subprocess
import sys

import bounded_job


SCRIPT = Path(__file__).resolve()
REPO = SCRIPT.parents[1]
TOOLS = REPO / 'ue5' / 'tools'
sys.path.insert(0, str(TOOLS))

import continuous_capture
import continuous_slam_input as intake
import offline_slam_suite
import route_capture_quality
from route_capture_quality import safe_path
import sensor_projection
import slam_truth_projection


ATTEMPT_ID = 'attempt-1'
COMMAND_MAP = '/Engine/Maps/Entry?game=/Script/GSVSLAM.ContinuousSlamControlGameMode'
ENGINE_INPUTS = (
    'Engine/Build/Build.version',
    'Engine/Content/BasicShapes/Cube.uasset',
    'Engine/Content/EngineMaterials/WorldGridMaterial.uasset',
    'Engine/Content/Maps/Entry.umap',
    'Engine/Content/Maps/Entry_BuiltData.uasset',
)
EDITOR_EXE = 'Engine/Binaries/Win64/UnrealEditor-Cmd.exe'
PROJECT_DLL = 'Binaries/Win64/UnrealEditor-GSVSLAM.dll'
MODULE_MAP = 'Binaries/Win64/UnrealEditor.modules'
CONFIG_NAME = 'control.json'
CAPTURE_JOB = 'capture.job.json'
AUDIT_JOB = 'analysis.job.json'
CAPTURE_NAME = 'capture'
PROTOCOL_NAME = 'protocol.json'
SCENE_NAME = 'scene-definition.json'
PLAN_NAME = 'plan.json'
LEDGER_NAME = 'attempt-ledger.jsonl'
CAPTURE_TIMEOUT_S = 150.
ANALYSIS_TIMEOUT_S = 480.
LONGEST_SEED_BUDGET_S = 120.
ERROR_TYPES = (OSError, ValueError, TypeError, KeyError, OverflowError)


def utc_now():
    return datetime.now(timezone.utc)


def parse_deadline(value):
    deadline = datetime.fromisoformat(value)
    if deadline.tzinfo is None or deadline.utcoffset() is None:
        raise ValueError('deadline_timezone_required')
    return deadline.astimezone(timezone.utc)


def git_head(project):
    result = subprocess.run(['git', '-C', str(project.parent), 'rev-parse', '--verify', 'HEAD'],
        capture_output=True, text=True, check=False, timeout=10)
    commit = result.stdout.strip()
    if result.returncode or not intake.digest(commit, 40):
        raise ValueError('valid_project_git_head_required')
    return commit


def json_bytes(value):
    return (json.dumps(value, sort_keys=True, indent=2, allow_nan=False) + '\n').encode('utf-8')


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def file_sha256(path):
    if safe_path(path) != path or not stat.S_ISREG(path.stat().st_mode):
        raise ValueError('unsafe_frozen_file')
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def write_new(path, data):
    if safe_path(path) != path:
        raise ValueError('unsafe_new_artifact')
    with path.open('xb') as handle:
        handle.write(data)


def paths_overlap(a, b):
    return a.is_relative_to(b) or b.is_relative_to(a)


def read_json(path):
    return intake.parse_json(intake.regular(path, route_capture_quality.JSON_LIMIT))


def root_options(args):
    if not args.project.is_absolute() or not args.engine.is_absolute():
        raise ValueError('absolute_project_and_engine_paths_required')
    for key in ('project', 'engine', 'protocol', 'new_output', 'lock'):
        setattr(args, key, safe_path(getattr(args, key)))
    args.finish_before = parse_deadline(args.finish_before).isoformat()
    if args.project.name != 'GSVSLAM.uproject' or not args.project.is_file() or not args.engine.is_dir():
        raise ValueError('missing_supported_project_or_engine')
    if any(paths_overlap(args.new_output, p) for p in (
            args.project.parent, args.engine, args.protocol, args.lock)):
        raise ValueError('route_output_must_be_disjoint')
    if (any(paths_overlap(args.lock, p) for p in (args.project.parent, args.engine, args.protocol))
            or not args.lock.parent.is_dir() or not args.new_output.parent.is_dir()
            or args.lock.exists() and not args.lock.is_file()):
        raise ValueError('unsafe_route_output_or_lock_parent')
    return args


def project_files(project):
    """Inventory every ordinary file under Source and Config, rejecting linked descendants."""
    files = [project]
    for name in ('Source', 'Config'):
        root = project.parent / name
        if safe_path(root) != root or not root.is_dir():
            raise ValueError('missing_project_source_or_config')
        pending = [root]
        while pending:
            for entry in pending.pop().iterdir():
                if safe_path(entry) != entry:
                    raise ValueError('unsafe_project_source_or_config')
                mode = entry.stat().st_mode
                if stat.S_ISDIR(mode):
                    pending.append(entry)
                elif stat.S_ISREG(mode):
                    files.append(entry)
                else:
                    raise ValueError('unsupported_project_source_or_config_entry')
    return tuple(sorted(files))


def python_files():
    return (SCRIPT, REPO / 'scripts' / 'bounded_job.py', *(TOOLS / name for name in (
        'route_capture_quality.py', 'continuous_slam_input.py', 'inspect_slam_input.py',
        'continuous_capture.py', 'sensor_projection.py', 'slam_truth_projection.py',
        'offline_slam_suite.py', 'monocular_vo.py', 'slam_evaluation.py')))


def verify_hashes(expected):
    if any(file_sha256(path) != sha for path, sha in expected.items()):
        raise ValueError('frozen_tool_source_changed')


def bounded_spec(command, cwd, lock, deadline, timeout, hashes):
    return dict(command=[str(value) for value in command], cwd=str(cwd), lock=str(lock),
        lock_wait_s=0, timeout_s=timeout, finish_before=deadline,
        input_sha256={str(path): value for path, value in hashes.items()})


def ue_option(name, value):
    # Windows Launch reconstructs quotes after "=" for argv containing spaces.
    # FParse also treats comma and ")" as separators in an unquoted value.
    value = str(value)
    if ' ' not in value and any(separator in value for separator in ',)'):
        value = '"' + value + '"'
    return f'-{name}={value}'


def capture_command(executable, project, case, capture):
    return [executable, project, COMMAND_MAP, '-game', '-RenderOffscreen', '-d3d12',
        '-unattended', '-nosound', '-nosplash', '-NoLiveCoding',
        f"-ResX={capture['w']}", f"-ResY={capture['h']}",
        ue_option('abslog', case / 'engine.log'),
        # The opt-in GameMode sets and reads back process-local render controls.
        # Do not let a later console command override those verified settings.
        ue_option('SITPContinuousControl', case / CONFIG_NAME)]


def preparation(args):
    """Generate expected bytes and provenance deterministically for fresh or existing preparation."""
    output = args.new_output
    protocol_bytes = intake.regular(args.protocol, route_capture_quality.JSON_LIMIT)
    protocol = route_capture_quality.parse_protocol(protocol_bytes)
    capture = protocol['capture']
    commit = git_head(args.project)
    sources = project_files(args.project)
    executable = args.engine / EDITOR_EXE
    binary = args.project.parent / PROJECT_DLL
    module_map = args.project.parent / MODULE_MAP
    if safe_path(module_map) != module_map or read_json(module_map)['Modules']['GSVSLAM'] != binary.name:
        raise ValueError('unexpected_project_module_binary')
    engine_inputs = tuple(args.engine / p for p in ENGINE_INPUTS)
    tools = {path: file_sha256(path) for path in python_files()}
    guards = {path: file_sha256(path) for path in (*sources, *engine_inputs, executable, binary, module_map)}
    guards.update(tools)
    guards[args.protocol] = sha256(protocol_bytes)
    copy = output / PROTOCOL_NAME
    guards[copy] = guards[args.protocol]
    scene = dict(schema_version=1, scene_id=protocol['scene_id'], recipe=protocol['recipe'],
        protocol_sha256=guards[copy], producer_commit=commit, natural_scene=False,
        source_and_direct_assets_sha256={
            **{p.relative_to(args.project.parent).as_posix(): guards[p] for p in sources},
            **{p.relative_to(args.engine).as_posix(): guards[p] for p in engine_inputs},
        },
        asset_scope='project_source_config_descriptor_and_direct_engine_assets_not_transitive')
    scene_path = output / SCENE_NAME
    scene_bytes = json_bytes(scene)
    scene_sha = sha256(scene_bytes)
    guards[scene_path] = scene_sha
    artifacts = {copy: protocol_bytes, scene_path: scene_bytes}
    routes = []
    for route in protocol['routes']:
        name = route['sequence_id']
        case = output / name
        config = dict(new_root=str(case / CAPTURE_NAME), route=name, sequence_id=name,
            attempt_id=ATTEMPT_ID, producer_commit=commit, scene_sha256=scene_sha,
            slots=capture['expected_frames'], hz=capture['target_hz'],
            width=capture['w'], height=capture['h'])
        config_path = case / CONFIG_NAME
        config_bytes = json_bytes(config)
        artifacts[config_path] = config_bytes
        spec_path = case / CAPTURE_JOB
        spec = bounded_spec(capture_command(executable, args.project, case, capture),
            args.project.parent, args.lock, args.finish_before, CAPTURE_TIMEOUT_S,
            {**guards, config_path: sha256(config_bytes)})
        spec_bytes = json_bytes(spec)
        artifacts[spec_path] = spec_bytes
        routes.append(dict(route=name, split=route['split'], attempt_id=ATTEMPT_ID,
            planned_slots=config['slots'], config_sha256=sha256(config_bytes), job_sha256=sha256(spec_bytes)))
    plan = dict(schema_version=1, contract='sitp_continuous_route_plan', producer_commit=commit,
        project=str(args.project), engine=str(args.engine), shared_lock=str(args.lock),
        finish_before=args.finish_before, protocol_sha256=guards[copy], scene_sha256=scene_sha,
        python_tools_sha256={str(path): sha for path, sha in tools.items()},
        seeds=protocol['seeds'], routes=routes)
    artifacts[output / PLAN_NAME] = json_bytes(plan)
    return plan, artifacts, sources


def create_preparation(output, plan, artifacts):
    output.mkdir(exist_ok=False)
    for route in plan['routes']:
        (output / route['route']).mkdir(exist_ok=False)
    for path, data in artifacts.items():
        write_new(path, data)


def verify_artifacts(artifacts):
    for path, expected in artifacts.items():
        if safe_path(path) != path or intake.regular(path, len(expected)) != expected:
            raise ValueError('route_preparation_changed')


def verify_preparation(output, plan, artifacts):
    names = {route['route'] for route in plan['routes']}
    if {p.name for p in output.iterdir()} != names | {PLAN_NAME, PROTOCOL_NAME, SCENE_NAME}:
        raise ValueError('existing_route_evidence_requires_new_output')
    for name in names:
        case = output / name
        if safe_path(case) != case or {p.name for p in case.iterdir()} != {CONFIG_NAME, CAPTURE_JOB}:
            raise ValueError('existing_route_attempt_requires_new_output')
    verify_artifacts(artifacts)


def deadline_room(deadline, timeout):
    try:
        return bounded_job.remaining_timeout(timeout, deadline, current=utc_now())
    except ValueError:
        return 0.


def launch_job(spec_path):
    launcher_log = spec_path.with_suffix('.launcher.log')
    if safe_path(launcher_log) != launcher_log:
        raise ValueError('unsafe_launcher_log')
    command = [sys.executable, str(REPO / 'scripts' / 'bounded_job.py'), str(spec_path)]
    with launcher_log.open('xb') as log:
        process = subprocess.run(command, stdout=log, stderr=log, check=False)
    if process.returncode:
        return process.returncode
    status = read_json(spec_path.with_suffix('.status.json'))
    if (status['status'] != 'finished' or status['exit_code'] != 0 or status['tree_cleaned'] is not True
            or status['inputs_verified'] is not True or status['timed_out'] is not False
            or status['spec_sha256'] != file_sha256(spec_path)):
        raise ValueError('bounded_job_completion_unverified')
    return 0


def complete_capture(raw, config):
    marker = raw / 'capture.json'
    if safe_path(marker) != marker or not marker.is_file():
        return False
    try:
        meta = read_json(marker)
        return (type(meta['schema_version']) is int and meta['schema_version'] == 1
            and meta['contract'] == 'sitp_capture_raw' and meta['complete'] is True
            and all(meta[key] == config[key] for key in (
                'sequence_id', 'attempt_id', 'producer_commit', 'scene_sha256'))
            and type(meta['expected_frames']) is int and meta['expected_frames'] == config['slots'])
    except ERROR_TYPES:
        return False


def analyze_capture(case, protocol_path, deadline):
    """CPU-only analysis with isolated estimator subprocesses and subsequent scoring."""
    config = read_json(case / CONFIG_NAME)
    sensor = case / CAPTURE_NAME / 'input'
    raw = case / CAPTURE_NAME / 'evaluation-raw'
    result = dict(status='analysis_failed', sampling_quality_passed=False,
        sensor_contract_ready=False, capture_verified=False, replay_complete=False, stage='capture_completion')
    try:
        if not complete_capture(raw, config):
            raise ValueError('capture_completion_missing')
        result['stage'] = 'sampling_quality'
        audit = route_capture_quality.audit_to_report(sensor, protocol_path, case / 'sampling-quality.json')
        result.update(sampling_quality_passed=audit['sampling_quality_passed'],
                      sensor_contract_ready=audit['contract_ready'])
        if (not audit['contract_ready'] or not audit['capture_spec_matches'] or not audit['input_unchanged']
                or audit.get('source_kind') != 'ue_continuous'
                or any(audit.get(key) != config[key] for key in (
                    'sequence_id', 'attempt_id', 'producer_commit', 'scene_sha256'))):
            result['sampling_quality_passed'] = False
            raise ValueError('frozen_capture_identity_mismatch')
        result['stage'] = 'finalize'
        evaluation = case / 'evaluation'
        finalized = continuous_capture.finalize(sensor, raw, evaluation)
        audited_hash = audit.get('input_sha256_after')
        if (not intake.digest(audited_hash) or not isinstance(finalized, dict)
                or finalized.get('input_sha256') != audited_hash):
            result.update(sampling_quality_passed=False, reason='audit_finalize_sensor_hash_mismatch')
            raise ValueError(result['reason'])
        result['capture_verified'] = True
        result['stage'] = 'rgb_projection'
        package = case / 'rgb-package'
        sensor_projection.derive_rgb(sensor, package)
        result['stage'] = 'truth_projection'
        rgb_evaluation = case / 'rgb-evaluation'
        slam_truth_projection.project_truth(sensor, package, evaluation, rgb_evaluation)
        result['stage'] = 'offline_suite'
        seeds = tuple(route_capture_quality.read_protocol(protocol_path)['seeds'])
        budget = min(LONGEST_SEED_BUDGET_S, (deadline_room(deadline, ANALYSIS_TIMEOUT_S) - 45.) / len(seeds))
        if budget <= 0:
            raise ValueError('offline_replay_deadline_reached')
        suite = offline_slam_suite.run_suite(package / 'input', rgb_evaluation, case / 'offline-suite',
            seeds=seeds, wall_budget_s=budget)
        result['replay_complete'] = suite['suite_complete']
        if suite['suite_complete']:
            result['status'] = 'analysis_complete'
    except ERROR_TYPES:
        pass
    write_new(case / 'analysis-record.json', json_bytes(result))
    return result


def launch_analysis(case, protocol_path, deadline, expected_hashes):
    command = [sys.executable, SCRIPT, '_analyze', case, protocol_path, deadline]
    spec_path = case / AUDIT_JOB
    spec = bounded_spec(command, case, case / 'analysis.lock', deadline, ANALYSIS_TIMEOUT_S,
        expected_hashes)
    write_new(spec_path, json_bytes(spec))
    returncode = launch_job(spec_path)
    result_path = case / 'analysis-record.json'
    if result_path.is_file():
        result = read_json(result_path)
    else:
        result = dict(status='analysis_job_failed' if returncode else 'analysis_result_missing')
    result['analysis_returncode'] = returncode
    return result


def capture_route(args, case, route, artifacts, sources, tools):
    record = {**route, 'status': 'not_started', 'launcher_returncode': None,
        'sampling_quality_passed': False, 'sensor_contract_ready': False,
        'capture_verified': False, 'replay_complete': False}
    if deadline_room(args.finish_before, CAPTURE_TIMEOUT_S) <= 0:
        return {**record, 'reason': 'capture_deadline'}
    try:
        if (safe_path(args.lock) != args.lock or project_files(args.project) != sources
                or git_head(args.project) != read_json(args.new_output / PLAN_NAME)['producer_commit']
                or {p.name for p in case.iterdir()} != {CONFIG_NAME, CAPTURE_JOB}):
            raise ValueError('route_run_context_changed')
        verify_artifacts(artifacts)
        verify_hashes(tools)
    except (*ERROR_TYPES, subprocess.TimeoutExpired):
        return {**record, 'reason': 'capture_context_changed'}
    try:
        code = launch_job(case / CAPTURE_JOB)
        record['launcher_returncode'] = code
        if code != 0:
            record['status'] = 'capture_job_failed'
        elif not complete_capture(case / CAPTURE_NAME / 'evaluation-raw', read_json(case / CONFIG_NAME)):
            record['status'] = 'capture_completion_missing'
        else:
            record['status'] = 'captured'
    except ERROR_TYPES:
        record['status'] = 'capture_job_error'
    return record


def append_ledger(ledger, record, phase):
    ledger.write(json.dumps({**record, 'phase': phase}, sort_keys=True, allow_nan=False) + '\n')
    ledger.flush()


def run_experiment(args, plan, artifacts, sources):
    output = args.new_output
    verify_preparation(output, plan, artifacts)
    tools = {Path(path): sha for path, sha in plan['python_tools_sha256'].items()}
    capture_records = []
    with (output / LEDGER_NAME).open('x', encoding='utf-8', newline='\n') as ledger:
        for route in plan['routes']:
            case = output / route['route']
            record = capture_route(args, case, route, artifacts, sources, tools)
            append_ledger(ledger, record, 'capture')
            write_new(case / 'capture-record.json', json_bytes(record))
            capture_records.append(record)
        records = []
        for capture_record in capture_records:
            record = dict(capture_record)
            if record['status'] == 'captured':
                if deadline_room(args.finish_before, ANALYSIS_TIMEOUT_S) <= 0:
                    record['status'] = 'analysis_not_started_deadline'
                else:
                    try:
                        verify_artifacts(artifacts)
                        verify_hashes(tools)
                        case = output / record['route']
                        protocol = output / PROTOCOL_NAME
                        analysis = launch_analysis(case, protocol, args.finish_before,
                            {**tools, protocol: plan['protocol_sha256'],
                             case / CONFIG_NAME: record['config_sha256']})
                        record.update(analysis)
                        if analysis['analysis_returncode'] != 0 and record['status'] == 'analysis_complete':
                            record['status'] = 'analysis_job_failed'
                            record['replay_complete'] = False
                    except ERROR_TYPES:
                        record['status'] = 'analysis_job_error'
                append_ledger(ledger, record, 'analysis')
            records.append(record)
    summary = dict(schema_version=1, contract='sitp_continuous_route_experiment',
        plan_sha256=sha256(artifacts[output / PLAN_NAME]), attempts_planned=len(records),
        planned_slots_total=sum(row['planned_slots'] for row in records),
        attempts=records, producer_completed=all(row['status'] == 'captured' for row in capture_records),
        acquisition_complete=all(row['capture_verified'] for row in records),
        replay_complete=all(row['replay_complete'] for row in records),
        sampling_quality_passed=all(row['sampling_quality_passed'] for row in records),
        calibration_accepted=False, s1_accepted=False)
    write_new(output / 'summary.json', json_bytes(summary))
    return summary


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == '_analyze':
        try:
            _, case, protocol, deadline = argv
            result = analyze_capture(safe_path(case), safe_path(protocol), parse_deadline(deadline).isoformat())
            return 0 if result['replay_complete'] else 2
        except ERROR_TYPES:
            return 2
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('project', 'engine', 'protocol', 'new-output', 'lock'):
        parser.add_argument('--' + option, type=Path, required=True)
    parser.add_argument('--finish-before', required=True)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--prepare-only', action='store_true')
    mode.add_argument('--run', action='store_true')
    args = parser.parse_args(argv)
    try:
        args = root_options(args)
        if not args.run and args.new_output.exists():
            raise ValueError('route_output_must_be_new')
        plan, artifacts, sources = preparation(args)
        if not args.new_output.exists():
            create_preparation(args.new_output, plan, artifacts)
        if args.run:
            result = run_experiment(args, plan, artifacts, sources)
            code = 0 if result['replay_complete'] and result['sampling_quality_passed'] else 2
        else:
            result = dict(status='prepared', plan_sha256=sha256(artifacts[args.new_output / PLAN_NAME]),
                routes=[route['route'] for route in plan['routes']], ue_started=False)
            code = 0
    except (*ERROR_TYPES, subprocess.TimeoutExpired) as exc:
        code_text = str(exc)
        public_error = (code_text if isinstance(exc, ValueError) and re.fullmatch('[a-z0-9_]+', code_text)
                        else 'route_inputs_or_preparation_invalid')
        result = dict(status='rejected', error=public_error)
        code = 2
    print(json.dumps(result, allow_nan=False, indent=2))
    return code


if __name__ == '__main__':
    raise SystemExit(main())
