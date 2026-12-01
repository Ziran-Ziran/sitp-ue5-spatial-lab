"""Route runner tests use temporary project files and synthetic child processes."""
from contextlib import redirect_stdout
from datetime import datetime, timedelta, timezone
from io import StringIO
import json
import os
import shutil
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest import mock
import sys

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'scripts'))


class RouteExperimentTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        self.engine = self.root / 'UE engine'
        self.project = self.root / 'project/GSVSLAM.uproject'
        self.protocol = self.root / 'input-protocol.json'
        self.output = self.root / 'new route output'
        self.lock = self.root / 'gpu.lock'
        self.source = self.project.parent / 'Source/GSVSLAM/ContinuousSlamControlGameMode.cpp'
        self.dll = self.project.parent / 'Binaries/Win64/UnrealEditor-GSVSLAM.dll'
        self.entry_map = self.engine / 'Engine/Content/Maps/Entry.umap'
        self.entry_built_data = self.engine / 'Engine/Content/Maps/Entry_BuiltData.uasset'
        paths = [self.project, self.source, self.dll, self.entry_map, self.entry_built_data,
            self.project.parent / 'Config/DefaultEngine.ini',
            self.engine / 'Engine/Binaries/Win64/UnrealEditor-Cmd.exe',
            self.engine / 'Engine/Build/Build.version',
            self.engine / 'Engine/Content/BasicShapes/Cube.uasset',
            self.engine / 'Engine/Content/EngineMaterials/WorldGridMaterial.uasset']
        for path in paths:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(path.name.encode())
        self.dll.with_name('UnrealEditor.modules').write_text(json.dumps({
            'Modules': {'GSVSLAM': self.dll.name}}), encoding='utf-8')
        self.protocol.write_bytes(
            (REPO / 'experiments/slam/s1-route-protocol-v1.json').read_bytes())
        self.deadline = datetime.now(timezone.utc) + timedelta(minutes=20)

    def arguments(self, *flags):
        return ['--project', str(self.project), '--engine', str(self.engine),
            '--protocol', str(self.protocol), '--new-output', str(self.output),
            '--lock', str(self.lock), '--finish-before', self.deadline.isoformat(), *flags]

    def invoke(self, *flags):
        import continuous_route_experiment as runner
        with mock.patch.object(runner, 'git_head', return_value='a'*40), redirect_stdout(StringIO()):
            return runner.main(self.arguments(*flags))

    def deliver_capture(self, path):
        case = path.parent
        config = json.loads((case / 'control.json').read_bytes())
        raw = case / 'capture/evaluation-raw'
        raw.mkdir(parents=True)
        (case / 'capture/input').mkdir()
        (raw / 'capture.json').write_text(json.dumps(dict(
            complete=True, schema_version=1, contract='sitp_capture_raw',
            sequence_id=config['sequence_id'], attempt_id=config['attempt_id'],
            producer_commit=config['producer_commit'], scene_sha256=config['scene_sha256'],
            expected_frames=config['slots'])), encoding='utf-8')
        return 0

    def test_default_only_prepares_and_rejects_repeated_output(self):
        import continuous_route_experiment as runner
        with mock.patch.object(runner, 'launch_job') as launch:
            self.assertEqual(self.invoke(), 0)
            self.assertEqual(self.invoke('--prepare-only'), 2)
        launch.assert_not_called()
        self.assertFalse(self.lock.exists())
        self.assertEqual((self.output / 'protocol.json').read_bytes(), self.protocol.read_bytes())
        scene = json.loads((self.output / 'scene-definition.json').read_bytes())
        self.assertIn('protocol_sha256', scene)
        for route in ('dev-loop', 'test-loop', 'test-no-loop'):
            case = self.output / route
            config = json.loads((case / 'control.json').read_bytes())
            spec = json.loads((case / 'capture.job.json').read_bytes())
            self.assertEqual(config['route'], route)
            self.assertEqual(config['slots'], 300)
            self.assertEqual(config['producer_commit'], 'a'*40)
            self.assertIn(str(self.dll), spec['input_sha256'])
            self.assertIn(str(REPO / 'ue5/tools/monocular_vo.py'), spec['input_sha256'])
            self.assertFalse(Path(config['new_root']).exists())

    @unittest.skipUnless(os.name == 'nt', 'requires Windows 8.3 path aliases')
    def test_prepare_with_real_windows_short_path_alias(self):
        import ctypes
        from ctypes import wintypes

        probe = self.root / 'long directory for short alias'
        probe.mkdir()
        get_short_path = ctypes.WinDLL('kernel32', use_last_error=True).GetShortPathNameW
        get_short_path.argtypes = [wintypes.LPCWSTR, wintypes.LPWSTR, wintypes.DWORD]
        get_short_path.restype = wintypes.DWORD
        size = get_short_path(str(probe), None, 0)
        if not size:
            raise ctypes.WinError(ctypes.get_last_error())
        buffer = ctypes.create_unicode_buffer(size)
        length = get_short_path(str(probe), buffer, size)
        if not length:
            raise ctypes.WinError(ctypes.get_last_error())
        self.assertLess(length, size)
        alias = Path(buffer.value)
        if alias == probe:
            self.skipTest('temporary filesystem did not provide a distinct 8.3 alias')
        self.assertEqual(alias.resolve(strict=True), probe)

        fixture = self.__class__()
        self.addCleanup(fixture.doCleanups)
        with mock.patch.object(tempfile, 'tempdir', str(alias)):
            fixture.setUp()
        self.assertTrue(fixture.root.is_relative_to(probe))
        arguments = fixture.arguments('--prepare-only')
        for index, argument in enumerate(arguments[:-1]):
            if argument in {'--project', '--engine', '--protocol', '--new-output', '--lock'}:
                canonical = Path(arguments[index + 1])
                arguments[index + 1] = str(alias / canonical.relative_to(probe))
        with mock.patch.object(fixture, 'arguments', return_value=arguments):
            self.assertEqual(fixture.invoke('--prepare-only'), 0)
        plan = json.loads((fixture.output / 'plan.json').read_bytes())
        self.assertEqual(plan['project'], str(fixture.project))
        self.assertEqual(plan['engine'], str(fixture.engine))
        self.assertEqual(plan['shared_lock'], str(fixture.lock))
        spec = json.loads((fixture.output / 'dev-loop/capture.job.json').read_bytes())
        self.assertEqual(spec['command'][1], str(fixture.project))
        self.assertIn(str(fixture.dll), spec['input_sha256'])
        self.assertNotIn(str(alias / fixture.dll.relative_to(probe)), spec['input_sha256'])

    def test_windows_ue_receives_unquoted_option_values_in_argv(self):
        self.assertEqual(self.invoke(), 0)
        spec = json.loads((self.output / 'dev-loop/capture.job.json').read_bytes())
        self.assertFalse(any(arg.startswith('-ExecCmds=') for arg in spec['command']))
        control = self.output / 'dev-loop/control.json'
        self.assertIn(f'-SITPContinuousControl={control}', spec['command'])

    def test_busy_shared_lock_is_preserved_by_real_bounded_launcher(self):
        self.lock.write_bytes(b'occupied by another owner')
        self.assertEqual(self.invoke('--run'), 2)
        self.assertEqual(self.lock.read_bytes(), b'occupied by another owner')
        summary = json.loads((self.output / 'summary.json').read_bytes())
        self.assertEqual(summary['planned_slots_total'], 900)
        for row in summary['attempts']:
            case = self.output / row['route']
            self.assertFalse((case / 'capture').exists())
            self.assertFalse((case / 'capture.job.status.json').exists())
            self.assertIn(b'resource lock busy', (case / 'capture.job.launcher.log').read_bytes())

    def test_output_cannot_nest_under_project_through_dotdot(self):
        self.output = self.project.parent / 'Source' / '..' / 'nested-output'
        self.assertEqual(self.invoke('--prepare-only'), 2)
        self.assertFalse(self.output.exists())

    def test_output_cannot_use_symlink_ancestor_even_with_dotdot(self):
        alias = self.root / 'alias'
        if os.name == 'nt':
            junction = subprocess.run(['cmd.exe', '/d', '/c', 'mklink', '/J',
                str(alias), str(self.project.parent / 'Source')], capture_output=True)
            self.assertEqual(junction.returncode, 0, junction.stderr)
        else:
            alias.symlink_to(self.project.parent / 'Source', target_is_directory=True)
        self.output = alias / '..' / 'nested-output'
        self.assertEqual(self.invoke('--prepare-only'), 2)
        self.assertFalse(self.output.exists())

    def test_source_and_protocol_changes_stop_run_before_a_job(self):
        import continuous_route_experiment as runner
        self.assertEqual(self.invoke(), 0)
        for path in [self.source, self.protocol, self.dll]:
            with self.subTest(path=path), mock.patch.object(runner, 'launch_job') as launch:
                original = path.read_bytes()
                path.write_bytes(original + b'\n')
                self.assertEqual(self.invoke('--run'), 2)
                launch.assert_not_called()
                path.write_bytes(original)
        new_source = self.source.with_name('unplanned.h')
        new_source.write_text('new file')
        with mock.patch.object(runner, 'launch_job') as launch:
            self.assertEqual(self.invoke('--run'), 2)
            launch.assert_not_called()

    def test_changed_entry_map_or_built_data_blocks_run(self):
        import continuous_route_experiment as runner

        for asset in (self.entry_map, self.entry_built_data):
            with self.subTest(asset=asset.name), mock.patch.object(runner, 'launch_job') as launch:
                self.output = self.root / f'run for {asset.stem}'
                self.assertEqual(self.invoke(), 0)
                original = asset.read_bytes()
                asset.write_bytes(original + b'changed')
                try:
                    self.assertEqual(self.invoke('--run'), 2)
                    launch.assert_not_called()
                finally:
                    asset.write_bytes(original)
                scene = json.loads((self.output / 'scene-definition.json').read_bytes())
                relative = asset.relative_to(self.engine).as_posix()
                spec = json.loads((self.output / 'dev-loop/capture.job.json').read_bytes())
                self.assertEqual(scene['source_and_direct_assets_sha256'][relative],
                                 spec['input_sha256'][str(asset)])

    def test_changed_python_tool_blocks_run_without_project_head_change(self):
        import continuous_route_experiment as runner
        tool = self.root / 'frozen-local-tool.py'
        tool.write_text('first version', encoding='utf-8')
        # Model an uncommitted source change without editing the actual repository.
        with mock.patch.object(runner, 'python_files', return_value=(*runner.python_files(), tool)):
            self.assertEqual(self.invoke(), 0)
            tool.write_text('new version', encoding='utf-8')
            with mock.patch.object(runner, 'launch_job') as launch:
                self.assertEqual(self.invoke('--run'), 2)
            launch.assert_not_called()

    def test_capture_failure_is_appended_before_next_job_starts(self):
        import continuous_route_experiment as runner
        observed = []

        def launch_job(path):
            records = [json.loads(line) for line in
                (self.output / 'attempt-ledger.jsonl').read_bytes().splitlines()]
            observed.append([(row['route'], row['phase'], row['status']) for row in records])
            return 1

        with mock.patch.object(runner, 'launch_job', side_effect=launch_job):
            self.assertEqual(self.invoke('--run'), 2)
        self.assertEqual(observed, [[], [('dev-loop', 'capture', 'capture_job_failed')],
            [('dev-loop', 'capture', 'capture_job_failed'),
             ('test-loop', 'capture', 'capture_job_failed')]])

    def test_missing_completion_and_nonzero_job_leave_full_denominator(self):
        import continuous_route_experiment as runner
        with mock.patch.object(runner, 'launch_job', side_effect=[0, 1, 0]) as launch:
            self.assertEqual(self.invoke('--run'), 2)
        self.assertEqual(launch.call_count, 3)
        summary = json.loads((self.output / 'summary.json').read_bytes())
        self.assertEqual(summary['planned_slots_total'], 900)
        self.assertEqual([row['status'] for row in summary['attempts']],
                         ['capture_completion_missing', 'capture_job_failed',
                          'capture_completion_missing'])
        self.assertEqual([row['launcher_returncode'] for row in summary['attempts']], [0, 1, 0])
        self.assertFalse(summary['s1_accepted'])

    def test_deadline_leaves_all_routes_not_started(self):
        import continuous_route_experiment as runner
        self.assertEqual(self.invoke(), 0)
        with mock.patch.object(runner, 'utc_now', return_value=self.deadline), \
             mock.patch.object(runner, 'launch_job') as launch:
            self.assertEqual(self.invoke('--run'), 2)
        launch.assert_not_called()
        rows = [json.loads(line) for line in (self.output / 'attempt-ledger.jsonl').read_bytes().splitlines()]
        self.assertEqual([row['status'] for row in rows], ['not_started'] * 3)
        self.assertEqual(sum(row['planned_slots'] for row in rows), 900)

    def test_completion_markers_do_not_override_failed_sensor_intake(self):
        import continuous_route_experiment as runner
        def analyze(case, protocol, deadline, expected_hashes):
            result = runner.analyze_capture(case, protocol, deadline)
            return {**result, 'analysis_returncode': 2}

        with mock.patch.object(runner, 'launch_job', side_effect=self.deliver_capture), \
             mock.patch.object(runner, 'launch_analysis', side_effect=analyze), \
             mock.patch.object(runner.continuous_capture, 'finalize') as finalize:
            self.assertEqual(self.invoke('--run'), 2)
        finalize.assert_not_called()
        summary = json.loads((self.output / 'summary.json').read_bytes())
        self.assertFalse(summary['acquisition_complete'])
        self.assertEqual(summary['planned_slots_total'], 900)
        self.assertTrue(all(row['status'] == 'analysis_failed' for row in summary['attempts']))

    def test_bad_raw_truth_does_not_pass_acquisition_with_a_valid_sensor_contract(self):
        import continuous_route_experiment as runner

        def audit(sensor, protocol, report):
            metadata = json.loads((sensor.parent.parent / 'control.json').read_bytes())
            return dict(contract_ready=True, capture_spec_matches=True, input_unchanged=True,
                sampling_quality_passed=True, source_kind='ue_continuous',
                **{key: metadata[key] for key in (
                    'sequence_id', 'attempt_id', 'producer_commit', 'scene_sha256')})

        def analyze(case, protocol, deadline, expected_hashes):
            result = runner.analyze_capture(case, protocol, deadline)
            return {**result, 'analysis_returncode': 2}

        with mock.patch.object(runner, 'launch_job', side_effect=self.deliver_capture), \
             mock.patch.object(runner, 'launch_analysis', side_effect=analyze), \
             mock.patch.object(runner.route_capture_quality, 'audit_to_report', side_effect=audit), \
             mock.patch.object(runner.continuous_capture, 'finalize',
                 side_effect=ValueError('invalid_raw_rotation')) as finalize:
            self.assertEqual(self.invoke('--run'), 2)
        self.assertEqual(finalize.call_count, 3)
        summary = json.loads((self.output / 'summary.json').read_bytes())
        self.assertTrue(summary['producer_completed'])
        self.assertTrue(all(row['sensor_contract_ready'] for row in summary['attempts']))
        self.assertTrue(all(row['stage'] == 'finalize' for row in summary['attempts']))
        self.assertFalse(summary['acquisition_complete'])

    def test_changed_input_between_audit_and_finalize_blocks_replay(self):
        import continuous_route_experiment as runner

        self.assertEqual(self.invoke(), 0)
        case = self.output / 'dev-loop'
        self.deliver_capture(case / 'capture.job.json')
        config = json.loads((case / 'control.json').read_bytes())
        audit = dict(contract_ready=True, sampling_quality_passed=True,
            capture_spec_matches=True, input_unchanged=True, source_kind='ue_continuous',
            input_sha256_after='c'*64, **{key: config[key] for key in (
                'sequence_id', 'attempt_id', 'producer_commit', 'scene_sha256')})
        with mock.patch.object(runner.route_capture_quality, 'audit_to_report', return_value=audit), \
             mock.patch.object(runner.continuous_capture, 'finalize',
                 return_value={'input_sha256': 'd'*64}), \
             mock.patch.object(runner.sensor_projection, 'derive_rgb') as project:
            result = runner.analyze_capture(case, self.output / 'protocol.json', self.deadline.isoformat())
        self.assertTrue(result['sensor_contract_ready'])
        self.assertFalse(result['capture_verified'])
        self.assertFalse(result['sampling_quality_passed'])
        self.assertFalse(result['replay_complete'])
        self.assertEqual(result['stage'], 'finalize')
        self.assertEqual(result['reason'], 'audit_finalize_sensor_hash_mismatch')
        project.assert_not_called()

    def test_replay_uses_separate_rgb_and_evaluation_roots_and_fixed_seeds(self):
        import continuous_route_experiment as runner
        self.assertEqual(self.invoke(), 0)
        case = self.output / 'dev-loop'
        config = json.loads((case / 'control.json').read_bytes())
        raw = case / 'capture/evaluation-raw'
        def capture_job(path):
            return self.deliver_capture(path) if path.parent == case else 1

        import synthetic_slam_control
        synthetic = self.root / 'synthetic-test-data'
        synthetic_slam_control.make_control(synthetic, kind='blank', frames=12)
        real_subprocess_run = subprocess.run
        observed_seeds = []

        def inspect_estimator_command(command, **kwargs):
            self.assertEqual(Path(command[1]).name, 'monocular_vo.py')
            self.assertEqual(Path(command[2]), case / 'rgb-package/input')
            self.assertNotIn(str(case / 'rgb-evaluation'), command)
            self.assertNotIn(str(raw), command)
            observed_seeds.append(int(command[command.index('--seed') + 1]))
            return real_subprocess_run(command, **kwargs)

        def analyze(route_case, protocol, deadline, expected_hashes):
            self.assertIn(REPO / 'ue5/tools/monocular_vo.py', expected_hashes)
            with mock.patch.object(runner.offline_slam_suite.subprocess, 'run',
                    side_effect=inspect_estimator_command):
                result = runner.analyze_capture(route_case, protocol, deadline)
            return {**result, 'analysis_returncode': 0}

        def derive_rgb(source, package):
            self.assertEqual(source, case / 'capture/input')
            shutil.copytree(synthetic / 'input', package / 'input')

        def project_truth(source, package, evaluation, rgb_evaluation):
            self.assertEqual(source, case / 'capture/input')
            self.assertEqual(package, case / 'rgb-package')
            self.assertEqual(evaluation, case / 'evaluation')
            shutil.copytree(synthetic / 'evaluation', rgb_evaluation)
        with mock.patch.object(runner, 'launch_job', side_effect=capture_job), \
             mock.patch.object(runner, 'launch_analysis', side_effect=analyze), \
             mock.patch.object(runner.route_capture_quality, 'audit_to_report',
                 return_value=dict(contract_ready=True, sampling_quality_passed=True,
                    capture_spec_matches=True, sequence_id='dev-loop', attempt_id='attempt-1',
                    source_kind='ue_continuous', producer_commit='a'*40,
                    scene_sha256=config['scene_sha256'], input_unchanged=True, input_sha256_after='c'*64)), \
             mock.patch.object(runner.continuous_capture, 'finalize', return_value={'input_sha256': 'c'*64}), \
             mock.patch.object(runner.sensor_projection, 'derive_rgb', side_effect=derive_rgb), \
             mock.patch.object(runner.slam_truth_projection, 'project_truth', side_effect=project_truth):
            self.assertEqual(self.invoke('--run'), 2)
        self.assertEqual(observed_seeds, [0, 1, 2])
        self.assertTrue((case / 'offline-suite/seed-2/score.json').is_file())
        rows = [json.loads(line) for line in (self.output / 'attempt-ledger.jsonl').read_bytes().splitlines()]
        self.assertEqual([(row['route'], row['phase']) for row in rows], [
            ('dev-loop', 'capture'), ('test-loop', 'capture'), ('test-no-loop', 'capture'),
            ('dev-loop', 'analysis')])
