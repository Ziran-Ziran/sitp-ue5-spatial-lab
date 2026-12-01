"""Synthetic sensor-only contract tests; no UE, truth, model or GPU."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np

import continuous_slam_input as intake


class ContinuousInputTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name) / 'input'
        self.root.mkdir()
        (self.root / 'rgb').mkdir()
        (self.root / 'depth').mkdir()
        self.meta = dict(schema_version=1, contract='sitp_continuous_sensor',
            sequence_id='control-dev', attempt_id='attempt-001', source_kind='synthetic_fixture',
            time_source='sensor_capture_monotonic', expected_frames=4, target_hz=10.0,
            producer_commit='a'*40, scene_sha256='b'*64, modality='rgbd',
            calibration=dict(w=8, h=6, fx=4.0, fy=4.0, cx=3.5, cy=2.5,
                distortion='none', pixel_centers='integer', axes='right_down_forward'),
            depth=dict(unit='millimetres', meaning='optical_axis', invalid_values=[0,65535],
                maximum_valid_mm=30000, registration='coincident_registered'))
        self.rows=[]
        for i in range(4):
            rgb=np.full((6,8,3),i*30,np.uint8)
            depth=np.full((6,8),2000,np.uint16)
            name=f'frame_{i:06}.png'
            cv2.imwrite(str(self.root/'rgb'/name),rgb)
            cv2.imwrite(str(self.root/'depth'/name),depth)
            t=10+i*.1
            self.rows.append(dict(frame_id=i,status='captured',failure_reason=None,
                t_sensor_s=t,t_sim_s=i*.1,capture_start_monotonic_s=t-.01,
                capture_end_monotonic_s=t+.01,rgb_t_sim_s=i*.1,depth_t_sim_s=i*.1,
                rgb_sha256=self.digest(self.root/'rgb'/name),
                depth_sha256=self.digest(self.root/'depth'/name)))

    @staticmethod
    def digest(p):
        return hashlib.sha256(p.read_bytes()).hexdigest()

    def save(self):
        (self.root/'sequence.json').write_text(json.dumps(self.meta),encoding='utf-8')
        (self.root/'frames.jsonl').write_text('\n'.join(json.dumps(x) for x in self.rows),encoding='utf-8')

    def audit(self):
        self.save()
        return intake.inspect(self.root)

    def test_complete_fixture_checks_every_image_but_is_not_ue_acceptance(self):
        self.save()
        truth=self.root.parent/'evaluation'
        truth.mkdir(); (truth/'poses.jsonl').write_bytes(b'NOT JSON')
        before={p.name:self.digest(p) for p in self.root.glob('*.json*')}
        result=intake.inspect(self.root)
        self.assertTrue(result['contract_ready'],result)
        self.assertFalse(result['ue_capture_accepted'])
        self.assertEqual(result['frames_delivered'],4)
        self.assertEqual(result['images_decoded'],8)
        self.assertEqual(result['ground_truth_usage'],'none')
        self.assertEqual(before,{p.name:self.digest(p) for p in self.root.glob('*.json*')})
        self.assertNotIn(str(self.root),json.dumps(result))

    def test_dropped_slot_stays_in_denominator_and_requires_no_image(self):
        row=self.rows[1]
        row.update(status='dropped',failure_reason='readback_failed',rgb_sha256=None,
            depth_sha256=None,rgb_t_sim_s=None,depth_t_sim_s=None)
        for directory in ['rgb','depth']:
            (self.root/directory/'frame_000001.png').unlink()
        result=self.audit()
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual((result['frames_expected'],result['frames_delivered'],result['frames_dropped']),(4,3,1))

    def test_rgb_only_cannot_contain_depth(self):
        self.meta['modality']='rgb'; self.meta['depth']=None
        for r in self.rows: r.update(depth_sha256=None,depth_t_sim_s=None)
        self.assertFalse(self.audit()['contract_ready'])
        for p in (self.root/'depth').iterdir(): p.unlink()
        (self.root/'depth').rmdir()
        result=self.audit()
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['images_decoded'],4)

    def test_nominal_static_or_unknown_sources_cannot_be_promoted(self):
        for key,value in [('time_source','nominal_frame_id_over_target_hz'),
                          ('source_kind','rgbd_offline_pose_replay'),('schema_version',True)]:
            with self.subTest(key=key):
                old=self.meta[key]; self.meta[key]=value
                self.assertFalse(self.audit()['contract_ready']); self.meta[key]=old

    def test_privileged_fields_and_unexpected_files_are_rejected(self):
        for container,key in [(self.meta,'start_pose'),(self.meta['calibration'],'ground_truth'),
                              (self.rows[0],'camera_pose')]:
            container[key]=[0,0,0]
            self.assertFalse(self.audit()['contract_ready'])
            del container[key]
        (self.root/'poses.jsonl').write_bytes(b'DO NOT READ')
        result=self.audit()
        self.assertIn('unexpected_sensor_entries',result['errors'])

    def test_missing_reordered_duplicate_and_empty_slots_fail(self):
        original=copy.deepcopy(self.rows)
        for rows in [original[:3],original[::-1],[original[0]]*4,[]]:
            self.rows=rows
            self.assertFalse(self.audit()['contract_ready'])

    def test_incomplete_stream_keeps_declared_denominator(self):
        self.rows.pop()
        result=self.audit()
        self.assertFalse(result['contract_ready'])
        self.assertEqual(result['frames_expected'],4)

    def test_jpeg_bytes_under_png_name_are_rejected(self):
        p=self.root/'rgb/frame_000000.png'
        ok,data=cv2.imencode('.jpg',np.zeros((6,8,3),np.uint8))
        self.assertTrue(ok); p.write_bytes(data.tobytes())
        self.rows[0]['rgb_sha256']=self.digest(p)
        self.assertIn('png_encoding_required',self.audit()['errors'])

    def test_design_binding_does_not_accept_small_fixture_as_planned_capture(self):
        self.save()
        path=Path(__file__).resolve().parents[2]/'experiments/slam/s1-control-v1.json'
        result=intake.inspect(self.root,path)
        self.assertIn('sensor_design_mismatch',result['errors'])

    def test_nonfinite_bool_and_backward_clocks_fail(self):
        original=copy.deepcopy(self.rows)
        for field,value in [('t_sensor_s',float('nan')),('t_sim_s',True),
            ('t_sensor_s',9.0),('capture_end_monotonic_s',9.0),('rgb_t_sim_s',float('inf'))]:
            self.rows=copy.deepcopy(original); self.rows[1][field]=value
            with self.subTest(field=field,value=value): self.assertFalse(self.audit()['contract_ready'])

    def test_depth_sync_and_capture_windows_checked(self):
        self.rows[1]['depth_t_sim_s']+=.006
        self.assertFalse(self.audit()['contract_ready'])
        self.rows[1]['depth_t_sim_s']-=.006
        self.rows[1]['capture_start_monotonic_s']=9.0
        self.assertFalse(self.audit()['contract_ready'])

    def test_individual_sensor_sim_clocks_cannot_reverse_within_sync_tolerance(self):
        self.rows[1].update(t_sim_s=.1,rgb_t_sim_s=.104,depth_t_sim_s=.104)
        self.rows[2].update(t_sim_s=.101,rgb_t_sim_s=.097,depth_t_sim_s=.097)
        self.assertFalse(self.audit()['contract_ready'])

    def test_huge_design_number_is_a_json_rejection_not_cli_traceback(self):
        path=Path(__file__).resolve().parents[2]/'experiments/slam/s1-control-v1.json'
        design=json.loads(path.read_text(encoding='utf-8'))
        design['capture']['target_hz']=10**400
        p=self.root.parent/'design.json'; p.write_text(json.dumps(design),encoding='utf-8')
        command=[sys.executable,str(Path(intake.__file__)),'--design',str(p)]
        r=subprocess.run(command,capture_output=True,text=True)
        self.assertEqual(r.returncode,2)
        self.assertFalse(json.loads(r.stdout)['design_valid'])
        self.assertNotIn('Traceback',r.stderr)

    def test_deep_json_is_a_bounded_rejection_for_input_and_design_cli(self):
        self.save()
        p=self.root/'sequence.json'; p.write_text('['*100000+'0'+']'*100000)
        for arguments in [[str(self.root)],['--design',str(p)]]:
            command=[sys.executable,str(Path(intake.__file__)),*arguments]
            r=subprocess.run(command,capture_output=True,text=True)
            self.assertEqual(r.returncode,2,r.stderr)
            json.loads(r.stdout)
            self.assertNotIn('Traceback',r.stderr)

    def test_calibration_numeric_and_dimension_checks(self):
        original=copy.deepcopy(self.meta['calibration'])
        for field,value in [('fx',0),('w',9),('cx',99),('fy',True),('distortion','unknown')]:
            self.meta['calibration']=copy.deepcopy(original); self.meta['calibration'][field]=value
            self.assertFalse(self.audit()['contract_ready'])

    def test_bad_hash_changed_depth_and_extra_images_fail(self):
        self.rows[0]['rgb_sha256']='0'*64
        self.assertIn('image_hash_mismatch',self.audit()['errors'])
        self.rows[0]['rgb_sha256']=self.digest(self.root/'rgb/frame_000000.png')
        p=self.root/'depth/frame_000000.png'
        cv2.imwrite(str(p),np.full((6,8),31000,np.uint16))
        self.rows[0]['depth_sha256']=self.digest(p)
        self.assertIn('depth_out_of_range',self.audit()['errors'])
        cv2.imwrite(str(p),np.full((6,8),2000,np.uint16))
        self.rows[0]['depth_sha256']=self.digest(p)
        (self.root/'rgb/extra.png').write_bytes(b'extra')
        self.assertIn('image_set_mismatch',self.audit()['errors'])

    def test_boolean_depth_invalid_code_is_not_integer_zero(self):
        self.meta['depth']['invalid_values']=[False,65535]
        self.assertFalse(self.audit()['contract_ready'])

    def test_duplicate_json_keys_do_not_hide_conflicting_metadata(self):
        self.save()
        p=self.root/'sequence.json'
        p.write_text(p.read_text(encoding='utf-8').replace('"schema_version": 1',
            '"schema_version": 2, "schema_version": 1'),encoding='utf-8')
        self.assertIn('duplicate_json_key',intake.inspect(self.root)['errors'])

    def test_design_is_separate_from_historical_navigation_and_has_no_bound_data(self):
        path=Path(__file__).resolve().parents[2]/'experiments/slam/s1-control-v1.json'
        design=intake.read_design(path)
        self.assertEqual(design['contract'],'sitp_slam_design')
        self.assertFalse(design['dataset_bound'])
        self.assertEqual(design['accepted_sequences'],[])
        for field,value in [('dataset_bound',True),('runner_implemented',True),
                            ('accepted_sequences',['pretend-complete'])]:
            changed=copy.deepcopy(design); changed[field]=value
            target=self.root.parent/'design.json'
            target.write_text(json.dumps(changed),encoding='utf-8')
            with self.assertRaises(ValueError): intake.read_design(target)

    def test_invalid_depth_pixels_and_repeated_rgb_are_reported(self):
        p=self.root/'depth/frame_000000.png'
        depth=np.full((6,8),65535,np.uint16); depth[0,0]=2000
        cv2.imwrite(str(p),depth); self.rows[0]['depth_sha256']=self.digest(p)
        a=self.root/'rgb/frame_000000.png'; b=self.root/'rgb/frame_000001.png'
        b.write_bytes(a.read_bytes()); self.rows[1]['rgb_sha256']=self.digest(b)
        result=self.audit()
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['repeated_rgb_frames'],1)
        self.assertAlmostEqual(result['depth_valid_fraction_min'],1/48)

    def test_malformed_json_fails_without_traceback_and_cli_returns_two(self):
        self.save(); (self.root/'sequence.json').write_text('[]')
        self.assertFalse(intake.inspect(self.root)['contract_ready'])
        command=[sys.executable,str(Path(intake.__file__)),str(self.root)]
        r=subprocess.run(command,capture_output=True,text=True)
        self.assertEqual(r.returncode,2)
        self.assertFalse(json.loads(r.stdout)['contract_ready'])
        self.assertNotIn('Traceback',r.stderr)

    def test_symlink_sensor_root_is_rejected(self):
        self.save(); link=self.root.parent/'linked'
        try: link.symlink_to(self.root,target_is_directory=True)
        except OSError: self.skipTest('symlink creation unavailable on this host')
        self.assertIn('unsafe_sensor_path',intake.inspect(link)['errors'])


if __name__=='__main__':
    unittest.main()
