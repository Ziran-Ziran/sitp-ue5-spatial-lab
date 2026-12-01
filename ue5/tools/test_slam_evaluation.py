"""CPU synthetic controls for independent SLAM scoring; no UE acceptance."""
import copy
import hashlib
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import warnings
from unittest.mock import patch

import cv2
import numpy as np

import continuous_slam_input as intake


def pose(position, angle=0):
    c, s = np.cos(angle), np.sin(angle)
    result = np.eye(4)
    result[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    result[:3, 3] = position
    return result.ravel().tolist()


class ScoringTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.base = Path(self.tmp.name)
        self.input = self.base/'input'
        self.run = self.base/'run'
        self.truth = self.base/'evaluation'
        for p in [self.input/'rgb', self.run, self.truth]:
            p.mkdir(parents=True)
        self.meta = dict(schema_version=1, contract='sitp_continuous_sensor',
            sequence_id='control', attempt_id='one', source_kind='synthetic_fixture',
            time_source='sensor_capture_monotonic', expected_frames=8, target_hz=1,
            producer_commit='a'*40, scene_sha256='b'*64, modality='rgb', depth=None,
            calibration=dict(w=8,h=6,fx=4,fy=4,cx=3.5,cy=2.5,
                distortion='none',pixel_centers='integer',axes='right_down_forward'))
        self.frames = []
        self.positions = np.array([[0,0,0],[1,0,0],[1,1,0],[0,1,0],
                                   [0,0,1],[1,0,1],[1,1,1],[0,1,1]],float)
        self.estimates = []
        self.truth_rows = []
        for i, pos in enumerate(self.positions):
            p=self.input/'rgb'/f'frame_{i:06}.png'
            cv2.imwrite(str(p),np.full((6,8,3),i*25,np.uint8))
            self.frames.append(dict(frame_id=i,status='captured',failure_reason=None,
                t_sensor_s=10+i,t_sim_s=i,capture_start_monotonic_s=9.99+i,
                capture_end_monotonic_s=10.01+i,rgb_t_sim_s=i,depth_t_sim_s=None,
                rgb_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),depth_sha256=None))
            self.estimates.append(dict(frame_id=i,t_sensor_s=10+i,status='tracked',
                map_id=0,Twc=pose(pos),processing_ms=2))
            self.truth_rows.append(dict(frame_id=i,t_sensor_s=10+i,Twc=pose(pos)))
        self.write(self.input/'sequence.json', self.meta)
        self.lines(self.input/'frames.jsonl',self.frames)
        self.run_meta = dict(schema_version=1,contract='sitp_slam_run',algorithm='synthetic',
            modality='rgb',input_sha256=intake.inspect(self.input)['input_sha256'],
            pose_mode='causal',status='finished',failure_reason=None,wall_s=1,seed=0,
            config_sha256='c'*64)
        (self.run/'config.json').write_bytes(b'{"fixture": true}\n')
        self.run_meta['config_sha256']=hashlib.sha256((self.run/'config.json').read_bytes()).hexdigest()
        self.truth_meta = dict(schema_version=1,contract='sitp_slam_truth',
            input_sha256=self.run_meta['input_sha256'],sequence_id='control',attempt_id='one',
            coordinate_system='cv_right_hand_m',pose_direction='Twc',
            time_source='sensor_capture_monotonic',provenance='synthetic_fixture')

    @staticmethod
    def write(p, value):
        p.write_text(json.dumps(value),encoding='utf-8')

    @staticmethod
    def lines(p, value):
        p.write_text('\n'.join(json.dumps(x) for x in value)+'\n',encoding='utf-8')

    def save(self):
        self.write(self.run/'run.json',self.run_meta)
        self.lines(self.run/'estimates.jsonl',self.estimates)
        self.write(self.truth/'evaluation.json',self.truth_meta)
        self.lines(self.truth/'truth.jsonl',self.truth_rows)

    def score(self):
        self.save()
        return importlib.import_module('slam_evaluation').score_run(self.input,self.run,self.truth)

    def test_module_has_scoring_entrypoint(self):
        self.assertIsNotNone(importlib.util.find_spec('slam_evaluation'), 'missing independent scorer')

    def test_monocular_sim3_removes_global_scale_and_rigid_gauge(self):
        rotation=np.array([[0,-1,0],[1,0,0],[0,0,1]])
        for row,pos in zip(self.estimates,self.positions):
            t=np.eye(4); t[:3,:3]=rotation; t[:3,3]=2*rotation@pos+[5,4,3]
            row['Twc']=t.ravel().tolist()
        result=self.score()
        self.assertTrue(result['contract_ready'],result)
        self.assertFalse(result['ue_capture_accepted'])
        self.assertAlmostEqual(result['ate_rmse_m'],0,places=10)
        self.assertAlmostEqual(result['rpe_translation_rmse_m'],0,places=10)
        self.assertAlmostEqual(result['rpe_rotation_rmse_deg'],0,places=6)
        self.assertAlmostEqual(result['segments'][0]['scale'],.5)
        self.assertEqual(result['segments'][0]['fit_frame_ids'],list(range(8)))

    def test_rgbd_never_rescales_estimate(self):
        self.meta.update(modality='rgbd',depth=intake.DEPTH.copy())
        (self.input/'depth').mkdir()
        for i,row in enumerate(self.frames):
            p=self.input/'depth'/f'frame_{i:06}.png'
            cv2.imwrite(str(p),np.full((6,8),2000,np.uint16))
            row.update(depth_t_sim_s=i,depth_sha256=hashlib.sha256(p.read_bytes()).hexdigest())
        self.write(self.input/'sequence.json',self.meta)
        self.lines(self.input/'frames.jsonl',self.frames)
        self.run_meta.update(modality='rgbd',input_sha256=intake.inspect(self.input)['input_sha256'])
        self.truth_meta['input_sha256']=self.run_meta['input_sha256']
        for row,pos in zip(self.estimates,self.positions): row['Twc']=pose(pos*2)
        result=self.score()
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['segments'][0]['alignment'],'SE3')
        self.assertEqual(result['segments'][0]['scale'],1)
        self.assertGreater(result['ate_rmse_m'],.5)
        # Six unit edges and one sqrt(2) edge: sum of squared distances is eight.
        self.assertAlmostEqual(result['rpe_translation_rmse_m'],np.sqrt(8/7))

    def test_finite_extreme_coordinates_never_escape_as_nonfinite_json(self):
        # Input numeric validity alone does not guarantee stable covariance arithmetic.
        for row,pos in zip(self.estimates,self.positions): row['Twc']=pose(pos*1e154)
        for row,pos in zip(self.truth_rows,self.positions): row['Twc']=pose(pos*1e154)
        with warnings.catch_warnings(record=True) as emitted:
            warnings.simplefilter('always')
            result=self.score()
        self.assertEqual(emitted,[])
        self.assertFalse(result['contract_ready'])
        json.dumps(result,allow_nan=False)

    def test_failed_prefix_and_dropped_slots_keep_all_planned_frames(self):
        self.frames[1].update(status='dropped',failure_reason='readback_failed',
            rgb_t_sim_s=None,rgb_sha256=None)
        (self.input/'rgb'/'frame_000001.png').unlink()
        self.lines(self.input/'frames.jsonl',self.frames)
        fingerprint=intake.inspect(self.input)['input_sha256']
        self.run_meta.update(input_sha256=fingerprint,status='failed',failure_reason='backend_error')
        self.truth_meta['input_sha256']=fingerprint
        self.estimates=self.estimates[:3]
        self.estimates[1].update(status='missing_input',map_id=None,Twc=None)
        result=self.score()
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['coverage']['planned'],8)
        self.assertEqual(result['coverage']['tracked'],2)
        self.assertEqual(result['coverage']['not_processed'],5)
        self.assertEqual(result['coverage']['missing_input'],1)
        self.assertEqual(result['coverage']['tracked_fraction'],.25)
        self.assertIsNone(result['ate_rmse_m'])

    def test_reused_map_id_after_lost_is_separate_and_never_stitched(self):
        self.estimates[3].update(status='lost',map_id=None,Twc=None)
        result=self.score()
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual([s['frame_ids'] for s in result['segments']],[[0,1,2],[4,5,6,7]])
        self.assertEqual(sum(s['rpe_pairs'] for s in result['segments']),5)

    def test_switching_map_id_starts_a_new_gauge(self):
        for row in self.estimates[4:]: row['map_id']=1
        for row,pos in zip(self.estimates[4:],self.positions[4:]): row['Twc']=pose(3*pos+[50,4,3])
        result=self.score()
        self.assertEqual(len(result['segments']),2)
        self.assertAlmostEqual(result['ate_rmse_m'],0,places=10)

    def test_collinear_or_unknown_truth_is_not_fitted(self):
        for i,row in enumerate(self.truth_rows): row['Twc']=pose([i,0,0])
        result=self.score()
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['coverage']['tracked'],8)
        self.assertIsNone(result['ate_rmse_m'])
        self.assertEqual(result['segments'][0]['reason'],'degenerate_position_alignment')
        for row in self.truth_rows: row['Twc']=None
        self.assertIsNone(self.score()['ate_rmse_m'])

    def test_missing_truth_breaks_rpe_without_interpolation(self):
        self.truth_rows[3]['Twc']=None
        result=self.score()
        self.assertEqual(result['segments'][0]['rpe_pairs'],5)
        self.assertEqual(result['coverage']['truth_associated'],7)

    def test_rejects_incomplete_finished_duplicate_reordered_and_wrong_time(self):
        original=copy.deepcopy(self.estimates)
        for changed in [original[:3],original[::-1],original+[original[-1]]]:
            self.estimates=changed
            self.assertFalse(self.score()['contract_ready'])
        self.estimates=original
        self.estimates[1]['t_sensor_s']+=.021
        self.assertFalse(self.score()['contract_ready'])

    def test_rejects_privileged_fields_invalid_transforms_and_hashes(self):
        for key,value in [('ground_truth',[]),('seed',True),('input_sha256','0'*64)]:
            original=copy.deepcopy(self.run_meta)
            self.run_meta[key]=value
            self.assertFalse(self.score()['contract_ready'])
            self.run_meta=original
        for pose_value in [[0]*16,pose([0,0,0])[:-1],[True]*16]:
            self.estimates[0]['Twc']=pose_value
            self.assertFalse(self.score()['contract_ready'])

    def test_truth_identity_and_time_must_bind_input(self):
        self.truth_meta['attempt_id']='different'
        self.assertFalse(self.score()['contract_ready'])
        self.truth_meta['attempt_id']='one'
        self.truth_rows[0]['t_sensor_s']+=.03
        self.assertFalse(self.score()['contract_ready'])

    def retime_sensor(self, start=10):
        self.meta['target_hz']=30
        for i,frame in enumerate(self.frames):
            t=start+i/30
            frame.update(t_sensor_s=t,t_sim_s=i/30,capture_start_monotonic_s=max(0,t-.001),
                         capture_end_monotonic_s=t+.001,rgb_t_sim_s=i/30)
            self.estimates[i]['t_sensor_s']=self.truth_rows[i]['t_sensor_s']=t
        self.write(self.input/'sequence.json',self.meta)
        self.lines(self.input/'frames.jsonl',self.frames)
        audit=intake.inspect(self.input)
        self.assertTrue(audit['contract_ready'],audit)
        self.run_meta['input_sha256']=self.truth_meta['input_sha256']=audit['input_sha256']

    def test_estimate_and_truth_clocks_cannot_reverse_within_association_tolerance(self):
        self.retime_sensor()
        for rows in [self.estimates,self.truth_rows]:
            original=[r['t_sensor_s'] for r in rows]
            with self.subTest(stream='estimate' if rows is self.estimates else 'truth'):
                for i,row in enumerate(rows): row['t_sensor_s']=original[i]+(.019 if i%2==0 else -.019)
                self.assertLess(rows[1]['t_sensor_s'],rows[0]['t_sensor_s'])
                self.assertFalse(self.score()['contract_ready'])
            for row,t in zip(rows,original): row['t_sensor_s']=t

    def test_estimate_and_truth_clocks_cannot_equal_within_association_tolerance(self):
        self.retime_sensor()
        for rows in [self.estimates,self.truth_rows]:
            original=[r['t_sensor_s'] for r in rows]
            rows[0]['t_sensor_s']=rows[1]['t_sensor_s']=sum(original[:2])/2
            with self.subTest(stream='estimate' if rows is self.estimates else 'truth'):
                self.assertFalse(self.score()['contract_ready'])
            for row,t in zip(rows,original): row['t_sensor_s']=t

    def test_estimate_and_truth_clocks_cannot_be_negative_near_zero(self):
        self.retime_sensor(start=0)
        for rows in [self.estimates,self.truth_rows]:
            rows[0]['t_sensor_s']=-.001
            with self.subTest(stream='estimate' if rows is self.estimates else 'truth'):
                self.assertFalse(self.score()['contract_ready'])
            rows[0]['t_sensor_s']=0

    def test_cli_serializes_surrogate_and_non_gbk_reason_as_json_for_stdout_and_report(self):
        scorer=importlib.import_module('slam_evaluation')
        self.run_meta.update(status='failed',failure_reason='bad\ud800\U0001f9ed')
        self.save()
        report=self.base/'unicode-report.json'
        command=[sys.executable,scorer.__file__,str(self.input),str(self.run),str(self.truth),
                 '--report',str(report)]
        environment=dict(os.environ,PYTHONIOENCODING='gbk:strict')
        completed=subprocess.run(command,capture_output=True,env=environment)
        self.assertEqual(completed.returncode,0,completed.stderr)
        result=json.loads(completed.stdout.decode('ascii'))
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['failure_reason'],self.run_meta['failure_reason'])
        self.assertEqual(json.loads(report.read_text(encoding='utf-8')),result)

    def test_artifacts_unchanged_and_mutations_detected(self):
        self.save()
        paths=[self.run/'run.json',self.run/'estimates.jsonl',
               self.truth/'evaluation.json',self.truth/'truth.jsonl']
        before=[p.read_bytes() for p in paths]
        scorer=importlib.import_module('slam_evaluation')
        result=scorer.score_run(self.input,self.run,self.truth)
        self.assertTrue(result['artifacts_unchanged'])
        self.assertEqual(before,[p.read_bytes() for p in paths])
        original=scorer._score_segments
        def mutate(*args,**kwargs):
            value=original(*args,**kwargs)
            paths[1].write_bytes(paths[1].read_bytes()+b'\n')
            return value
        with patch.object(scorer,'_score_segments',mutate):
            result=scorer.score_run(self.input,self.run,self.truth)
        self.assertFalse(result['contract_ready'])
        self.assertIn('artifacts_changed_during_scoring',result['errors'])

    def test_cli_outputs_json_and_refuses_overwrite(self):
        self.save()
        scorer=importlib.import_module('slam_evaluation')
        command=[sys.executable,scorer.__file__,str(self.input),str(self.run),str(self.truth)]
        result=subprocess.run(command,capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertTrue(json.loads(result.stdout)['contract_ready'])
        output=self.base/'report.json'
        result=subprocess.run(command+['--report',str(output)],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)
        before=output.read_bytes()
        result=subprocess.run(command+['--report',str(output)],capture_output=True,text=True)
        self.assertEqual(result.returncode,2)
        self.assertEqual(output.read_bytes(),before)

    def test_config_bytes_are_required_and_hash_bound(self):
        (self.run/'config.json').unlink()
        self.assertFalse(self.score()['contract_ready'])
        (self.run/'config.json').write_bytes(b'{}')
        self.assertFalse(self.score()['contract_ready'])
        self.run_meta['config_sha256']=hashlib.sha256(b'{}').hexdigest()
        self.assertTrue(self.score()['config_hash_verified'])
        (self.run/'config.json').write_bytes(b'{}\n')
        self.assertFalse(self.score()['contract_ready'])

    def test_known_rotation_rpe_is_reported_in_degrees(self):
        for i,row in enumerate(self.estimates): row['Twc']=pose(self.positions[i],np.deg2rad(i*10))
        result=self.score()
        self.assertAlmostEqual(result['rpe_rotation_rmse_deg'],10,places=6)

    def test_failed_unprocessed_dropped_tail_is_accepted_but_cannot_resume(self):
        self.run_meta.update(status='failed',failure_reason='budget')
        for row in self.estimates[4:]: row.update(status='not_processed',map_id=None,Twc=None)
        self.frames[5].update(status='dropped',failure_reason='readback_failed',
            rgb_t_sim_s=None,rgb_sha256=None)
        (self.input/'rgb'/'frame_000005.png').unlink()
        self.lines(self.input/'frames.jsonl',self.frames)
        fingerprint=intake.inspect(self.input)['input_sha256']
        self.run_meta['input_sha256']=self.truth_meta['input_sha256']=fingerprint
        result=self.score()
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['coverage']['not_processed'],4)
        self.estimates[-1].update(status='lost')
        self.assertFalse(self.score()['contract_ready'])

    def test_nested_roots_and_report_inside_artifacts_rejected(self):
        scorer=importlib.import_module('slam_evaluation')
        self.save()
        result=scorer.score_run(self.input,self.run,self.input/'rgb')
        self.assertIn('scoring_roots_must_be_separate',result['errors'])
        command=[sys.executable,scorer.__file__,str(self.input),str(self.run),str(self.truth),
                 '--report',str(self.truth/'report.json')]
        result=subprocess.run(command,capture_output=True,text=True)
        self.assertEqual(result.returncode,2)
        self.assertFalse((self.truth/'report.json').exists())


if __name__=='__main__':
    unittest.main()
