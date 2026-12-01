"""Calibrated two-view CPU controls and sensor-only replay accounting."""
import hashlib
from itertools import chain, repeat
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import monocular_vo as vo
import test_continuous_slam_input as fixtures


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.k=np.array([[320.,0,319.5],[0,320.,239.5],[0,0,1.]])
        rng=np.random.default_rng(7)
        self.points=rng.uniform([-2,-1.5,3],[2,1.5,8],(300,3))

    def project(self,points):
        pixel=points@self.k.T
        return pixel[:,:2]/pixel[:,2,None]

    def test_nonplanar_translation_and_rotation_recover_direction_without_depth_input(self):
        rotation,_=cv2.Rodrigues(np.array([.01,.025,-.015]))
        translation=np.array([-.3,.03,.02])
        first=self.project(self.points)
        second=self.project(self.points@rotation.T+translation)
        result=vo.relative_pose(first,second,self.k,seed=0)
        self.assertIsNotNone(result)
        self.assertLess(np.linalg.norm(result[:3,:3]-rotation),.02)
        self.assertGreater(np.dot(result[:3,3],translation/np.linalg.norm(translation)),.98)
        self.assertAlmostEqual(np.linalg.norm(result[:3,3]),1.,places=6)

    def test_stationary_pure_rotation_and_too_few_features_are_not_translation_tracks(self):
        first=self.project(self.points)
        rotation,_=cv2.Rodrigues(np.array([0.,.04,0.]))
        for second in [first,self.project(self.points@rotation.T)]:
            self.assertIsNone(vo.relative_pose(first,second,self.k,seed=0))
        self.assertIsNone(vo.relative_pose(first[:4],first[:4],self.k,seed=0))

    def test_diagnostic_observes_real_pose_support_after_geometry(self):
        first = self.project(self.points)
        second = self.project(self.points + np.array([-.3,.03,.02]))
        diagnostics = {}
        baseline = vo.relative_pose(first, second, self.k, seed=0)
        measured = vo.relative_pose(first, second, self.k, seed=0, diagnostic=diagnostics)
        np.testing.assert_array_equal(baseline, measured)
        self.assertEqual(diagnostics['essential_shape'], [3, 3])
        self.assertGreaterEqual(diagnostics['essential_inliers'], diagnostics['recover_pose_inliers'])
        self.assertGreaterEqual(diagnostics['recover_pose_inliers'], 12)
        self.assertGreaterEqual(diagnostics['median_parallax_deg'], .2)
        self.assertIsNone(diagnostics.get('first_rejection_stage'))

    def test_diagnostic_distinguishes_an_essential_solver_exception(self):
        first = self.project(self.points)
        second = self.project(self.points + np.array([-.3,.03,.02]))
        diagnostics = {}
        with patch.object(vo.cv2, 'findEssentialMat', side_effect=cv2.error('synthetic solver error')):
            self.assertIsNone(vo.relative_pose(first, second, self.k, diagnostic=diagnostics))
        self.assertEqual(diagnostics['first_rejection_stage'], 'essential_solver_exception')
        self.assertEqual(diagnostics['exception_type'], 'error')
        self.assertIsNone(diagnostics.get('recover_pose_inliers'))

    def test_pose_direction_composes_inverse_relative_camera_motion(self):
        transform=np.eye(4); transform[0,3]=-1.
        previous=np.eye(4); previous[1,3]=2.
        current=vo.advance_pose(previous,transform)
        np.testing.assert_allclose(current[:3,3],[1.,2.,0.])

    def test_valid_low_baseline_parallax_is_not_rejected_by_default_unit_depth_cutoff(self):
        # Depth / translation is 60..160, above recoverPose's default 50-unit cutoff.
        first=self.project(self.points)
        second=self.project(self.points+np.array([-.05,0.,0.]))
        result=vo.relative_pose(first,second,self.k,seed=0)
        self.assertIsNotNone(result)
        self.assertGreater(np.dot(result[:3,3],[-1,0,0]),.99)

    def test_image_tracking_uses_real_lk_and_pixel_geometry(self):
        rng=np.random.default_rng(5)
        world=rng.uniform([-2,-1.3,3],[2,1.3,8],(700,3))
        patches=rng.integers(40,255,(700,5,5),dtype=np.uint8)
        images=[]
        for center in [np.zeros(3),np.array([.1,.02,0.])]:
            points=world-center
            uv=self.project(points)
            image=np.zeros((480,640),np.uint8)
            for i in np.argsort(points[:,2])[::-1]:
                x,y=np.round(uv[i]).astype(int)
                if 3<=x<637 and 3<=y<477: image[y-2:y+3,x-2:x+3]=patches[i]
            images.append(image)
        p,q=vo.correspondences(*images)
        relative=vo.relative_pose(p,q,self.k)
        self.assertGreater(len(p),100)
        self.assertIsNotNone(relative)
        self.assertGreater(np.dot(relative[:3,3],np.array([-.1,-.02,0.])/np.linalg.norm([.1,.02,0.])),.9)


class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.fixture=fixtures.ContinuousInputTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.root=self.fixture.root
        self.fixture.meta['modality']='rgb'; self.fixture.meta['depth']=None
        for row in self.fixture.rows:
            row['depth_sha256']=row['depth_t_sim_s']=None
        for p in (self.root/'depth').iterdir(): p.unlink()
        (self.root/'depth').rmdir()
        self.fixture.save()

    def test_textureless_sequence_keeps_full_failure_denominator_and_never_reads_truth(self):
        evaluation=self.root.parent/'evaluation'; evaluation.mkdir()
        (evaluation/'truth.jsonl').write_bytes(b'NEVER PASS TO VO')
        before={str(p.relative_to(self.root)):hashlib.sha256(p.read_bytes()).hexdigest()
                for p in self.root.rglob('*') if p.is_file()}
        out=self.root.parent/'run'
        run=vo.run(self.root,out,seed=0)
        rows=[json.loads(line) for line in (out/'estimates.jsonl').read_text(encoding='utf-8').splitlines()]
        self.assertEqual(run['status'],'finished')
        self.assertEqual(len(rows),4)
        self.assertTrue(all(row['Twc'] is None for row in rows))
        self.assertEqual(rows[0]['status'],'initializing')
        self.assertTrue(all(row['status']=='lost' for row in rows[1:]))
        self.assertEqual(before,{str(p.relative_to(self.root)):hashlib.sha256(p.read_bytes()).hexdigest()
                for p in self.root.rglob('*') if p.is_file()})

    def development_fixture(self):
        self.fixture.meta['sequence_id'] = 'dev-loop'
        self.fixture.save()

    def test_optional_diagnostics_preserve_tracking_maps_and_poses(self):
        from synthetic_slam_control import make_control

        source = self.root.parent / 'textured'
        make_control(source)
        sensor = source / 'input'
        meta_path = sensor / 'sequence.json'
        meta = json.loads(meta_path.read_bytes())
        meta['sequence_id'] = 'dev-loop'
        meta_path.write_text(json.dumps(meta), encoding='utf-8')
        baseline, instrumented = [self.root.parent/name for name in ('baseline','instrumented')]
        report = instrumented / 'vo-diagnostics.jsonl'
        vo.run(sensor, baseline)
        self.assertEqual({p.name for p in baseline.iterdir()}, {'run.json', 'config.json', 'estimates.jsonl'})
        vo.run(sensor, instrumented, diagnostics_path=report)
        native = [[json.loads(line) for line in (p/'estimates.jsonl').read_bytes().splitlines()]
                  for p in (baseline, instrumented)]
        fields = ('frame_id','t_sensor_s','status','map_id','Twc')
        self.assertEqual([tuple(r[k] for k in fields) for r in native[0]],
                         [tuple(r[k] for k in fields) for r in native[1]])
        self.assertIn('tracked', {row['status'] for row in native[0]})
        self.assertIn('lost', {row['status'] for row in native[0]})
        diagnostics = [json.loads(line) for line in report.read_bytes().splitlines()]
        self.assertEqual([r['status'] for r in diagnostics], [r['status'] for r in native[0]])
        self.assertEqual(diagnostics[0]['first_rejection_stage'], 'first_frame')
        self.assertIsNone(diagnostics[0]['detected_corners'])
        for row in diagnostics[1:]:
            self.assertEqual(row['previous_frame_id'], row['frame_id'] - 1)
            self.assertGreater(row['pair_interval_s'], 0.)
            self.assertEqual(row['first_rejection_stage'] is None, row['status'] == 'tracked')

    def test_features_rejection_preserves_first_stage_and_null_geometry(self):
        self.development_fixture()
        out = self.root.parent / 'run'
        report = out / 'diagnostics.jsonl'
        vo.run(self.root, out, diagnostics_path=report)
        rows = [json.loads(line) for line in report.read_bytes().splitlines()]
        self.assertEqual([row['first_rejection_stage'] for row in rows],
                         ['first_frame'] + ['insufficient_corners']*3)
        self.assertEqual(rows[1]['detected_corners'], 0)
        self.assertIsNone(rows[1]['essential_shape'])
        self.assertIsNone(rows[1]['median_parallax_deg'])

    def test_diagnostic_rejects_existing_nested_and_linked_output(self):
        import os
        import subprocess

        self.development_fixture()
        out = self.root.parent / 'run'
        existing = self.root.parent / 'existing.jsonl'
        existing.write_text('KEEP', encoding='utf-8')
        linked = self.root.parent / 'alias'
        if os.name == 'nt':
            junction = subprocess.run(['cmd.exe','/d','/c','mklink','/J',str(linked),
                str(self.root)], capture_output=True)
            self.assertEqual(junction.returncode, 0, junction.stderr)
        else:
            linked.symlink_to(self.root, target_is_directory=True)
        for report in (existing, self.root/'..'/'input'/'nested.jsonl',
                out/'nested'/'report.jsonl', out/'run.json', out/'config.json',
                out/'estimates.jsonl', linked/'..'/'run'/'report.jsonl'):
            with self.subTest(report=report), self.assertRaises(ValueError):
                vo.run(self.root, out, diagnostics_path=report)
            self.assertFalse(out.exists())
        self.assertEqual(existing.read_text(encoding='utf-8'), 'KEEP')
        self.assertFalse((self.root/'nested.jsonl').exists())
        self.assertFalse((self.root.parent/'report.jsonl').exists())

    def test_diagnostics_require_development_identity(self):
        out = self.root.parent / 'run'
        report = out / 'diagnostics.jsonl'
        with self.assertRaisesRegex(ValueError, 'development_diagnostics_require_dev_loop'):
            vo.run(self.root, out, diagnostics_path=report)
        self.assertFalse(out.exists())
        self.assertFalse(report.exists())

    def test_dropped_input_is_missing_and_resets_reference(self):
        row=self.fixture.rows[1]
        row.update(status='dropped',failure_reason='readback_failed',rgb_sha256=None,rgb_t_sim_s=None)
        (self.root/'rgb/frame_000001.png').unlink(); self.fixture.save()
        out=self.root.parent/'run'
        vo.run(self.root,out,seed=0)
        rows=[json.loads(line) for line in (out/'estimates.jsonl').read_text(encoding='utf-8').splitlines()]
        self.assertEqual(rows[1]['status'],'missing_input')
        self.assertEqual(rows[2]['status'],'initializing')

    def test_rgbd_is_refused_before_any_depth_file_is_opened(self):
        self.fixture.meta['modality']='rgbd'; self.fixture.meta['depth']=dict(vo.intake.DEPTH)
        self.fixture.save()
        out=self.root.parent/'run'
        with self.assertRaisesRegex(ValueError,'rgb_only_input_required'):
            vo.run(self.root,out)
        self.assertFalse(out.exists())

    def test_existing_or_nested_output_is_refused_without_overwrite(self):
        out=self.root.parent/'run'; out.mkdir(); (out/'keep.txt').write_text('KEEP')
        with self.assertRaises(ValueError): vo.run(self.root,out)
        self.assertEqual((out/'keep.txt').read_text(),'KEEP')
        with self.assertRaises(ValueError): vo.run(self.root,self.root/'nested')

    def test_dotdot_input_alias_cannot_hide_output_inside_source(self):
        alias=self.root/'..'/'input'
        with self.assertRaisesRegex(ValueError,'new_separate_output_required'):
            vo.run(alias,self.root/'nested')
        self.assertFalse((self.root/'nested').exists())

    def test_diagnostic_preserves_exception_before_same_frame_budget_expiry(self):
        self.development_fixture()
        out = self.root.parent / 'run'
        report = out / 'pairs.jsonl'
        clock = 100.

        def fail_after_budget(*args, **kwargs):
            nonlocal clock
            clock = 101.
            raise OSError('synthetic frame conversion error')

        with patch.object(vo.time, 'monotonic', side_effect=lambda: clock), \
             patch.object(vo.cv2, 'cvtColor', side_effect=fail_after_budget):
            run = vo.run(self.root, out, wall_budget_s=.5, diagnostics_path=report)
        rows = [json.loads(line) for line in report.read_bytes().splitlines()]
        self.assertEqual(run['failure_reason'], 'wall_budget_exceeded')
        self.assertEqual(rows[0]['status'], 'not_processed')
        self.assertEqual(rows[0]['first_rejection_stage'], 'sensor_or_geometry_runtime_error')
        self.assertEqual(rows[0]['exception_type'], 'OSError')
        self.assertTrue(all(row['first_rejection_stage'] == 'wall_budget_exceeded' for row in rows[1:]))

    def test_wall_budget_failure_has_every_slot_and_no_fabricated_pose(self):
        out=self.root.parent/'run'
        # A real sub-tick budget need not expire before the first frame on Windows.
        # Advance one coarse tick before replay, then allow repeated clock reads.
        clock=chain([100.],repeat(100.015625))
        with patch.object(vo.time,'monotonic',side_effect=clock):
            run=vo.run(self.root,out,wall_budget_s=.01)
        rows=[json.loads(line) for line in (out/'estimates.jsonl').read_text(encoding='utf-8').splitlines()]
        self.assertEqual(run['status'],'failed')
        self.assertEqual(run['failure_reason'],'wall_budget_exceeded')
        self.assertEqual(len(rows),4)
        self.assertTrue(all(row['status']=='not_processed' and row['Twc'] is None for row in rows))

    def test_metadata_and_frame_bytes_must_match_preflight_fingerprint(self):
        original=vo.intake.inspect
        for changed in ['calibration','timestamps']:
            self.fixture.save()
            invoked=False
            def edit_before_audit(*args,**kwargs):
                nonlocal invoked
                if not invoked:
                    invoked=True
                    if changed=='calibration':
                        p=self.root/'sequence.json'; value=json.loads(p.read_text(encoding='utf-8'))
                        value['calibration']['fx']*=2
                        p.write_text(json.dumps(value),encoding='utf-8')
                    else:
                        p=self.root/'frames.jsonl'
                        rows=[json.loads(line) for line in p.read_text(encoding='utf-8').splitlines()]
                        for row in rows: row['t_sensor_s']+=.001
                        p.write_text(''.join(json.dumps(row)+'\n' for row in rows),encoding='utf-8')
                return original(*args,**kwargs)
            out=self.root.parent/('run-'+changed)
            with self.subTest(changed=changed),patch.object(vo.intake,'inspect',side_effect=edit_before_audit):
                with self.assertRaisesRegex(ValueError,'input_changed_during_preflight'):
                    vo.run(self.root,out)
                self.assertFalse(out.exists())


if __name__=='__main__':
    unittest.main()
