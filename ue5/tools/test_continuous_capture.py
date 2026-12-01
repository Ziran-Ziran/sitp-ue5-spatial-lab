"""CPU-only producer/finalizer controls. Never invokes UE."""
import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import continuous_capture as capture
import continuous_slam_input as intake
import test_continuous_slam_input as fixtures


class CaptureTests(unittest.TestCase):
    def setUp(self):
        fixture=fixtures.ContinuousInputTests(); fixture.setUp(); self.addCleanup(fixture.doCleanups)
        fixture.save(); self.fixture=fixture; self.root=fixture.root
        self.raw=self.root.parent/'evaluation-raw'; self.raw.mkdir()
        self.output=self.root.parent/'evaluation'
        meta=fixture.meta
        self.rawmeta=dict(schema_version=1,contract='sitp_capture_raw',complete=True,
            sequence_id=meta['sequence_id'],attempt_id=meta['attempt_id'],
            producer_commit=meta['producer_commit'],scene_sha256=meta['scene_sha256'],
            provenance='synthetic_fixture',expected_frames=4,
            sequence_sha256=self.sha(self.root/'sequence.json'),
            frames_sha256=self.sha(self.root/'frames.jsonl'))
        self.rows=[dict(frame_id=i,t_sensor_s=r['t_sensor_s'],
            ue_rotation=[1,0,0,0,1,0,0,0,1],ue_translation_cm=[100*i,200*i,300*i])
            for i,r in enumerate(fixture.rows)]
        self.save()

    @staticmethod
    def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()

    def save(self):
        (self.raw/'capture.json').write_text(json.dumps(self.rawmeta),encoding='utf-8')
        (self.raw/'truth.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in self.rows),encoding='utf-8')

    def test_finalizer_binds_actual_input_and_converts_camera_basis(self):
        before={p:self.sha(p) for p in self.root.rglob('*') if p.is_file()}
        capture.finalize(self.root,self.raw,self.output)
        meta=json.loads((self.output/'evaluation.json').read_text())
        self.assertEqual(meta['input_sha256'],intake.inspect(self.root)['input_sha256'])
        truth=[json.loads(r) for r in (self.output/'truth.jsonl').read_text().splitlines()]
        pose=np.array(truth[1]['Twc']).reshape(4,4)
        np.testing.assert_allclose(pose[:3,:3],np.eye(3))
        np.testing.assert_allclose(pose[:3,3],[2,-3,1])
        self.assertEqual(before,{p:self.sha(p) for p in before})

    def test_incomplete_identity_hash_and_pose_rejected_without_output(self):
        for mutation in ['complete','identity','hash','pose','time','count']:
            with self.subTest(mutation=mutation):
                m=copy.deepcopy(self.rawmeta); rows=copy.deepcopy(self.rows)
                if mutation=='complete': m['complete']=False
                if mutation=='identity': m['attempt_id']='wrong'
                if mutation=='hash': m['frames_sha256']='0'*64
                if mutation=='pose': rows[0]['ue_rotation'][0]=2
                if mutation=='time': rows[0]['t_sensor_s']+=.001
                if mutation=='count': rows.pop()
                (self.raw/'capture.json').write_text(json.dumps(m))
                (self.raw/'truth.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
                with self.assertRaises(ValueError): capture.finalize(self.root,self.raw,self.output)
                self.assertFalse(self.output.exists())

    def test_incomplete_sensor_prefix_refused(self):
        p=self.root/'frames.jsonl'; p.write_text(p.read_text().splitlines()[0]+'\n')
        with self.assertRaises(ValueError): capture.finalize(self.root,self.raw,self.output)

    def test_no_overwrite_or_input_nested_output(self):
        self.output.mkdir(); (self.output/'keep').write_text('keep')
        with self.assertRaises((ValueError,FileExistsError)):
            capture.finalize(self.root,self.raw,self.output)
        self.assertEqual((self.output/'keep').read_text(),'keep')
        with self.assertRaises(ValueError): capture.finalize(self.root,self.raw,self.root/'evaluation')

    def test_raw_rotation_axes_are_conjugated(self):
        r=[0,-1,0,1,0,0,0,0,1]
        pose=np.array(capture.ue_camera_to_cv(r,[0,0,0])).reshape(4,4)
        b=np.array([[0,1,0],[0,0,-1],[1,0,0]])
        np.testing.assert_allclose(pose[:3,:3],b@np.array(r).reshape(3,3)@b.T)

    def test_depth_quantization_and_png(self):
        cm=np.array([[0,-1,np.nan,np.inf,3000.01,3000,1.25,6553.5]])
        depth=capture.depth_mm(cm)
        np.testing.assert_array_equal(depth,[[0,0,0,0,0,30000,13,0]])
        ok,png=cv2.imencode('.png',depth); self.assertTrue(ok)
        np.testing.assert_array_equal(cv2.imdecode(png,cv2.IMREAD_UNCHANGED),depth)

    def test_junction_raw_or_output_parent_rejected(self):
        if os.name!='nt': self.skipTest('Windows junction control')
        link=self.root.parent/'raw-junction'
        result=subprocess.run(['cmd','/c','mklink','/J',str(link),str(self.raw)],
            capture_output=True)
        if result.returncode: self.skipTest('junction creation unavailable')
        self.addCleanup(lambda: os.rmdir(link) if link.exists() else None)
        with self.assertRaises(ValueError): capture.finalize(self.root,link,self.output)
        with self.assertRaises(ValueError): capture.finalize(self.root,self.raw,link/'evaluation')

    def test_changed_png_refused_and_existing_evaluation_untouched(self):
        p=self.root/'depth/frame_000000.png'; original=p.read_bytes()
        p.write_bytes(original+b'changed')
        with self.assertRaises(ValueError): capture.finalize(self.root,self.raw,self.output)
        self.assertFalse(self.output.exists())

    def test_dropped_attempt_has_raw_pose_and_stays_in_finalized_denominator(self):
        row=self.fixture.rows[1]
        row.update(status='dropped',failure_reason='readback_failed',rgb_sha256=None,
            depth_sha256=None,rgb_t_sim_s=None,depth_t_sim_s=None)
        for folder in ['rgb','depth']: (self.root/folder/'frame_000001.png').unlink()
        self.fixture.save(); self.rawmeta['frames_sha256']=self.sha(self.root/'frames.jsonl'); self.save()
        capture.finalize(self.root,self.raw,self.output)
        self.assertEqual(len((self.output/'truth.jsonl').read_text().splitlines()),4)

    def test_dotdot_cannot_hide_output_inside_sensor_or_raw(self):
        hop=self.root.parent/'hop'; hop.mkdir()
        for destination in [hop/'..'/'input'/'evaluation',hop/'..'/'evaluation-raw'/'evaluation']:
            with self.subTest(destination=destination):
                with self.assertRaises(ValueError): capture.finalize(self.root,self.raw,destination)
                self.assertFalse(destination.exists())

    def test_raw_changes_while_finalizing_are_rejected_before_output(self):
        for filename in ['capture.json','truth.jsonl']:
            with self.subTest(filename=filename):
                self.save(); original_inspect=intake.inspect; calls=0
                def inspect_then_change(root):
                    nonlocal calls
                    calls+=1
                    if calls==2:
                        path=self.raw/filename; path.write_bytes(path.read_bytes()+b' ')
                    return original_inspect(root)
                with patch.object(intake,'inspect',side_effect=inspect_then_change):
                    with self.assertRaises(ValueError): capture.finalize(self.root,self.raw,self.output)
                self.assertFalse(self.output.exists())


if __name__=='__main__': unittest.main()
