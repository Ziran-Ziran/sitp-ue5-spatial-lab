"""Evaluation-only rebinding must prove unchanged RGB, calibration and clocks."""
import hashlib
import json
from pathlib import Path
import unittest

import continuous_slam_input as intake
import sensor_projection
import slam_truth_projection as projection
import test_continuous_slam_input as fixtures


class TruthProjectionTests(unittest.TestCase):
    def setUp(self):
        self.fixture=fixtures.ContinuousInputTests(); self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.source=self.fixture.root; self.fixture.save()
        self.package=self.source.parent/'derived'
        sensor_projection.derive_rgb(self.source,self.package)
        self.truth=self.source.parent/'source-evaluation'; self.truth.mkdir()
        self.meta=dict(schema_version=1,contract='sitp_slam_truth',
            input_sha256=intake.inspect(self.source)['input_sha256'],
            sequence_id=self.fixture.meta['sequence_id'],attempt_id=self.fixture.meta['attempt_id'],
            coordinate_system='cv_right_hand_m',pose_direction='Twc',time_source='sensor_capture_monotonic',
            provenance='synthetic_fixture')
        (self.truth/'evaluation.json').write_text(json.dumps(self.meta),encoding='utf-8')
        self.rows=[]
        for i,row in enumerate(self.fixture.rows):
            self.rows.append(dict(frame_id=i,t_sensor_s=row['t_sensor_s'],
                Twc=[1.,0,0,float(i%2),0,1.,0,float(i//2),0,0,1.,0.,0,0,0,1.]))
        self.bytes=''.join(json.dumps(row)+'\n' for row in self.rows).encode('utf-8')
        (self.truth/'truth.jsonl').write_bytes(self.bytes)

    def test_rebinds_only_identity_hash_and_preserves_truth_bytes(self):
        output=self.source.parent/'new-evaluation'
        result=projection.project_truth(self.source,self.package,self.truth,output)
        self.assertEqual(result['input_sha256'],intake.inspect(self.package/'input')['input_sha256'])
        self.assertNotEqual(result['input_sha256'],self.meta['input_sha256'])
        self.assertEqual((output/'truth.jsonl').read_bytes(),self.bytes)
        self.assertEqual((self.truth/'truth.jsonl').read_bytes(),self.bytes)
        self.assertFalse((self.package/'input/truth.jsonl').exists())

    def test_self_consistent_forged_projection_with_changed_calibration_is_rejected(self):
        p=self.package/'input/sequence.json'; d=json.loads(p.read_text(encoding='utf-8'))
        d['calibration']['fx']*=2; p.write_text(json.dumps(d),encoding='utf-8')
        p=self.package/'provenance.json'; provenance=json.loads(p.read_text(encoding='utf-8'))
        provenance['input_sha256']=intake.inspect(self.package/'input')['input_sha256']
        p.write_text(json.dumps(provenance),encoding='utf-8')
        output=self.source.parent/'new-evaluation'
        with self.assertRaisesRegex(ValueError,'projection_changed_sensor_contract'):
            projection.project_truth(self.source,self.package,self.truth,output)
        self.assertFalse(output.exists())

    def test_wrong_source_identity_or_existing_output_is_refused(self):
        self.meta['input_sha256']='0'*64
        (self.truth/'evaluation.json').write_text(json.dumps(self.meta),encoding='utf-8')
        output=self.source.parent/'new-evaluation'
        with self.assertRaises(ValueError): projection.project_truth(self.source,self.package,self.truth,output)
        self.assertFalse(output.exists())
        output.mkdir(); (output/'keep').write_text('KEEP')
        with self.assertRaises(ValueError): projection.project_truth(self.source,self.package,self.truth,output)
        self.assertEqual((output/'keep').read_text(),'KEEP')

    def test_output_cannot_be_an_input_subdirectory_even_through_dotdot(self):
        output=self.package/'input'/'nested'
        with self.assertRaises(ValueError):
            projection.project_truth(self.source/'..'/'input',self.package,self.truth,output)
        self.assertFalse(output.exists())


if __name__=='__main__': unittest.main()
