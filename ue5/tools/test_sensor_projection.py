"""RGB derivation is explicit preprocessing, separate from estimation and truth."""
import hashlib
import json
from pathlib import Path
import unittest

import continuous_slam_input as intake
import sensor_projection as projection
import test_continuous_slam_input as fixtures


class ProjectionTests(unittest.TestCase):
    def setUp(self):
        self.fixture=fixtures.ContinuousInputTests(); self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.source=self.fixture.root; self.fixture.save()

    def test_rgb_projection_copies_identical_rgb_and_clocks_without_truth(self):
        (self.source.parent/'evaluation').mkdir()
        (self.source.parent/'evaluation/truth.jsonl').write_bytes(b'NEVER OPEN')
        original=intake.inspect(self.source)
        target=self.source.parent/'derived'
        result=projection.derive_rgb(self.source,target)
        self.assertEqual(result['source_input_sha256'],original['input_sha256'])
        self.assertEqual(result['source_modality'],'rgbd')
        self.assertEqual(result['derived_modality'],'rgb')
        derived=target/'input'
        self.assertFalse((derived/'depth').exists())
        self.assertTrue(intake.inspect(derived)['contract_ready'])
        for i in range(4):
            name=f'rgb/frame_{i:06}.png'
            self.assertEqual((self.source/name).read_bytes(),(derived/name).read_bytes())
        old=[json.loads(x) for x in (self.source/'frames.jsonl').read_text().splitlines()]
        new=[json.loads(x) for x in (derived/'frames.jsonl').read_text().splitlines()]
        for a,b in zip(old,new):
            for key in a:
                if key not in ('depth_sha256','depth_t_sim_s'): self.assertEqual(a[key],b[key])
            self.assertIsNone(b['depth_sha256']); self.assertIsNone(b['depth_t_sim_s'])
        self.assertEqual(original['input_sha256'],intake.inspect(self.source)['input_sha256'])

    def test_existing_nested_or_invalid_source_never_overwrites(self):
        target=self.source.parent/'derived'; target.mkdir(); marker=target/'keep'; marker.write_text('KEEP')
        with self.assertRaises(ValueError): projection.derive_rgb(self.source,target)
        self.assertEqual(marker.read_text(),'KEEP')
        with self.assertRaises(ValueError): projection.derive_rgb(self.source,self.source/'nested')
        self.fixture.meta['time_source']='nominal_frame_id_over_target_hz'; self.fixture.save()
        with self.assertRaises(ValueError): projection.derive_rgb(self.source,self.source.parent/'other')
        self.assertFalse((self.source.parent/'other').exists())

    def test_dropped_slot_keeps_failed_attempt_and_does_not_gain_an_image(self):
        self.fixture.rows[1].update(status='dropped',failure_reason='readback_failed',
            rgb_sha256=None,depth_sha256=None,rgb_t_sim_s=None,depth_t_sim_s=None)
        for folder in ['rgb','depth']: (self.source/folder/'frame_000001.png').unlink()
        self.fixture.save()
        out=self.source.parent/'derived'; projection.derive_rgb(self.source,out)
        result=intake.inspect(out/'input')
        self.assertEqual(result['frames_dropped'],1)
        self.assertEqual(result['frames_expected'],4)

    def test_dotdot_source_alias_does_not_create_output_inside_source(self):
        alias=self.source/'..'/'input'
        with self.assertRaisesRegex(ValueError,'new_separate_output_required'):
            projection.derive_rgb(alias,self.source/'nested')
        self.assertFalse((self.source/'nested').exists())


if __name__=='__main__': unittest.main()
