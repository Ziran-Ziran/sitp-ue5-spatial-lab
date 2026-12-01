"""Synthetic image->causal RGB baseline->independent score integration."""
import json
from pathlib import Path
import tempfile
import unittest

import monocular_vo
import slam_evaluation
import synthetic_slam_control as controls


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.base=Path(self.tmp.name)

    def test_textured_control_runs_real_pixels_and_scores_all_slots(self):
        package=self.base/'control'
        controls.make_control(package,kind='textured_motion',frames=24,seed=5)
        run=monocular_vo.run(package/'input',self.base/'run',seed=0)
        report=slam_evaluation.score_run(package/'input',self.base/'run',package/'evaluation')
        self.assertEqual(run['status'],'finished')
        self.assertTrue(report['contract_ready'],report)
        self.assertEqual(report['coverage']['planned'],24)
        self.assertGreater(report['coverage']['tracked'],0)
        self.assertFalse(report['ue_capture_accepted'])
        self.assertFalse(report['method_accepted'])
        self.assertTrue(report['artifacts_unchanged'])

    def test_blank_negative_control_has_zero_tracking_without_losing_denominator(self):
        package=self.base/'blank'
        controls.make_control(package,kind='blank',frames=12,seed=5)
        monocular_vo.run(package/'input',self.base/'run')
        result=slam_evaluation.score_run(package/'input',self.base/'run',package/'evaluation')
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['coverage']['planned'],12)
        self.assertEqual(result['coverage']['tracked'],0)
        self.assertEqual(result['coverage']['lost'],11)
        self.assertIsNone(result['ate_rmse_m'])

    def test_timeout_is_scored_as_unprocessed_not_empty_success(self):
        package=self.base/'timeout'
        controls.make_control(package,kind='blank',frames=12)
        monocular_vo.run(package/'input',self.base/'run',wall_budget_s=1e-12)
        result=slam_evaluation.score_run(package/'input',self.base/'run',package/'evaluation')
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['run_status'],'failed')
        self.assertEqual(result['coverage']['not_processed'],12)
        self.assertEqual(result['coverage']['tracked_fraction'],0)

    def test_drop_control_preserves_slot_and_truth_is_separate(self):
        package=self.base/'dropout'
        controls.make_control(package,kind='dropout',frames=24)
        monocular_vo.run(package/'input',self.base/'run')
        result=slam_evaluation.score_run(package/'input',self.base/'run',package/'evaluation')
        self.assertTrue(result['contract_ready'],result)
        self.assertEqual(result['coverage']['planned'],24)
        self.assertEqual(result['coverage']['dropped'],2)
        self.assertEqual(result['coverage']['missing_input'],2)
        self.assertFalse((package/'input/truth.jsonl').exists())

    def test_pure_rotation_pixels_do_not_fabricate_translation_tracks(self):
        package=self.base/'rotation'
        controls.make_control(package,kind='rotation',frames=24,seed=5)
        monocular_vo.run(package/'input',self.base/'run')
        report=slam_evaluation.score_run(package/'input',self.base/'run',package/'evaluation')
        self.assertTrue(report['contract_ready'],report)
        self.assertEqual(report['coverage']['planned'],24)
        self.assertEqual(report['coverage']['tracked'],0)
        self.assertIsNone(report['ate_rmse_m'])


if __name__=='__main__': unittest.main()
