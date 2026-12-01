"""Run-level failure accounting across fixed CPU replay seeds."""
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import offline_slam_suite as suite
import synthetic_slam_control as controls


class SuiteTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.base=Path(self.tmp.name)
        self.source=self.base/'control'
        controls.make_control(self.source,kind='blank',frames=12)

    def test_runs_all_fixed_seeds_in_separate_estimator_processes(self):
        output=self.base/'suite'
        result=suite.run_suite(self.source/'input',self.source/'evaluation',output,seeds=[0,1])
        self.assertTrue(result['suite_complete'])
        self.assertEqual(result['runs_planned'],2)
        self.assertEqual(result['runs_failed'],0)
        self.assertEqual(result['planned_slots_total'],24)
        self.assertEqual(result['tracked_frames_total'],0)
        self.assertEqual(result['runs_without_ate'],2)
        self.assertIsNone(result['conditional_ate_rmse_m'])
        self.assertEqual([r['seed'] for r in result['runs']],[0,1])
        self.assertTrue((output/'seed-0/run/estimates.jsonl').is_file())
        self.assertTrue((output/'seed-1/score.json').is_file())

    def test_missing_truth_does_not_remove_runs_from_denominator(self):
        result=suite.run_suite(self.source/'input',self.base/'missing-evaluation',self.base/'suite',seeds=[0,1])
        self.assertFalse(result['suite_complete'])
        self.assertEqual(result['runs_planned'],2)
        self.assertEqual(result['runs_failed'],2)
        self.assertEqual(result['planned_slots_total'],24)
        self.assertEqual(result['runs_without_ate'],2)

    def test_subprocess_deadline_keeps_each_timeout_and_does_not_open_truth_in_estimator(self):
        def timeout(command,**kwargs):
            self.assertNotIn(str(self.source/'evaluation'),command)
            raise subprocess.TimeoutExpired(command,1)
        with patch.object(suite.subprocess,'run',side_effect=timeout):
            result=suite.run_suite(self.source/'input',self.source/'evaluation',self.base/'suite',seeds=[0,1])
        self.assertEqual(result['runs_failed'],2)
        self.assertTrue(all(r['status']=='process_timeout' for r in result['runs']))
        self.assertEqual(result['planned_slots_total'],24)

    def test_duplicate_seeds_existing_or_nested_output_are_rejected(self):
        output=self.base/'suite'
        with self.assertRaises(ValueError):
            suite.run_suite(self.source/'input',self.source/'evaluation',output,seeds=[0,0])
        self.assertFalse(output.exists())
        output.mkdir(); (output/'keep').write_text('KEEP')
        with self.assertRaises(ValueError):
            suite.run_suite(self.source/'input',self.source/'evaluation',output)
        self.assertEqual((output/'keep').read_text(),'KEEP')
        with self.assertRaises(ValueError):
            suite.run_suite(self.source/'input'/'..'/'input',self.source/'evaluation',self.source/'input/nested')
        self.assertFalse((self.source/'input/nested').exists())

    def test_truth_change_between_seeds_cannot_mix_into_complete_suite(self):
        original=suite.subprocess.run
        calls=0
        def mutate_between_runs(command,**kwargs):
            nonlocal calls
            calls+=1
            if calls==2:
                p=self.source/'evaluation/truth.jsonl'
                rows=[json.loads(line) for line in p.read_text(encoding='utf-8').splitlines()]
                for row in rows: row['Twc'][3]*=2
                p.write_text(''.join(json.dumps(row)+'\n' for row in rows),encoding='utf-8')
            return original(command,**kwargs)
        with patch.object(suite.subprocess,'run',side_effect=mutate_between_runs):
            result=suite.run_suite(self.source/'input',self.source/'evaluation',self.base/'suite',seeds=[0,1])
        self.assertFalse(result['suite_complete'])
        self.assertEqual(result['runs_failed'],1)
        self.assertEqual(result['runs'][1]['status'],'evaluation_changed')
        self.assertEqual(result['runs_planned'],2)
        self.assertEqual(result['planned_slots_total'],24)


if __name__=='__main__': unittest.main()
