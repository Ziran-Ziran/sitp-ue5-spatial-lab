"""Synthetic route timing and sensor integrity checks."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import cv2
import numpy as np

import continuous_slam_input as intake

PROTOCOL = Path(__file__).resolve().parents[2] / 'experiments/slam/s1-route-protocol-v1.json'


class RouteCaptureQualityTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.sensor = self.root / 'input'
        self.sensor.mkdir()
        images = {}
        for channel, pixels in [('rgb', np.zeros((480, 640, 3), np.uint8)),
                                ('depth', np.full((480, 640), 2000, np.uint16))]:
            directory = self.sensor / channel
            directory.mkdir()
            encoded, image = cv2.imencode('.png', pixels)
            self.assertTrue(encoded)
            packet = image.tobytes()
            images[channel] = hashlib.sha256(packet).hexdigest()
            for slot in range(300):
                (directory / f'frame_{slot:06}.png').write_bytes(packet)
        self.sequence = dict(schema_version=1, contract='sitp_continuous_sensor',
            sequence_id='test-loop', attempt_id='attempt-1', source_kind='synthetic_fixture',
            time_source='sensor_capture_monotonic', expected_frames=300, target_hz=10.,
            producer_commit='a'*40, scene_sha256='b'*64, modality='rgbd',
            calibration=dict(w=640, h=480, fx=320., fy=320., cx=319.5, cy=239.5,
                distortion='none', pixel_centers='integer', axes='right_down_forward'),
            depth=intake.DEPTH)
        self.rows = []
        for slot in range(300):
            sim = slot / 10
            clock = 100 + sim
            self.rows.append(dict(frame_id=slot, status='captured', failure_reason=None,
                t_sensor_s=clock, t_sim_s=sim, capture_start_monotonic_s=clock,
                capture_end_monotonic_s=clock, rgb_t_sim_s=sim, depth_t_sim_s=sim,
                rgb_sha256=images['rgb'], depth_sha256=images['depth']))

    def save(self):
        (self.sensor / 'sequence.json').write_text(json.dumps(self.sequence), encoding='utf-8')
        (self.sensor / 'frames.jsonl').write_text(
            ''.join(json.dumps(row) + '\n' for row in self.rows), encoding='utf-8')

    def audit(self):
        import route_capture_quality as quality
        self.save()
        return quality.audit_capture(self.sensor, PROTOCOL)

    def test_complete_input_uses_observed_rate_and_all_slots(self):
        truth = self.root / 'evaluation-raw'
        truth.mkdir()
        (truth / 'truth.jsonl').write_text('not valid JSON')
        result = self.audit()
        self.assertTrue(result['contract_ready'], result)
        self.assertTrue(result['sampling_quality_passed'], result)
        self.assertEqual(result['planned_slots'], 300)
        self.assertAlmostEqual(result['observed_hz'], 10.)
        self.assertAlmostEqual(result['interval_p95_s'], .1)
        self.assertTrue(result['input_unchanged'])
        self.assertEqual(result['input_sha256_before'], result['input_sha256_after'])
        self.assertFalse(result['calibration_accepted'])

    def test_dropped_slot_is_a_sampling_failure_with_valid_contract(self):
        self.rows[12].update(status='dropped', failure_reason='readback_failed',
            rgb_sha256=None, depth_sha256=None, rgb_t_sim_s=None, depth_t_sim_s=None)
        for name in ('rgb', 'depth'):
            (self.sensor / name / 'frame_000012.png').unlink()
        result = self.audit()
        self.assertTrue(result['contract_ready'], result)
        self.assertFalse(result['sampling_quality_passed'])
        self.assertEqual(result['dropped_slots'], 1)
        self.assertEqual(result['captured_slots'], 299)
        self.assertFalse(result['checks']['dropped_slots']['passed'])

    def test_incomplete_stream_retains_planned_denominator_and_prefix(self):
        self.rows = self.rows[:47]
        result = self.audit()
        self.assertFalse(result['contract_ready'])
        self.assertFalse(result['sampling_quality_passed'])
        self.assertEqual((result['planned_slots'], result['observed_slots'], result['missing_slots']),
                         (300, 47, 253))

    def test_dead_interval_and_unrecognized_route_fail_separately(self):
        self.sequence['sequence_id'] = 'unregistered'
        for row in self.rows[25:]:
            for name in ('t_sensor_s', 'capture_start_monotonic_s', 'capture_end_monotonic_s'):
                row[name] += .6
        result = self.audit()
        self.assertTrue(result['contract_ready'])
        self.assertFalse(result['checks']['route_identity']['passed'])
        self.assertFalse(result['checks']['max_interval_s']['passed'])
        self.assertTrue(result['checks']['observed_hz']['passed'])
        self.assertFalse(result['sampling_quality_passed'])

    def test_contract_reaudit_detects_image_change(self):
        import route_capture_quality as quality
        self.save()
        original = intake.inspect
        def inspect_and_mutate(root):
            result = original(root)
            (self.sensor / 'rgb/frame_000000.png').write_bytes(b'invalid image')
            return result
        with mock.patch.object(intake, 'inspect', side_effect=inspect_and_mutate):
            result = quality.audit_capture(self.sensor, PROTOCOL)
        self.assertFalse(result['input_unchanged'])
        self.assertFalse(result['sampling_quality_passed'])

    def test_protocol_rejects_booleans_and_modified_formula(self):
        import route_capture_quality as quality
        p = self.root / 'protocol.json'
        for mutate in [lambda d: d.update(schema_version=True),
                       lambda d: d['sampling_quality'].update(no_dropped=False),
                       lambda d: d['routes'][0]['position_cm'].update(x='1')]:
            with self.subTest(mutate=mutate):
                protocol = json.loads(PROTOCOL.read_bytes())
                mutate(protocol)
                p.write_text(json.dumps(protocol), encoding='utf-8')
                with self.assertRaises(ValueError):
                    quality.read_protocol(p)

    def test_report_cannot_overwrite_or_nest_in_input(self):
        import route_capture_quality as quality
        self.save()
        for report in [self.sensor / '..' / 'input' / 'report.json',
                       self.sensor / 'sequence.json']:
            with self.subTest(report=report), self.assertRaises(ValueError):
                quality.audit_to_report(self.sensor, PROTOCOL, report)
        self.assertFalse((self.sensor / 'report.json').exists())
