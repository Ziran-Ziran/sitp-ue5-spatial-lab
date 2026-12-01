"""Audit frozen S1c sampling using only the sensor root and route protocol."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics

import continuous_slam_input as intake


PROTOCOL_FIELDS = frozenset({
    'schema_version', 'contract', 'scene_id', 'recipe', 'nominal_duration_s',
    'watchdog_s', 'time_variable', 'time_source', 'theta', 'camera', 'capture',
    'seeds', 'routes', 'sampling_quality',
})
PROTOCOL_IDENTITY = dict(
    schema_version=1, contract='sitp_route_protocol', scene_id='control-room-v1',
    recipe='sitp_builtin_primitive_optical_plane/v1', nominal_duration_s=30, watchdog_s=75,
    time_variable='t', time_source='actual_elapsed_simulation_since_capture_start_s',
    theta='2*pi*t/30',
)
ROUTES = (
    ('dev-loop', 'development', '0', '110*sin(theta)', '150+45*cos(theta)', '0'),
    ('test-loop', 'test', '25*sin(theta)', '95*cos(theta)', '150+35*sin(2*theta)', '10*sin(theta)'),
    ('test-no-loop', 'test', '20*sin(pi*t/30)', '-140+10*t', '150+35*sin(pi*t/30)', '0'),
)
CAPTURE = dict(modality='rgbd', w=640, h=480, target_hz=10, expected_frames=300)
CAMERA = dict(pitch_deg=0, roll_deg=0, horizontal_fov_deg=90)
SAMPLING_QUALITY = dict(required_slots=300, no_dropped=True, min_observed_hz=9,
    max_median_interval_s=.115, max_p95_interval_s=.150, max_interval_s=.5)
JSON_LIMIT = 1024 * 1024
STREAM_LIMIT = 64 * 1024 * 1024


def safe_path(path):
    """Reject links on the original path and its ancestors before resolving aliases."""
    path = Path(path).absolute()
    if intake.linked(path):
        raise ValueError('unsafe_linked_path')
    return path.resolve()


def matches_exact(value, reference):
    if not intake.exact(value, reference):
        return False
    for key, expected in reference.items():
        actual = value[key]
        if type(expected) in (int, float):
            if not intake.finite(actual) or actual != expected:
                return False
            if type(expected) is int and type(actual) is not int:
                return False
        elif type(actual) is not type(expected) or actual != expected:
            return False
    return True


def parse_protocol(data):
    protocol = intake.parse_json(data)
    if not intake.exact(protocol, PROTOCOL_FIELDS) or not matches_exact(
            {key: protocol[key] for key in PROTOCOL_IDENTITY}, PROTOCOL_IDENTITY):
        raise ValueError('unsupported_route_protocol_identity')
    if not matches_exact(protocol['capture'], CAPTURE) or not matches_exact(protocol['camera'], CAMERA):
        raise ValueError('invalid_route_protocol_capture')
    if not matches_exact(protocol['sampling_quality'], SAMPLING_QUALITY):
        raise ValueError('invalid_route_sampling_quality_gates')
    seeds = protocol['seeds']
    if not isinstance(seeds, list) or seeds != [0, 1, 2] or any(type(seed) is not int for seed in seeds):
        raise ValueError('invalid_route_protocol_seeds')
    routes = protocol['routes']
    if not isinstance(routes, list) or len(routes) != len(ROUTES):
        raise ValueError('invalid_route_protocol_routes')
    for route, (name, split, x, y, z, yaw) in zip(routes, ROUTES):
        reference = dict(sequence_id=name, split=split, position_cm=dict(x=x, y=y, z=z), yaw_deg=yaw)
        if route != reference:
            raise ValueError('invalid_route_protocol_formula')
    return protocol


def read_protocol(path):
    return parse_protocol(intake.regular(safe_path(path), JSON_LIMIT))


def sensor_documents(sensor):
    return (intake.regular(sensor / 'sequence.json', JSON_LIMIT),
            intake.regular(sensor / 'frames.jsonl', STREAM_LIMIT))


def slot_timing(stream, planned_slots):
    """Count a valid declared prefix even if full sensor validation fails."""
    rows = [intake.parse_json(line) for line in stream.splitlines() if line.strip()]
    if len(rows) > planned_slots:
        raise ValueError('too_many_observed_slots')
    clocks, captured, dropped = [], 0, 0
    for slot, row in enumerate(rows):
        if (not intake.exact(row, intake.ROW) or type(row['frame_id']) is not int
                or row['frame_id'] != slot or row['status'] not in ('captured', 'dropped')):
            raise ValueError('invalid_slot_timing_rows')
        if not intake.finite(row['t_sensor_s']) or row['t_sensor_s'] < 0:
            raise ValueError('invalid_slot_sensor_clock')
        clocks.append(row['t_sensor_s'])
        captured += row['status'] == 'captured'
        dropped += row['status'] == 'dropped'
    intervals = [right - left for left, right in zip(clocks, clocks[1:])]
    if any(not intake.finite(dt) or dt <= 0 for dt in intervals):
        raise ValueError('invalid_slot_sensor_interval')
    return clocks, intervals, captured, dropped


def percentile_95(samples):
    """Use linear interpolation at zero-based rank 0.95 * (n - 1)."""
    ordered = sorted(samples)
    rank = .95 * (len(ordered) - 1)
    low = math.floor(rank)
    return ordered[low] + (ordered[math.ceil(rank)] - ordered[low]) * (rank - low)


def capture_matches(meta, protocol):
    capture = protocol['capture']
    k = meta['calibration']
    if (not isinstance(k, dict)
            or any(k.get(key) != capture[key] for key in ('w', 'h'))
            or any(meta.get(key) != capture[key] for key in ('target_hz', 'expected_frames', 'modality'))):
        return False
    fov = protocol['camera']['horizontal_fov_deg']
    focal = capture['w'] / (2 * math.tan(math.radians(fov) / 2))
    expected = dict(fx=focal, fy=focal, cx=(capture['w'] - 1) / 2, cy=(capture['h'] - 1) / 2)
    return all(intake.finite(k.get(key)) and math.isclose(k[key], value, rel_tol=0, abs_tol=.001)
               for key, value in expected.items())


def audit_capture(sensor, protocol_path):
    protocol_path = safe_path(protocol_path)
    protocol_bytes = intake.regular(protocol_path, JSON_LIMIT)
    protocol = parse_protocol(protocol_bytes)
    sensor = safe_path(sensor)
    gates = protocol['sampling_quality']
    slots = gates['required_slots']
    result = dict(schema_version=1, contract='sitp_route_capture_quality',
        protocol_sha256=hashlib.sha256(protocol_bytes).hexdigest(), scene_id=protocol['scene_id'],
        planned_slots=slots, observed_slots=0, captured_slots=0, dropped_slots=0, missing_slots=slots,
        actual_span_s=None, observed_hz=None, interval_median_s=None, interval_p95_s=None,
        interval_max_s=None, interval_clock='t_sensor_s', interval_scope='all_observed_slots',
        interval_p95_method='linear_interpolation', capture_spec_matches=False,
        ground_truth_usage='none', contract_ready=False, input_unchanged=False,
        protocol_unchanged=False, input_sha256_before=None, input_sha256_after=None,
        sampling_quality_passed=False, calibration_accepted=False, s1_accepted=False, errors=[])
    try:
        before = sensor_documents(sensor)
    except (OSError, ValueError):
        before = None
    audit = intake.inspect(sensor)
    result['contract_ready'] = audit['contract_ready']
    result['errors'].extend(audit['errors'])
    route_matches = False
    timing_valid = False
    if before is not None:
        try:
            meta = intake.parse_json(before[0])
            intake.validate_meta(meta)
            for key in ('sequence_id', 'attempt_id', 'source_kind', 'producer_commit', 'scene_sha256'):
                result[key] = meta[key]
            route_matches = any(route['sequence_id'] == meta['sequence_id'] for route in protocol['routes'])
            result['capture_spec_matches'] = capture_matches(meta, protocol)
            clocks, intervals, captured, dropped = slot_timing(before[1], slots)
            timing_valid = True
            result.update(observed_slots=len(clocks), captured_slots=captured, dropped_slots=dropped,
                          missing_slots=slots - len(clocks))
            if intervals:
                span = clocks[-1] - clocks[0]
                rate = len(intervals) / span
                if not intake.finite(rate):
                    raise ValueError('invalid_observed_rate')
                result.update(actual_span_s=span, observed_hz=rate,
                    interval_median_s=statistics.median(intervals),
                    interval_p95_s=percentile_95(intervals), interval_max_s=max(intervals))
        except (TypeError, ValueError, KeyError, OverflowError):
            timing_valid = False
            result['errors'].append('invalid_sampling_metadata_or_clock')
    if audit['contract_ready']:
        result['input_sha256_before'] = audit['input_sha256']
        again = intake.inspect(sensor)
        result['input_sha256_after'] = again.get('input_sha256')
        try:
            result['input_unchanged'] = (again['contract_ready'] and before is not None
                and sensor_documents(sensor) == before
                and result['input_sha256_before'] == result['input_sha256_after'])
        except (OSError, ValueError):
            pass
        if not result['input_unchanged']:
            result['errors'].append('sensor_changed_during_sampling_audit')
    try:
        result['protocol_unchanged'] = intake.regular(protocol_path, JSON_LIMIT) == protocol_bytes
    except (OSError, ValueError):
        pass
    if not result['protocol_unchanged']:
        result['errors'].append('protocol_changed_during_sampling_audit')
    checks = {}
    for name, value, minimum, maximum in (
        ('complete_slots', result['observed_slots'], slots, slots),
        ('dropped_slots', result['dropped_slots'], 0, 0),
        ('observed_hz', result['observed_hz'], gates['min_observed_hz'], None),
        ('median_interval_s', result['interval_median_s'], None, gates['max_median_interval_s']),
        ('p95_interval_s', result['interval_p95_s'], None, gates['max_p95_interval_s']),
        ('max_interval_s', result['interval_max_s'], None, gates['max_interval_s']),
    ):
        checks[name] = dict(actual=value, minimum=minimum, maximum=maximum,
            passed=timing_valid and value is not None and (minimum is None or value >= minimum)
                   and (maximum is None or value <= maximum))
    checks.update(route_identity=dict(passed=route_matches, actual=result.get('sequence_id')),
                  capture_spec=dict(passed=result['capture_spec_matches']),
                  sensor_contract=dict(passed=result['contract_ready']),
                  input_unchanged=dict(passed=result['input_unchanged']),
                  protocol_unchanged=dict(passed=result['protocol_unchanged']))
    result['checks'] = checks
    result['sampling_quality_passed'] = all(check['passed'] for check in checks.values())
    return result


def audit_to_report(sensor, protocol, report):
    def report_path():
        path = safe_path(report)
        source = safe_path(sensor)
        if path.exists() or not path.parent.is_dir() or path.is_relative_to(source) or path == safe_path(protocol):
            raise ValueError('new_separate_sampling_report_required')
        return path
    output = report_path()
    result = audit_capture(sensor, protocol)
    if report_path() != output:
        raise ValueError('sampling_report_path_changed')
    with output.open('x', encoding='utf-8', newline='\n') as handle:
        handle.write(json.dumps(result, indent=2, allow_nan=False) + '\n')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--report', type=Path)
    args = parser.parse_args(argv)
    try:
        result = (audit_to_report(args.input, args.protocol, args.report) if args.report is not None
                  else audit_capture(args.input, args.protocol))
    except (OSError, ValueError, TypeError, KeyError):
        result = dict(sampling_quality_passed=False, errors=['invalid_sampling_audit_arguments'])
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result['sampling_quality_passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
