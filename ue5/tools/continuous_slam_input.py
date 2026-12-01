"""Read-only, versioned continuous sensor contract. Never scores or runs SLAM."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import stat

import cv2
import numpy as np

from inspect_slam_input import linked


META = {'schema_version','contract','sequence_id','attempt_id','source_kind','time_source',
        'expected_frames','target_hz','producer_commit','scene_sha256','modality','calibration','depth'}
CALIBRATION = {'w','h','fx','fy','cx','cy','distortion','pixel_centers','axes'}
DEPTH = dict(unit='millimetres',meaning='optical_axis',invalid_values=[0,65535],
             maximum_valid_mm=30000,registration='coincident_registered')
ROW = {'frame_id','status','failure_reason','t_sensor_s','t_sim_s','capture_start_monotonic_s',
       'capture_end_monotonic_s','rgb_t_sim_s','depth_t_sim_s','rgb_sha256','depth_sha256'}


def finite(value):
    try:
        return type(value) in (int,float) and math.isfinite(value)
    except OverflowError:
        return False


def exact(value, keys):
    return isinstance(value,dict) and set(value)==set(keys)


def digest(value, size=64):
    return isinstance(value,str) and re.fullmatch('[0-9a-f]{'+str(size)+'}',value) is not None


def identifier(value):
    return isinstance(value,str) and re.fullmatch('[a-zA-Z0-9][a-zA-Z0-9_-]{0,127}',value) is not None


def regular(path, maximum_bytes):
    if linked(path) or not stat.S_ISREG(path.stat().st_mode) or path.stat().st_size>maximum_bytes:
        raise ValueError('unsafe_or_oversized_sensor_file')
    return path.read_bytes()


def parse_json(data):
    # Duplicate keys can otherwise hide privileged fields or conflicting values.
    def unique(pairs):
        result={}
        for k,v in pairs:
            if k in result: raise ValueError('duplicate_json_key')
            result[k]=v
        return result
    def nonfinite(value):
        raise ValueError('nonfinite_json')
    try:
        return json.loads(data,object_pairs_hook=unique,parse_constant=nonfinite)
    except RecursionError as exc:
        raise ValueError('json_nesting_too_deep') from exc


def validate_meta(meta):
    if not exact(meta,META): raise ValueError('invalid_sequence_fields')
    if type(meta['schema_version']) is not int or meta['schema_version']!=1 or meta['contract']!='sitp_continuous_sensor':
        raise ValueError('unsupported_sensor_contract')
    if not all(identifier(meta[k]) for k in ['sequence_id','attempt_id']):
        raise ValueError('invalid_sequence_identity')
    if meta['source_kind'] not in ('ue_continuous','synthetic_fixture') or meta['time_source']!='sensor_capture_monotonic':
        raise ValueError('continuous_observed_clock_required')
    if not digest(meta['producer_commit'],40) or not digest(meta['scene_sha256']):
        raise ValueError('invalid_provenance_hash')
    if type(meta['expected_frames']) is not int or not 3<=meta['expected_frames']<=100000:
        raise ValueError('invalid_expected_frames')
    if not finite(meta['target_hz']) or meta['target_hz']<=0:
        raise ValueError('invalid_target_hz')
    if meta['modality'] not in ('rgb','rgbd'): raise ValueError('unsupported_modality')
    k=meta['calibration']
    if not exact(k,CALIBRATION): raise ValueError('invalid_calibration_fields')
    if (any(type(k[n]) is not int or not 1<=k[n]<=8192 for n in ['w','h'])
        or not all(finite(k[n]) for n in ['fx','fy','cx','cy'])
        or min(k['fx'],k['fy'])<=0 or not 0<=k['cx']<k['w'] or not 0<=k['cy']<k['h']
        or k['distortion']!='none' or k['pixel_centers']!='integer' or k['axes']!='right_down_forward'):
        raise ValueError('invalid_calibration')
    if (meta['modality']=='rgbd' and (not exact(meta['depth'],DEPTH) or meta['depth']!=DEPTH)
        or meta['modality']=='rgb' and meta['depth'] is not None):
        raise ValueError('unsupported_depth_contract')
    if meta['modality']=='rgbd' and (type(meta['depth']['maximum_valid_mm']) is not int
        or not all(type(v) is int for v in meta['depth']['invalid_values'])):
        raise ValueError('unsupported_depth_contract')


def read_design(path):
    """Validate the separate unbound S1 design; never activates an experiment."""
    d=parse_json(regular(Path(path),1024*1024))
    fields={'schema_version','contract','stage','status','runner_implemented','dataset_bound',
            'accepted_sequences','sensor_contract','modality_tracks','capture',
            'planned_sequences','seeds','budget','evaluation'}
    if (not exact(d,fields) or type(d['schema_version']) is not int or d['schema_version']!=1
        or d['contract']!='sitp_slam_design' or d['stage']!='mapping_localization'
        or d['status']!='design' or d['runner_implemented'] is not False
        or d['dataset_bound'] is not False or d['accepted_sequences']!=[]
        or d['sensor_contract']!='sitp_continuous_sensor/v1'
        or d['modality_tracks']!=['rgb','rgbd']):
        raise ValueError('invalid_unbound_slam_design')
    c=d['capture']; b=d['budget']; e=d['evaluation']; sequences=d['planned_sequences']
    if (not exact(c,{'w','h','target_hz','expected_frames'})
        or any(type(c[k]) is not int or c[k]<=0 for k in ['w','h','expected_frames'])
        or c['expected_frames']<3 or max(c['w'],c['h'])>8192 or c['expected_frames']>100000
        or not finite(c['target_hz']) or c['target_hz']<=0
        or not exact(b,{'wall_s','gpu_gib','ram_gib'})
        or not all(finite(v) and v>0 for v in b.values())):
        raise ValueError('invalid_design_budget_or_capture')
    if (not isinstance(sequences,list) or not sequences
        or any(not exact(s,{'sequence_id','split','scene_id'}) or
            not identifier(s['sequence_id']) or not identifier(s['scene_id']) or
            s['split'] not in ('development','test') for s in sequences)
        or len({s['sequence_id'] for s in sequences})!=len(sequences)
        or {s['split'] for s in sequences}!={'development','test'}):
        raise ValueError('invalid_design_sequence_split')
    seeds=d['seeds']
    if (not isinstance(seeds,list) or not seeds or any(type(v) is not int or v<0 for v in seeds)
        or len(set(seeds))!=len(seeds)):
        raise ValueError('invalid_design_seeds')
    if (not exact(e,{'rgb_alignment','rgbd_alignment','association_tolerance_s','rpe_interval_s',
                      'geometry_thresholds_m','failure_denominator','truth_access'})
        or e['rgb_alignment']!='Sim3_per_continuous_map' or e['rgbd_alignment']!='SE3_per_continuous_map'
        or e['failure_denominator']!='all_scheduled_runs_and_slots'
        or e['truth_access']!='evaluation_process_only'
        or not all(finite(e[k]) and e[k]>0 for k in ['association_tolerance_s','rpe_interval_s'])
        or not isinstance(e['geometry_thresholds_m'],list) or not e['geometry_thresholds_m']
        or not all(finite(v) and v>0 for v in e['geometry_thresholds_m'])):
        raise ValueError('invalid_design_evaluation_boundary')
    return d


def inspect(root, design_path=None):
    """Validate every delivered sensor image; source declarations are not UE acceptance."""
    result=dict(contract='sitp_continuous_sensor',schema_version=1,contract_ready=False,
        ue_capture_accepted=False,inspection_complete=False,ground_truth_usage='none',errors=[],warnings=[],
        frames_expected=0,frames_delivered=0,frames_dropped=0,images_decoded=0)
    errors=result['errors']
    try:
        root=Path(root).absolute()
        if linked(root) or not root.is_dir(): raise ValueError('unsafe_sensor_path')
        meta_bytes=regular(root/'sequence.json',1024*1024)
        meta=parse_json(meta_bytes); validate_meta(meta)
        result.update(frames_expected=meta['expected_frames'],source_kind=meta['source_kind'],
                      modality=meta['modality'],sequence_id=meta['sequence_id'],attempt_id=meta['attempt_id'])
        if design_path is not None:
            d=read_design(design_path); c=d['capture']
            if (meta['sequence_id'] not in {s['sequence_id'] for s in d['planned_sequences']}
                or any(meta['calibration'][k]!=c[k] for k in ['w','h'])
                or any(meta[k]!=c[k] for k in ['target_hz','expected_frames'])):
                raise ValueError('sensor_design_mismatch')
        rgbd=meta['modality']=='rgbd'
        expected={'sequence.json','frames.jsonl','rgb'} | ({'depth'} if rgbd else set())
        if {p.name for p in root.iterdir()}!=expected: raise ValueError('unexpected_sensor_entries')
        for folder in ['rgb']+(['depth'] if rgbd else []):
            if linked(root/folder) or not (root/folder).is_dir(): raise ValueError('unsafe_sensor_path')
        stream=regular(root/'frames.jsonl',64*1024*1024)
        rows=[parse_json(line) for line in stream.decode('utf-8').splitlines() if line.strip()]
        if len(rows)!=meta['expected_frames']: raise ValueError('scheduled_slot_count_mismatch')
        image_names=set(); sensor_times=[]; sim_times=[]; previous_end=None
        channel_times={}
        image_hashes=[]; depth_fractions=[]
        # Length-prefixed records bind logical file names as well as bytes.
        fingerprint=hashlib.sha256()
        def bind(name,data):
            for value in [name.encode('utf-8'),data]:
                fingerprint.update(len(value).to_bytes(8,'big')); fingerprint.update(value)
        bind('sequence.json',meta_bytes); bind('frames.jsonl',stream)
        for i,row in enumerate(rows):
            if not exact(row,ROW): raise ValueError('invalid_frame_fields')
            if type(row['frame_id']) is not int or row['frame_id']!=i: raise ValueError('invalid_frame_order')
            if row['status'] not in ('captured','dropped'): raise ValueError('invalid_capture_status')
            for key in ['t_sensor_s','t_sim_s','capture_start_monotonic_s','capture_end_monotonic_s']:
                if not finite(row[key]) or row[key]<0: raise ValueError('invalid_capture_clock')
            t=row['t_sensor_s']; sim=row['t_sim_s']
            start=row['capture_start_monotonic_s']; end=row['capture_end_monotonic_s']
            if (not start<=t<=end or previous_end is not None and start<previous_end
                or sensor_times and t<=sensor_times[-1] or sim_times and sim<=sim_times[-1]):
                raise ValueError('capture_clock_not_monotonic')
            sensor_times.append(t); sim_times.append(sim); previous_end=end
            if row['status']=='dropped':
                if (not isinstance(row['failure_reason'],str) or not row['failure_reason'].strip()
                    or len(row['failure_reason'])>256 or any(row[key] is not None for key in
                        ['rgb_t_sim_s','depth_t_sim_s','rgb_sha256','depth_sha256'])):
                    raise ValueError('invalid_dropped_slot')
                result['frames_dropped']+=1
                continue
            if row['failure_reason'] is not None: raise ValueError('captured_slot_has_failure')
            for clock in ['rgb_t_sim_s']+(['depth_t_sim_s'] if rgbd else []):
                if not finite(row[clock]) or row[clock]<0 or abs(row[clock]-sim)>.005+1e-12:
                    raise ValueError('sensor_sync_exceeds_5ms')
                if clock in channel_times and row[clock]<=channel_times[clock]:
                    raise ValueError('sensor_sim_clock_not_monotonic')
                channel_times[clock]=row[clock]
            if rgbd and abs(row['rgb_t_sim_s']-row['depth_t_sim_s'])>.005+1e-12:
                raise ValueError('sensor_sync_exceeds_5ms')
            if not rgbd and (row['depth_sha256'] is not None or row['depth_t_sim_s'] is not None):
                raise ValueError('depth_in_rgb_condition')
            name=f'frame_{i:06}.png'; image_names.add(name)
            for folder in ['rgb']+(['depth'] if rgbd else []):
                claimed=row[folder+'_sha256']
                if not digest(claimed): raise ValueError('invalid_image_hash')
                data=regular(root/folder/name,32*1024*1024)
                if hashlib.sha256(data).hexdigest()!=claimed: raise ValueError('image_hash_mismatch')
                if not data.startswith(b'\x89PNG\r\n\x1a\n'): raise ValueError('png_encoding_required')
                bind(folder+'/'+name,data)
                image=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_UNCHANGED)
                if image is None: raise ValueError('unreadable_sensor_image')
                k=meta['calibration']; shape=(k['h'],k['w'])
                if folder=='rgb':
                    if image.dtype!=np.uint8 or image.shape!=shape+(3,): raise ValueError('invalid_rgb_format')
                    image_hashes.append(hashlib.sha256(image.tobytes()).digest())
                else:
                    if image.dtype!=np.uint16 or image.shape!=shape: raise ValueError('invalid_depth_format')
                    valid=(image!=0)&(image!=65535)
                    if np.any(image[valid]>30000): raise ValueError('depth_out_of_range')
                    depth_fractions.append(float(valid.mean()))
                result['images_decoded']+=1
            result['frames_delivered']+=1
        for folder in ['rgb']+(['depth'] if rgbd else []):
            if {p.name for p in (root/folder).iterdir()}!=image_names: raise ValueError('image_set_mismatch')
        if result['frames_delivered']<3: raise ValueError('insufficient_delivered_frames')
        intervals=np.diff(sensor_times)
        result.update(input_sha256=fingerprint.hexdigest(),
            sensor_interval_s_min=float(intervals.min()),sensor_interval_s_max=float(intervals.max()),
            repeated_rgb_frames=len(image_hashes)-len(set(image_hashes)),
            depth_valid_fraction_min=min(depth_fractions) if depth_fractions else None)
        if result['frames_dropped']: result['warnings'].append('dropped_slots_preserved')
        if result['repeated_rgb_frames']: result['warnings'].append('repeated_images_not_independent_samples')
        if meta['source_kind']=='synthetic_fixture': result['warnings'].append('synthetic_fixture_not_ue_capture')
        result['contract_ready']=result['inspection_complete']=True
    except (OSError,ValueError,TypeError,KeyError,OverflowError,cv2.error) as exc:
        # Only bounded, fixed codes are returned; never echo sensor metadata or paths.
        code=str(exc) if isinstance(exc,ValueError) and re.fullmatch('[a-z0-9_]+',str(exc)) else 'invalid_or_missing_sensor_data'
        errors.append(code)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path,nargs='?')
    parser.add_argument('--design',type=Path)
    args=parser.parse_args()
    if args.input is None:
        if args.design is None: parser.error('provide an input root or --design')
        try:
            design=read_design(args.design)
            result=dict(design_valid=True,dataset_bound=False,runner_implemented=False,
                        planned_sequences=len(design['planned_sequences']))
        except (OSError,ValueError,TypeError,KeyError):
            result=dict(design_valid=False,errors=['invalid_slam_design'])
        print(json.dumps(result,indent=2))
        return 0 if result['design_valid'] else 2
    result=inspect(args.input,args.design)
    print(json.dumps(result,ensure_ascii=False,allow_nan=False,indent=2))
    return 0 if result['contract_ready'] else 2


if __name__=='__main__':
    raise SystemExit(main())
