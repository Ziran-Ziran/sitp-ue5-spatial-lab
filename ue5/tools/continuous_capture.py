"""Finalize explicitly supplied, frozen continuous capture into NEW evaluation data.

This CPU utility never starts UE and never writes to sensor input or raw truth.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

import continuous_slam_input as intake
from inspect_slam_input import linked


def require(condition, code):
    if not condition: raise ValueError(code)


def depth_mm(centimetres):
    values=np.asarray(centimetres,dtype=float)
    valid=np.isfinite(values)&(values>0)&(values<=3000)
    output=np.zeros(values.shape,np.uint16)
    output[valid]=np.floor(values[valid]*10+.5).astype(np.uint16)
    return output


def ue_camera_to_cv(rotation, translation_cm):
    require(isinstance(rotation,list) and len(rotation)==9
            and isinstance(translation_cm,list) and len(translation_cm)==3
            and all(intake.finite(x) for x in rotation+translation_cm),'invalid_raw_pose')
    r=np.array(rotation,dtype=float).reshape(3,3)
    require(np.allclose(r.T@r,np.eye(3),rtol=0,atol=1e-6)
            and abs(np.linalg.det(r)-1)<1e-6,'invalid_raw_rotation')
    b=np.array([[0,1,0],[0,0,-1],[1,0,0]],dtype=float)
    pose=np.eye(4); pose[:3,:3]=b@r@b.T
    pose[:3,3]=b@np.array(translation_cm,dtype=float)/100
    return pose.reshape(-1).tolist()


def safe_new_root(path):
    path=Path(path).absolute()
    require(not linked(path) and not path.exists(),'output_must_be_new')
    require(path.parent.is_dir() and not linked(path.parent),'unsafe_output_parent')
    return path.resolve(strict=False)


def finalize(sensor_root, raw_root, evaluation_root):
    sensor=Path(sensor_root).absolute(); raw=Path(raw_root).absolute()
    # Check original paths first: resolving before link checks would hide junctions.
    require(not linked(sensor) and not linked(raw),'unsafe_capture_root')
    output=safe_new_root(evaluation_root)
    sensor=sensor.resolve(strict=True); raw=raw.resolve(strict=True)
    for a,b in [(sensor,raw),(sensor,output),(raw,output)]:
        require(a!=b and a not in b.parents and b not in a.parents,'roots_must_be_disjoint')
    require(raw.is_dir() and not linked(raw),'unsafe_raw_root')
    require({p.name for p in raw.iterdir()}=={'capture.json','truth.jsonl'},'incomplete_raw_capture')
    audit=intake.inspect(sensor)
    require(audit['contract_ready'],'incomplete_or_invalid_sensor_capture')
    sequence_bytes=intake.regular(sensor/'sequence.json',1024*1024)
    frames_bytes=intake.regular(sensor/'frames.jsonl',64*1024*1024)
    sequence=intake.parse_json(sequence_bytes)
    frames=[intake.parse_json(x) for x in frames_bytes.splitlines() if x.strip()]
    raw_meta_bytes=intake.regular(raw/'capture.json',1024*1024)
    raw_truth_bytes=intake.regular(raw/'truth.jsonl',128*1024*1024)
    raw_snapshot={name:hashlib.sha256(data).digest() for name,data in
                  [('capture.json',raw_meta_bytes),('truth.jsonl',raw_truth_bytes)]}
    raw_meta=intake.parse_json(raw_meta_bytes)
    keys={'schema_version','contract','complete','sequence_id','attempt_id','producer_commit',
          'scene_sha256','provenance','expected_frames','sequence_sha256','frames_sha256'}
    require(intake.exact(raw_meta,keys) and type(raw_meta['schema_version']) is int
            and raw_meta['schema_version']==1 and raw_meta['contract']=='sitp_capture_raw'
            and raw_meta['complete'] is True,'incomplete_raw_capture')
    require(all(raw_meta[k]==sequence[k] for k in
            ['sequence_id','attempt_id','producer_commit','scene_sha256','expected_frames']),
            'raw_sensor_identity_mismatch')
    require(raw_meta['provenance']==('ue_camera_component' if sequence['source_kind']=='ue_continuous'
            else 'synthetic_fixture'),'raw_provenance_mismatch')
    require(raw_meta['sequence_sha256']==hashlib.sha256(sequence_bytes).hexdigest()
            and raw_meta['frames_sha256']==hashlib.sha256(frames_bytes).hexdigest(),
            'raw_sensor_hash_mismatch')
    raw_rows=[intake.parse_json(x) for x in raw_truth_bytes.splitlines()]
    require(len(raw_rows)==len(frames),'incomplete_raw_truth')
    truths=[]
    for i,(row,frame) in enumerate(zip(raw_rows,frames)):
        require(intake.exact(row,{'frame_id','t_sensor_s','ue_rotation','ue_translation_cm'})
                and type(row['frame_id']) is int and row['frame_id']==i
                and intake.finite(row['t_sensor_s']) and row['t_sensor_s']==frame['t_sensor_s'],
                'raw_truth_slot_mismatch')
        if row['ue_rotation'] is None or row['ue_translation_cm'] is None:
            require(row['ue_rotation'] is None and row['ue_translation_cm'] is None,
                    'invalid_raw_pose')
            pose=None
        else: pose=ue_camera_to_cv(row['ue_rotation'],row['ue_translation_cm'])
        truths.append(dict(frame_id=i,t_sensor_s=row['t_sensor_s'],Twc=pose))
    # Recheck the complete binding immediately before publication. Inputs must be frozen;
    # this is not a sandbox against a concurrent hostile filesystem writer.
    again=intake.inspect(sensor)
    require(again['contract_ready'] and again['input_sha256']==audit['input_sha256'],
            'sensor_changed_during_finalize')
    require({p.name for p in raw.iterdir()}=={'capture.json','truth.jsonl'},'raw_changed_during_finalize')
    for name,limit in [('capture.json',1024*1024),('truth.jsonl',128*1024*1024)]:
        require(hashlib.sha256(intake.regular(raw/name,limit)).digest()==raw_snapshot[name],
                'raw_changed_during_finalize')
    metadata=dict(schema_version=1,contract='sitp_slam_truth',input_sha256=audit['input_sha256'],
        sequence_id=sequence['sequence_id'],attempt_id=sequence['attempt_id'],
        coordinate_system='cv_right_hand_m',pose_direction='Twc',
        time_source='sensor_capture_monotonic',provenance=raw_meta['provenance'])
    output.mkdir(exist_ok=False)
    # Exclusive create; preserve partial output on all failures.
    with (output/'truth.jsonl').open('x',encoding='utf-8',newline='\n') as stream:
        for row in truths: stream.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n')
    with (output/'evaluation.json').open('x',encoding='utf-8',newline='\n') as stream:
        json.dump(metadata,stream,allow_nan=False,indent=2); stream.write('\n')
    return metadata


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',required=True,type=Path)
    parser.add_argument('--raw-truth',required=True,type=Path)
    parser.add_argument('--evaluation',required=True,type=Path)
    args=parser.parse_args()
    try:
        result=finalize(args.input,args.raw_truth,args.evaluation)
        print(json.dumps(dict(finalized=True,input_sha256=result['input_sha256'])))
        return 0
    except (OSError,ValueError,TypeError,KeyError,OverflowError):
        print(json.dumps(dict(finalized=False,error='capture_finalize_rejected')))
        return 2


if __name__=='__main__': raise SystemExit(main())
