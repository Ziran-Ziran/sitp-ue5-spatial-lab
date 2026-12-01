"""Evaluation-only optical depth evidence for the explicitly identified builtin cube recipe.

Independent engine camera truth is privileged evaluation data, never a VO input.
This CPU utility neither launches UE nor declares calibration/scene acceptance.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re

import cv2
import numpy as np

import continuous_slam_input as intake
from continuous_capture import depth_mm, require, ue_camera_to_cv
from inspect_slam_input import linked

RECIPE='sitp_builtin_primitive_optical_plane/v1'
SOURCE=Path(__file__).resolve().parents[1]/'GSVSLAM/Source/GSVSLAM/ContinuousSlamControlGameMode.cpp'
SOURCE_NAME=SOURCE.name
SOURCE_MAX_BYTES=1024*1024


def load_geometry(path=SOURCE):
    """Recognize this fixed recipe in C++; never eval or execute source expressions."""
    return _parse_geometry(intake.regular(Path(path),SOURCE_MAX_BYTES))


def _parse_geometry(source_bytes):
    source=source_bytes.decode('utf-8')
    calls=re.findall(r'!?Box\(FVector\(([^()]*)\),FVector\(([^()]*)\),([^()]*)\)',source)
    normalized=[tuple(re.sub(r'\s+','',part) for part in call) for call in calls]
    require(normalized==[
        ('201,0,160','.02,16,8','true'),('50,0,-5','14,16,.1','true'),
        ('90+I*13,Y,65+I*17','.22+.04*I,.25,.35+.05*I','I%2==0'),
        ('165,-80,270','.25,.25,.25','false'),('145,95,35','.3,.3,.4','false')],
        'unrecognized_builtin_geometry')
    compact=re.sub(r'\s+','',source)
    require('for(int32I=0;I<7;++I)' in compact
            and 'constdoubleY=I%2==0?(-115-I*9):(115+I*9);' in compact
            and 'SpawnActor<AStaticMeshActor>(Center,FRotator::ZeroRotator)' in compact
            and '/Engine/BasicShapes/Cube.Cube' in source
            and 'Mesh->SetWorldScale3D(Scale)' in compact,'unrecognized_builtin_geometry')
    # Each tuple is the audited expansion of the recognized source, side=100 cm.
    boxes=[dict(center_cm=[201,0,160],scale=[.02,16,8]),
           dict(center_cm=[50,0,-5],scale=[14,16,.1])]
    for i in range(7):
        boxes.append(dict(center_cm=[90+i*13,-115-i*9 if i%2==0 else 115+i*9,65+i*17],
                          scale=[.22+.04*i,.25,.35+.05*i]))
    return boxes+[dict(center_cm=[165,-80,270],scale=[.25,.25,.25]),
                  dict(center_cm=[145,95,35],scale=[.3,.3,.4])]


def ray_box_first_hit(origin, directions, lower, upper):
    """Slab entry/exit parameter t for rays O+t*D; inf means no forward hit."""
    origin=np.asarray(origin,float); directions=np.asarray(directions,float)
    lower=np.asarray(lower,float); upper=np.asarray(upper,float)
    require(origin.shape==(3,) and directions.shape[-1]==3 and lower.shape==upper.shape==(3,)
            and np.all(np.isfinite(origin)) and np.all(np.isfinite(directions))
            and np.all(np.isfinite(lower)) and np.all(np.isfinite(upper))
            and np.all(lower<upper),'invalid_ray_box')
    near=np.full(directions.shape[:-1],-np.inf)
    far=np.full(directions.shape[:-1],np.inf)
    for axis in range(3):
        d=directions[...,axis]; parallel=np.abs(d)<1e-15
        a=np.full(d.shape,-np.inf); b=np.full(d.shape,np.inf)
        np.divide(lower[axis]-origin[axis],d,out=a,where=~parallel)
        np.divide(upper[axis]-origin[axis],d,out=b,where=~parallel)
        near=np.maximum(near,np.minimum(a,b)); far=np.minimum(far,np.maximum(a,b))
        if not lower[axis]<=origin[axis]<=upper[axis]:
            far=np.where(parallel,-np.inf,far)
    hit=np.where(near>0,near,far)
    return np.where((far>=near)&(hit>0)&np.isfinite(hit),hit,np.inf)


def expected_depth_mm(calibration, rotation, translation_cm, boxes):
    """D_UE=(1,(u-cx)/fx,-(v-cy)/fy); parameter t is optical-axis cm."""
    ue_camera_to_cv(rotation,translation_cm)  # Strict SO(3)/finite raw-pose validation.
    k=calibration
    v,u=np.indices((k['h'],k['w']),dtype=float)
    rays=np.stack((np.ones_like(u),(u-k['cx'])/k['fx'],-(v-k['cy'])/k['fy']),axis=-1)
    rays=rays@np.array(rotation).reshape(3,3).T
    first=np.full(u.shape,np.inf)
    for box in boxes:
        center=np.array(box['center_cm']); half=np.array(box['scale'])*50
        first=np.minimum(first,ray_box_first_hit(translation_cm,rays,center-half,center+half))
    return depth_mm(first)


def interior_mask(expected):
    """Conservative 3x3 expected-depth neighborhood; jump <=max(10 mm, 1%).

    Outer image border, invalid expectations and discontinuities are excluded.
    This mask may omit steep smooth surfaces; full-image evidence is always retained.
    """
    d=np.asarray(expected,float); mask=np.zeros(d.shape,bool)
    if min(d.shape)<3: return mask
    neighbors=np.stack([d[y:y+d.shape[0]-2,x:x+d.shape[1]-2] for y in range(3) for x in range(3)])
    minimum=neighbors.min(axis=0); maximum=neighbors.max(axis=0)
    mask[1:-1,1:-1]=(minimum>0)&(maximum<65535)&((maximum-minimum)<=np.maximum(10,.01*d[1:-1,1:-1]))
    return mask


def _statistics(errors, counts):
    values=np.concatenate(errors) if errors else np.array([],float)
    return dict(counts,compared_pixels=len(values),
        mean_absolute_error_mm=float(values.mean()) if len(values) else None,
        median_absolute_error_mm=float(np.median(values)) if len(values) else None,
        p95_absolute_error_mm=float(np.percentile(values,95)) if len(values) else None,
        max_absolute_error_mm=float(values.max()) if len(values) else None,
        within_1mm_pixels=int(np.sum(values<=1)),above_1mm_pixels=int(np.sum(values>1)))


def evaluate(input_root, raw_root, scene_definition, geometry_source=None):
    """Return evidence only; files remain frozen, no acceptance threshold is inferred."""
    explicit_source=geometry_source is not None
    result=dict(contract='sitp_builtin_geometry_evaluation',schema_version=1,contract_ready=False,
        calibration_accepted=False,geometry_provenance_verified=False,artifacts_unchanged=False,
        truth_access='independent_evaluation_only',
        comparison_reference='frozen_builtin_recipe' if explicit_source else 'current_builtin_recipe',
        geometry_source_kind='explicit_frozen_source' if explicit_source else 'current_checkout',
        errors=[],warnings=[],regions={},frames=[])
    try:
        sensor,raw,scene=map(lambda p:Path(p).absolute(),[input_root,raw_root,scene_definition])
        source=Path(geometry_source if explicit_source else SOURCE).absolute()
        require(not any(linked(p) for p in [sensor,raw,scene,source]),'unsafe_geometry_path')
        require(sensor.is_dir() and raw.is_dir(),'missing_geometry_roots')
        a,b=sensor.resolve(),raw.resolve()
        require(not a.is_relative_to(b) and not b.is_relative_to(a),'geometry_roots_must_be_separate')
        require(not any(scene.resolve().is_relative_to(p) for p in [a,b]),'scene_definition_inside_inputs')
        require(source.name==SOURCE_NAME,'invalid_geometry_source_name')
        require(not any(source.resolve().is_relative_to(p) for p in [a,b]),'geometry_source_inside_inputs')
        audit=intake.inspect(sensor)
        require(audit['contract_ready'] and audit['modality']=='rgbd','valid_rgbd_input_required')
        snapshots={}
        def read(path,limit):
            data=intake.regular(path,limit); snapshots[path]=(data,limit); return data
        sequence_bytes=read(sensor/'sequence.json',1024*1024)
        frames_bytes=read(sensor/'frames.jsonl',64*1024*1024)
        raw_meta_bytes=read(raw/'capture.json',1024*1024)
        truth_bytes=read(raw/'truth.jsonl',128*1024*1024)
        scene_bytes=read(scene,1024*1024); source_bytes=read(source,SOURCE_MAX_BYTES)
        sequence=intake.parse_json(sequence_bytes); definition=intake.parse_json(scene_bytes)
        require(sequence['scene_sha256']==hashlib.sha256(scene_bytes).hexdigest(),'scene_definition_hash_mismatch')
        require(isinstance(definition,dict) and definition.get('recipe')==RECIPE,'unsupported_geometry_recipe')
        hashes=definition.get('source_and_direct_assets_sha256')
        require(isinstance(hashes,dict) and all(isinstance(k,str) and intake.digest(v) for k,v in hashes.items()),
                'invalid_scene_source_hashes')
        declared=[v for k,v in hashes.items() if k.replace('\\','/').split('/')[-1]==SOURCE_NAME]
        require(len(declared)==1,'scene_geometry_source_identity_missing')
        source_hash=hashlib.sha256(source_bytes).hexdigest()
        provenance_verified=declared[0]==source_hash
        result.update(geometry_source_sha256=source_hash,declared_geometry_source_sha256=declared[0],
            scene_sha256=sequence['scene_sha256'],recipe=RECIPE,input_sha256=audit['input_sha256'],
            provenance_scope='geometry_recipe_source_only_not_transitive_engine_assets',
            cube_side_cm=100,interior_rule='3x3_valid_expected_depth_range_le_max_10mm_1percent',
            center_region='centered_64x64_pixels_clipped_to_image')
        if not provenance_verified:
            result['warnings'].append('capture_source_differs_from_explicit_frozen_geometry_reference' if explicit_source
                                      else 'capture_source_differs_from_current_geometry_reference')
        result['warnings'].append('comparison_does_not_establish_full_calibration_or_scene_acceptance')
        meta=intake.parse_json(raw_meta_bytes)
        fields={'schema_version','contract','complete','sequence_id','attempt_id','producer_commit',
                'scene_sha256','provenance','expected_frames','sequence_sha256','frames_sha256'}
        require(intake.exact(meta,fields) and type(meta['schema_version']) is int and meta['schema_version']==1
                and meta['contract']=='sitp_capture_raw' and meta['complete'] is True,'incomplete_raw_capture')
        require(all(meta[k]==sequence[k] for k in ['sequence_id','attempt_id','producer_commit','scene_sha256','expected_frames']),
                'raw_sensor_identity_mismatch')
        require(meta['provenance']==('ue_camera_component' if sequence['source_kind']=='ue_continuous' else 'synthetic_fixture'),
                'raw_provenance_mismatch')
        require(meta['sequence_sha256']==hashlib.sha256(sequence_bytes).hexdigest()
                and meta['frames_sha256']==hashlib.sha256(frames_bytes).hexdigest(),'raw_sensor_hash_mismatch')
        frames=[intake.parse_json(x) for x in frames_bytes.splitlines()]
        truths=[intake.parse_json(x) for x in truth_bytes.splitlines()]
        require(len(truths)==len(frames)==sequence['expected_frames'],'raw_truth_slot_count_mismatch')
        boxes=_parse_geometry(source_bytes)
        k=sequence['calibration']; h,w=k['h'],k['w']
        center=np.zeros((h,w),bool)
        center[max(0,(h-64)//2):min(h,(h+64)//2),max(0,(w-64)//2):min(w,(w+64)//2)]=True
        counts={name:dict(scheduled_pixels=0,selected_pixels=0,expected_valid_pixels=0,
            actual_valid_pixels=0,expected_valid_actual_invalid=0,expected_invalid_actual_valid=0)
                for name in ['center_64x64','full','interior','excluded_boundary_or_invalid']}
        errors={name:[] for name in counts}
        for i,(frame,truth) in enumerate(zip(frames,truths)):
            require(intake.exact(truth,{'frame_id','t_sensor_s','ue_rotation','ue_translation_cm'})
                    and type(truth['frame_id']) is int and truth['frame_id']==i
                    and intake.finite(truth['t_sensor_s']) and truth['t_sensor_s']==frame['t_sensor_s'],
                    'raw_truth_slot_mismatch')
            unknown=truth['ue_rotation'] is None or truth['ue_translation_cm'] is None
            if unknown:
                require(truth['ue_rotation'] is None and truth['ue_translation_cm'] is None,'invalid_raw_pose')
            else: ue_camera_to_cv(truth['ue_rotation'],truth['ue_translation_cm'])
            for name in counts: counts[name]['scheduled_pixels']+=int(center.sum()) if name=='center_64x64' else h*w
            if frame['status']=='dropped' or unknown:
                result['frames'].append(dict(frame_id=i,status='dropped' if frame['status']=='dropped' else 'unknown_truth',regions=None))
                continue
            expected=expected_depth_mm(k,truth['ue_rotation'],truth['ue_translation_cm'],boxes)
            image_bytes=read(sensor/'depth'/f'frame_{i:06}.png',32*1024*1024)
            require(hashlib.sha256(image_bytes).hexdigest()==frame['depth_sha256'],'depth_changed_during_evaluation')
            actual=cv2.imdecode(np.frombuffer(image_bytes,np.uint8),cv2.IMREAD_UNCHANGED)
            require(actual is not None and actual.dtype==np.uint16 and actual.shape==(h,w),'invalid_depth_image')
            ev=(expected>0)&(expected!=65535); av=(actual>0)&(actual!=65535)
            absolute=np.abs(expected.astype(float)-actual.astype(float))
            local={}
            interior=interior_mask(expected)
            for name,mask in [('center_64x64',center),('full',np.ones((h,w),bool)),
                              ('interior',interior),('excluded_boundary_or_invalid',~interior)]:
                c=dict(selected_pixels=int(mask.sum()),expected_valid_pixels=int((mask&ev).sum()),
                    actual_valid_pixels=int((mask&av).sum()),expected_valid_actual_invalid=int((mask&ev&~av).sum()),
                    expected_invalid_actual_valid=int((mask&~ev&av).sum()))
                values=absolute[mask&ev&av]
                for key,value in c.items(): counts[name][key]+=value
                errors[name].append(values)
                local[name]=_statistics([values],c)
            result['frames'].append(dict(frame_id=i,status='compared',regions=local))
        result['regions']={name:_statistics(errors[name],counts[name]) for name in counts}
        result['frames_expected']=len(frames)
        result['frames_compared']=sum(f['status']=='compared' for f in result['frames'])
        again=intake.inspect(sensor)
        require(again['contract_ready'] and again['input_sha256']==audit['input_sha256'],'sensor_changed_during_evaluation')
        require(all(intake.regular(p,limit)==data for p,(data,limit) in snapshots.items()),'artifacts_changed_during_evaluation')
        result.update(contract_ready=True,artifacts_unchanged=True,geometry_provenance_verified=provenance_verified,
            frozen_sha256={str(p.relative_to(sensor)) if p.is_relative_to(sensor) else
                           'raw/'+p.name if p.is_relative_to(raw) else p.name:
                           hashlib.sha256(data).hexdigest() for p,(data,_) in snapshots.items()})
    except (OSError,ValueError,TypeError,KeyError,OverflowError,FloatingPointError,cv2.error) as exc:
        code=str(exc) if isinstance(exc,ValueError) and re.fullmatch('[a-z0-9_]+',str(exc)) else 'invalid_geometry_evaluation_data'
        result['errors'].append(code)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path); parser.add_argument('raw_truth',type=Path)
    parser.add_argument('--scene-definition',required=True,type=Path)
    parser.add_argument('--geometry-source',type=Path,help='frozen ContinuousSlamControlGameMode.cpp from capture time')
    parser.add_argument('--report',type=Path)
    args=parser.parse_args()
    result=evaluate(args.input,args.raw_truth,args.scene_definition,geometry_source=args.geometry_source)
    if args.report is not None:
        try:
            report=args.report.absolute()
            require(not linked(report) and not linked(report.parent),'unsafe_report_path')
            resolved_report=report.resolve()
            require(not any(resolved_report.is_relative_to(p.resolve()) for p in [args.input,args.raw_truth]),
                    'report_inside_input_artifacts')
            evidence=[args.scene_definition,SOURCE]
            if args.geometry_source is not None:
                evidence.append(args.geometry_source)
            require(not any(linked(p) for p in evidence),'unsafe_report_evidence_path')
            require(all(resolved_report!=p.resolve() for p in evidence),'report_overlaps_evidence')
            with report.open('x',encoding='utf-8') as output:
                output.write(json.dumps(result,allow_nan=False,indent=2)+'\n')
        except (OSError,ValueError):
            result['contract_ready']=False; result['errors'].append('report_path_unavailable_or_unsafe')
    print(json.dumps(result,allow_nan=False,indent=2))
    return 0 if result['contract_ready'] else 2


if __name__=='__main__': raise SystemExit(main())
