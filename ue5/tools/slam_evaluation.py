"""Independent, read-only continuous SLAM scoring (synthetic controls are not UE acceptance)."""
import argparse
import hashlib
import json
from pathlib import Path
import re

import numpy as np

import continuous_slam_input as intake
from inspect_slam_input import linked


RUN = {'schema_version','contract','algorithm','modality','input_sha256','pose_mode',
       'status','failure_reason','wall_s','seed','config_sha256'}
ESTIMATE = {'frame_id','t_sensor_s','status','map_id','Twc','processing_ms'}
TRUTH_META = {'schema_version','contract','input_sha256','sequence_id','attempt_id',
              'coordinate_system','pose_direction','time_source','provenance'}
TRUTH = {'frame_id','t_sensor_s','Twc'}
STATUSES = ('tracked','initializing','lost','missing_input','not_processed')
TOLERANCE_S = .020


def _require(condition, code):
    if not condition:
        raise ValueError(code)


def _pose(value):
    _require(isinstance(value,list) and len(value)==16 and all(intake.finite(v) for v in value),
             'invalid_se3_pose')
    matrix=np.array(value,dtype=float).reshape(4,4)
    rotation=matrix[:3,:3]
    _require(np.allclose(matrix[3],[0,0,0,1],atol=1e-8,rtol=0)
             and np.allclose(rotation.T@rotation,np.eye(3),atol=1e-6,rtol=0)
             and abs(np.linalg.det(rotation)-1)<1e-6,'invalid_se3_pose')
    return matrix


def _rows(data, maximum):
    lines=data.splitlines()
    _require(len(lines)<=maximum and all(line.strip() for line in lines),'invalid_row_count')
    return [intake.parse_json(line) for line in lines]


def _validate_run(meta, audit):
    _require(intake.exact(meta,RUN),'invalid_run_fields')
    _require(type(meta['schema_version']) is int and meta['schema_version']==1
             and meta['contract']=='sitp_slam_run','unsupported_run_contract')
    _require(intake.identifier(meta['algorithm']),'invalid_algorithm_identifier')
    _require(meta['modality']==audit['modality'] and meta['pose_mode']=='causal',
             'run_sensor_condition_mismatch')
    _require(meta['input_sha256']==audit['input_sha256'],'run_input_hash_mismatch')
    _require(meta['status'] in ('finished','failed'),'invalid_run_status')
    reason=meta['failure_reason']
    _require(reason is None if meta['status']=='finished' else
             isinstance(reason,str) and bool(reason.strip()) and len(reason)<=256,
             'invalid_run_failure_reason')
    _require(intake.finite(meta['wall_s']) and meta['wall_s']>=0
             and type(meta['seed']) is int and meta['seed']>=0
             and intake.digest(meta['config_sha256']),'invalid_run_provenance')


def _validate_truth(meta, audit):
    _require(intake.exact(meta,TRUTH_META),'invalid_truth_fields')
    _require(type(meta['schema_version']) is int and meta['schema_version']==1
             and meta['contract']=='sitp_slam_truth','unsupported_truth_contract')
    _require(all(meta[k]==audit[k] for k in ['input_sha256','sequence_id','attempt_id']),
             'truth_input_identity_mismatch')
    _require(meta['coordinate_system']=='cv_right_hand_m' and meta['pose_direction']=='Twc'
             and meta['time_source']=='sensor_capture_monotonic'
             and meta['provenance'] in ('synthetic_fixture','ue_camera_component'),
             'invalid_truth_coordinates_or_provenance')


def _validate_rows(estimates, truths, frames, run):
    count=len(frames)
    _require(len(truths)==count,'incomplete_truth_slots')
    _require(len(estimates)==count if run['status']=='finished' else len(estimates)<=count,
             'incomplete_finished_run')
    for i,row in enumerate(truths):
        _require(intake.exact(row,TRUTH),'invalid_truth_row_fields')
        _require(type(row['frame_id']) is int and row['frame_id']==i,'invalid_truth_frame_order')
        _require(intake.finite(row['t_sensor_s'])
                 and row['t_sensor_s']>=0
                 and (i==0 or row['t_sensor_s']>truths[i-1]['t_sensor_s'])
                 and abs(row['t_sensor_s']-frames[i]['t_sensor_s'])<=TOLERANCE_S+1e-12,
                 'truth_sensor_time_mismatch')
        if row['Twc'] is not None:
            _pose(row['Twc'])
    for i,row in enumerate(estimates):
        _require(intake.exact(row,ESTIMATE),'invalid_estimate_fields')
        _require(type(row['frame_id']) is int and row['frame_id']==i,'invalid_estimate_frame_order')
        _require(intake.finite(row['t_sensor_s'])
                 and row['t_sensor_s']>=0
                 and (i==0 or row['t_sensor_s']>estimates[i-1]['t_sensor_s'])
                 and abs(row['t_sensor_s']-frames[i]['t_sensor_s'])<=TOLERANCE_S+1e-12,
                 'estimate_sensor_time_mismatch')
        _require(row['status'] in STATUSES,'invalid_estimate_status')
        _require(intake.finite(row['processing_ms']) and row['processing_ms']>=0,
                 'invalid_processing_time')
        if row['status']=='tracked':
            _require(type(row['map_id']) is int and row['map_id']>=0,'invalid_map_id')
            _pose(row['Twc'])
        else:
            _require(row['map_id'] is None and row['Twc'] is None,'nontracked_pose_forbidden')
        dropped=frames[i]['status']=='dropped'
        _require(row['status']!='missing_input' or dropped,'missing_input_on_captured_slot')
        if dropped:
            _require(row['status']=='missing_input' or
                     run['status']=='failed' and row['status']=='not_processed',
                     'dropped_slot_has_estimate')
    # A failed causal prefix cannot resume after the first not_processed slot.
    unprocessed=False
    for row in estimates:
        if row['status']=='not_processed': unprocessed=True
        elif unprocessed: raise ValueError('noncausal_failed_prefix')
    if run['status']=='finished':
        _require(not unprocessed,'finished_run_has_unprocessed_slots')
    return estimates + [dict(frame_id=i,t_sensor_s=frames[i]['t_sensor_s'],status='not_processed',
                              map_id=None,Twc=None,processing_ms=0)
                        for i in range(len(estimates),count)]


def _alignment(source, target, monocular):
    a=source-source.mean(axis=0)
    b=target-target.mean(axis=0)
    # Two independent directions (three non-collinear centers) are required on both sides.
    if np.linalg.matrix_rank(a,tol=1e-9)<2 or np.linalg.matrix_rank(b,tol=1e-9)<2:
        return None
    u,s,vh=np.linalg.svd(b.T@a/len(a))
    correction=np.eye(3)
    correction[2,2]=1 if np.linalg.det(u@vh)>0 else -1
    rotation=u@correction@vh
    scale=float(np.sum(s*np.diag(correction))/np.mean(np.sum(a*a,axis=1))) if monocular else 1.
    if not np.isfinite(scale) or scale<=0: return None
    translation=target.mean(axis=0)-scale*rotation@source.mean(axis=0)
    return scale,rotation,translation


def _rmse(values):
    return float(np.sqrt(np.mean(np.square(values)))) if values else None


def _score_segments(estimates, truths, frames, monocular):
    groups=[]
    for row in estimates:
        if row['status']!='tracked': continue
        if (not groups or groups[-1][-1]['frame_id']+1!=row['frame_id']
                or groups[-1][-1]['map_id']!=row['map_id']):
            groups.append([])
        groups[-1].append(row)
    segments=[]; all_ate=[]; all_translation=[]; all_rotation=[]
    for index,group in enumerate(groups):
        ids=[row['frame_id'] for row in group]
        fit=[i for i in ids if truths[i]['Twc'] is not None]
        segment=dict(segment_id=index,map_id=group[0]['map_id'],frame_ids=ids,
            alignment='Sim3' if monocular else 'SE3',fit_frame_ids=fit,scale=None,
            ate_rmse_m=None,rpe_translation_rmse_m=None,rpe_rotation_rmse_deg=None,
            position_errors_m=[],rpe_errors=[],rpe_pairs=0,reason=None)
        segments.append(segment)
        if len(fit)<3:
            segment['reason']='insufficient_truth_associations'
            continue
        estimated={i:_pose(estimates[i]['Twc']) for i in ids}
        truth={i:_pose(truths[i]['Twc']) for i in fit}
        alignment=_alignment(np.array([estimated[i][:3,3] for i in fit]),
                             np.array([truth[i][:3,3] for i in fit]),monocular)
        if alignment is None:
            segment['reason']='degenerate_position_alignment'
            continue
        scale,rotation,translation=alignment
        segment.update(scale=scale,alignment_rotation=rotation.tolist(),
                       alignment_translation_m=translation.tolist())
        for i in ids:
            estimated[i][:3,3]=scale*rotation@estimated[i][:3,3]+translation
            estimated[i][:3,:3]=rotation@estimated[i][:3,:3]
        errors=[float(np.linalg.norm(estimated[i][:3,3]-truth[i][:3,3])) for i in fit]
        segment['position_errors_m']=[dict(frame_id=i,error_m=e) for i,e in zip(fit,errors)]
        segment['ate_rmse_m']=_rmse(errors); all_ate.extend(errors)
        # Nearest future sensor slot to one second; no interpolation, no unknown truth crossing.
        times=np.array([frames[i]['t_sensor_s'] for i in ids])
        translation_errors=[]; rotation_errors=[]
        for offset,i in enumerate(ids):
            if i not in truth: continue
            target=times[offset]+1.
            insertion=int(np.searchsorted(times,target))
            candidates=[j for j in (insertion-1,insertion) if offset<j<len(ids)]
            if not candidates: continue
            other=min(candidates,key=lambda j:(abs(times[j]-target),j))
            j=ids[other]
            if abs(times[other]-target)>TOLERANCE_S+1e-12: continue
            if any(k not in truth for k in range(i,j+1)): continue
            gt_delta=np.linalg.inv(truth[i])@truth[j]
            estimate_delta=np.linalg.inv(estimated[i])@estimated[j]
            error=np.linalg.inv(gt_delta)@estimate_delta
            trans=float(np.linalg.norm(error[:3,3]))
            angle=float(np.degrees(np.arccos(np.clip((np.trace(error[:3,:3])-1)/2,-1,1))))
            translation_errors.append(trans); rotation_errors.append(angle)
            segment['rpe_errors'].append(dict(frame_ids=[i,j],translation_m=trans,rotation_deg=angle))
        segment.update(rpe_pairs=len(translation_errors),
            rpe_translation_rmse_m=_rmse(translation_errors),rpe_rotation_rmse_deg=_rmse(rotation_errors))
        all_translation.extend(translation_errors); all_rotation.extend(rotation_errors)
    return dict(segments=segments,ate_rmse_m=_rmse(all_ate),ate_samples=len(all_ate),
                rpe_translation_rmse_m=_rmse(all_translation),
                rpe_rotation_rmse_deg=_rmse(all_rotation),rpe_pairs=len(all_translation))


def score_run(input_root, run_root, evaluation_root, design_path=None):
    """Validate frozen artifacts, score each continuous map gauge, retain all planned slots."""
    result=dict(contract='sitp_slam_score',schema_version=1,contract_ready=False,
        ue_capture_accepted=False,method_accepted=False,errors=[],warnings=[],
        artifacts_unchanged=False,config_hash_verified=False,coverage=None,segments=[],
        ate_rmse_m=None,rpe_translation_rmse_m=None,rpe_rotation_rmse_deg=None)
    frozen={}; paths={}
    try:
        roots=[Path(p).absolute() for p in (input_root,run_root,evaluation_root)]
        for root in roots:
            _require(root.is_dir() and not linked(root),'unsafe_scoring_root')
        resolved=[p.resolve() for p in roots]
        _require(all(not a.is_relative_to(b) and not b.is_relative_to(a)
                     for index,a in enumerate(resolved) for b in resolved[index+1:]),
                 'scoring_roots_must_be_separate')
        input_root,run_root,evaluation_root=roots
        audit=intake.inspect(input_root,design_path)
        _require(audit['contract_ready'] and audit['inspection_complete'],'invalid_sensor_input')
        result['input_sha256']=audit['input_sha256']
        result['warnings'].extend(audit['warnings'])
        for name,root,file,limit in [
                ('run',run_root,'run.json',1024*1024),
                ('estimates',run_root,'estimates.jsonl',128*1024*1024),
                ('config',run_root,'config.json',1024*1024),
                ('evaluation',evaluation_root,'evaluation.json',1024*1024),
                ('truth',evaluation_root,'truth.jsonl',128*1024*1024)]:
            paths[name]=root/file
            frozen[name]=intake.regular(paths[name],limit)
        result['frozen_sha256']={k:hashlib.sha256(v).hexdigest() for k,v in frozen.items()}
        run=intake.parse_json(frozen['run'])
        sensor=intake.parse_json(intake.regular(input_root/'sequence.json',1024*1024))
        frames=_rows(intake.regular(input_root/'frames.jsonl',64*1024*1024),sensor['expected_frames'])
        _require(len(frames)==audit['frames_expected'],'sensor_changed_during_scoring')
        _validate_run(run,audit)
        truth_meta=intake.parse_json(frozen['evaluation'])
        _validate_truth(truth_meta,audit)
        _require(result['frozen_sha256']['config']==run['config_sha256'],'config_hash_mismatch')
        result['config_hash_verified']=True
        estimates=_rows(frozen['estimates'],len(frames))
        truths=_rows(frozen['truth'],len(frames))
        estimates=_validate_rows(estimates,truths,frames,run)
        coverage={status:sum(r['status']==status for r in estimates) for status in STATUSES}
        coverage.update(planned=len(frames),delivered=audit['frames_delivered'],
            dropped=audit['frames_dropped'],tracked_fraction=coverage['tracked']/len(frames),
            truth_associated=sum(r['status']=='tracked' and truths[i]['Twc'] is not None
                                 for i,r in enumerate(estimates)))
        result.update(coverage=coverage,run_status=run['status'],failure_reason=run['failure_reason'],
                      algorithm=run['algorithm'],modality=run['modality'])
        with np.errstate(over='raise',invalid='raise',divide='raise'):
            metrics=_score_segments(estimates,truths,frames,run['modality']=='rgb')
        # Keep CLI/API JSON finite even when valid finite inputs exceed numerical range.
        json.dumps(metrics,allow_nan=False)
        result.update(metrics)
        _require(intake.inspect(input_root,design_path).get('input_sha256')==audit['input_sha256'],
                 'sensor_changed_during_scoring')
        _require(all(intake.regular(paths[k],len(value))==value for k,value in frozen.items()),
                 'artifacts_changed_during_scoring')
        result.update(contract_ready=True,artifacts_unchanged=True)
    except (OSError,ValueError,TypeError,KeyError,OverflowError,FloatingPointError,np.linalg.LinAlgError) as exc:
        code=str(exc) if isinstance(exc,ValueError) and re.fullmatch('[a-z0-9_]+',str(exc)) else 'invalid_or_missing_scoring_data'
        # A changed size may be caught by the bounded reader before byte comparison.
        if frozen:
            try:
                if any(intake.regular(paths[k],len(v))!=v for k,v in frozen.items()):
                    code='artifacts_changed_during_scoring'
            except (OSError,ValueError): code='artifacts_changed_during_scoring'
        result['errors'].append(code)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path)
    parser.add_argument('run',type=Path)
    parser.add_argument('evaluation',type=Path)
    parser.add_argument('--design',type=Path)
    parser.add_argument('--report',type=Path,help='new report file; never overwrite existing artifacts')
    args=parser.parse_args()
    result=score_run(args.input,args.run,args.evaluation,args.design)
    if args.report is not None:
        try:
            report=args.report.absolute()
            _require(not linked(report.parent) and not any(report.resolve().is_relative_to(p.resolve())
                         for p in [args.input,args.run,args.evaluation]),'report_must_be_outside_artifacts')
            with report.open('x',encoding='utf-8') as output:
                output.write(json.dumps(result,ensure_ascii=True,allow_nan=False,indent=2)+'\n')
        except (OSError,ValueError):
            result.update(contract_ready=False)
            result['errors'].append('report_path_unavailable_or_unsafe')
    # ASCII escaping also preserves JSON strings containing unpaired surrogate escapes.
    # This remains valid on strict legacy stdout encodings and in UTF-8 report files.
    print(json.dumps(result,ensure_ascii=True,allow_nan=False,indent=2))
    return 0 if result['contract_ready'] else 2


if __name__=='__main__':
    raise SystemExit(main())
