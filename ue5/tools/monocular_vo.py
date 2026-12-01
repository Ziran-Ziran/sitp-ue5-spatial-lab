"""Sensor-only CPU two-view VO baseline; unit translation per pair, no SLAM claim.

Only a validated RGB input root is accepted. Depth, truth, engine state, future
images, learned models and GPU APIs are not algorithm inputs. A unit translation
step cannot recover changing speed; Sim(3) evaluation must retain this failure.
"""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import time

import cv2
import numpy as np

import continuous_slam_input as intake


CONFIG = dict(max_corners=1000, quality_level=.01, min_distance_px=7.,
              forward_backward_px=1., ransac_threshold_px=1., min_inliers=12,
              min_inlier_ratio=.5, min_parallax_deg=.2, max_pair_gap_s=.5,
              max_triangulated_depth_units=1000.,
              rotation_model_median_px=.5, rotation_model_inlier_px=1.,
              rotation_model_min_fraction=.8,
              translation='unit_length_per_pair', loop_closure=False,
              relocalization=False, learned_models=False)


def advance_pose(previous_twc, current_from_previous):
    """OpenCV returns current<-previous; stored poses are world<-current."""
    return previous_twc @ np.linalg.inv(current_from_previous)


def reject(diagnostic, stage):
    if diagnostic is not None and diagnostic.get('first_rejection_stage') is None:
        diagnostic['first_rejection_stage'] = stage
    return None


def rotation_only_explains(first, second, k, *, diagnostic=None):
    """Compete with E using an independent rotation fit, without pose/depth truth.

    A conservative pixel-noise gate intentionally also rejects small translation
    that is observationally indistinguishable from rotation at this resolution.
    """
    inverse=np.linalg.inv(k)
    rays1=np.column_stack([first,np.ones(len(first))])@inverse.T
    rays2=np.column_stack([second,np.ones(len(second))])@inverse.T
    rays1/=np.linalg.norm(rays1,axis=1,keepdims=True)
    rays2/=np.linalg.norm(rays2,axis=1,keepdims=True)
    if not np.isfinite(rays1).all() or not np.isfinite(rays2).all(): return False
    keep=np.ones(len(first),dtype=bool)
    residual=None
    for _ in range(3):
        if np.count_nonzero(keep)<CONFIG['min_inliers']: return False
        u,_,vh=np.linalg.svd(rays2[keep].T@rays1[keep])
        correction=np.eye(3); correction[2,2]=np.linalg.det(u@vh)
        rotation=u@correction@vh
        projected=rays1@rotation.T@k.T
        if np.any(projected[:,2]<=0): return False
        pixels=projected[:,:2]/projected[:,2,None]
        residual=np.linalg.norm(pixels-second,axis=1)
        # Refit after excluding only gross three-pixel correspondence outliers.
        keep=residual<=3*CONFIG['ransac_threshold_px']
    median = float(np.median(residual))
    if diagnostic is not None:
        diagnostic['rotation_fit_median_px'] = median
    if not median <= CONFIG['rotation_model_median_px']:
        return False
    support = float(np.mean(residual <= CONFIG['rotation_model_inlier_px']))
    if diagnostic is not None:
        diagnostic['rotation_fit_support_fraction'] = support
    return support >= CONFIG['rotation_model_min_fraction']


def relative_pose(first, second, k, seed=0, *, diagnostic=None):
    """Estimate current<-previous from calibrated pixel correspondences only."""
    first=np.asarray(first,dtype=np.float64); second=np.asarray(second,dtype=np.float64)
    k=np.asarray(k,dtype=np.float64)
    if (first.ndim!=2 or first.shape[1:]!=(2,) or second.shape!=first.shape
        or len(first)<CONFIG['min_inliers'] or k.shape!=(3,3)
        or not all(np.isfinite(a).all() for a in [first,second,k])):
        return reject(diagnostic, 'invalid_or_insufficient_pair_correspondences')
    median_flow = np.median(np.linalg.norm(second-first,axis=1))
    if diagnostic is not None:
        diagnostic['median_flow_px'] = float(median_flow)
    if median_flow < .5:
        return reject(diagnostic, 'insufficient_image_displacement')
    if rotation_only_explains(first,second,k,diagnostic=diagnostic):
        return reject(diagnostic, 'rotation_model_explains_pair')
    cv2.setRNGSeed(seed)
    solver = 'essential_solver_exception'
    try:
        essential,mask=cv2.findEssentialMat(first,second,k,method=cv2.RANSAC,
            prob=.999,threshold=CONFIG['ransac_threshold_px'])
        if diagnostic is not None:
            diagnostic['essential_shape'] = list(essential.shape) if essential is not None else None
            diagnostic['essential_mask_available'] = mask is not None
            if mask is not None:
                diagnostic['essential_inliers'] = int(np.count_nonzero(mask))
        if essential is None or essential.shape!=(3,3) or mask is None:
            return reject(diagnostic, 'essential_unavailable_or_invalid')
        solver = 'recover_pose_exception'
        count,rotation,translation,inliers,_=cv2.recoverPose(essential,first,second,k,
            distanceThresh=CONFIG['max_triangulated_depth_units'],mask=mask)
    except cv2.error as error:
        # Degenerate geometry can fail the minimal polynomial solver itself.
        if diagnostic is not None:
            diagnostic['exception_type'] = type(error).__name__
        return reject(diagnostic, solver)
    if diagnostic is not None:
        diagnostic['recover_pose_inliers'] = int(count)
    if count < CONFIG['min_inliers']:
        return reject(diagnostic, 'insufficient_recover_pose_inliers')
    inlier_fraction = count / len(first)
    if diagnostic is not None:
        diagnostic['recover_pose_inlier_fraction'] = inlier_fraction
    if inlier_fraction < CONFIG['min_inlier_ratio']:
        return reject(diagnostic, 'insufficient_recover_pose_inlier_fraction')
    if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
        return reject(diagnostic, 'nonfinite_recovered_pose')
    keep=inliers.reshape(-1)>0
    inverse=np.linalg.inv(k)
    rays1=np.column_stack([first[keep],np.ones(count)])@inverse.T
    rays2=np.column_stack([second[keep],np.ones(count)])@inverse.T@rotation
    rays1/=np.linalg.norm(rays1,axis=1,keepdims=True)
    rays2/=np.linalg.norm(rays2,axis=1,keepdims=True)
    angles=np.degrees(np.arccos(np.clip(np.sum(rays1*rays2,axis=1),-1,1)))
    parallax = np.median(angles)
    if diagnostic is not None:
        diagnostic['median_parallax_deg'] = float(parallax)
    if parallax < CONFIG['min_parallax_deg']:
        return reject(diagnostic, 'insufficient_ray_parallax')
    norm=np.linalg.norm(translation)
    if norm<=0 or not np.isfinite(norm):
        return reject(diagnostic, 'invalid_translation_norm')
    transform=np.eye(4)
    transform[:3,:3]=rotation; transform[:3,3]=translation.reshape(3)/norm
    return transform


def correspondences(previous, current, *, diagnostic=None):
    """Detect and forward/backward-check sparse LK tracks in a causal pair."""
    points=cv2.goodFeaturesToTrack(previous,maxCorners=CONFIG['max_corners'],
        qualityLevel=CONFIG['quality_level'],minDistance=CONFIG['min_distance_px'])
    if diagnostic is not None:
        diagnostic['detected_corners'] = len(points) if points is not None else 0
    if points is None or len(points)<CONFIG['min_inliers']:
        reject(diagnostic, 'insufficient_corners')
        return np.empty((0,2)),np.empty((0,2))
    options=dict(winSize=(21,21),maxLevel=3,
                 criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,30,.01))
    forward,status,_=cv2.calcOpticalFlowPyrLK(previous,current,points,None,**options)
    if forward is None:
        reject(diagnostic, 'forward_lk_unavailable')
        return np.empty((0,2)),np.empty((0,2))
    backward,back_status,_=cv2.calcOpticalFlowPyrLK(current,previous,forward,None,**options)
    if backward is None:
        reject(diagnostic, 'backward_lk_unavailable')
        return np.empty((0,2)),np.empty((0,2))
    p=points.reshape(-1,2); q=forward.reshape(-1,2)
    h,w=current.shape
    keep=(status.reshape(-1)>0)&(back_status.reshape(-1)>0)
    keep&=np.isfinite(q).all(axis=1)&np.isfinite(backward.reshape(-1,2)).all(axis=1)
    keep&=np.linalg.norm(backward.reshape(-1,2)-p,axis=1)<=CONFIG['forward_backward_px']
    keep&=(q[:,0]>=0)&(q[:,0]<w)&(q[:,1]>=0)&(q[:,1]<h)
    accepted = p[keep]
    if diagnostic is not None:
        diagnostic['lk_matches'] = len(accepted)
        if len(accepted) < CONFIG['min_inliers']:
            reject(diagnostic, 'insufficient_bidirectional_lk_matches')
    return accepted,q[keep]


def diagnostic_output(path, out):
    original = Path(path).absolute()
    if intake.linked(original):
        raise ValueError('new_diagnostic_inside_new_run_required')
    resolved = original.resolve()
    if (resolved.parent != out or resolved.exists()
            or resolved.name.casefold() in ('config.json', 'run.json', 'estimates.jsonl')
            or ':' in resolved.name or resolved.name != resolved.name.rstrip(' .')):
        raise ValueError('new_diagnostic_inside_new_run_required')
    return resolved


def new_diagnostic(frame, previous_frame_id):
    return dict(schema_version=1, contract='sitp_vo_pair_diagnostic', frame_id=frame['frame_id'],
        t_sensor_s=frame['t_sensor_s'], previous_frame_id=previous_frame_id, pair_interval_s=None,
        first_rejection_stage=None, exception_type=None, detected_corners=None, lk_matches=None,
        median_flow_px=None, rotation_fit_median_px=None, rotation_fit_support_fraction=None,
        essential_shape=None, essential_mask_available=None, essential_inliers=None, recover_pose_inliers=None,
        recover_pose_inlier_fraction=None, median_parallax_deg=None)


def run(input_root, output, seed=0, wall_budget_s=600., *, diagnostics_path=None):
    """Write a NEW run, including non-tracked rows for every scheduled slot."""
    start=time.monotonic()
    if type(seed) is not int or not 0<=seed<2**31:
        raise ValueError('invalid_seed')
    if not intake.finite(wall_budget_s) or wall_budget_s<=0:
        raise ValueError('invalid_wall_budget')
    root=Path(input_root).absolute(); out=Path(output).absolute()
    if intake.linked(root) or intake.linked(out):
        raise ValueError('new_separate_output_required')
    root=root.resolve(); out=out.resolve()
    if out.exists() or root==out or root in out.parents or out in root.parents:
        raise ValueError('new_separate_output_required')
    meta_bytes=intake.regular(root/'sequence.json',1024*1024)
    meta=intake.parse_json(meta_bytes)
    intake.validate_meta(meta)
    # Check before the full audit: even preprocessing here may not open depth.
    if meta['modality']!='rgb': raise ValueError('rgb_only_input_required')
    diagnostic_path = None
    if diagnostics_path is not None:
        if meta['sequence_id'] != 'dev-loop':
            raise ValueError('development_diagnostics_require_dev_loop')
        diagnostic_path = diagnostic_output(diagnostics_path, out)
    stream=intake.regular(root/'frames.jsonl',64*1024*1024)
    audit=intake.inspect(root)
    if not audit['contract_ready']: raise ValueError('sensor_contract_not_ready')
    if (intake.regular(root/'sequence.json',1024*1024)!=meta_bytes
        or intake.regular(root/'frames.jsonl',64*1024*1024)!=stream):
        raise ValueError('input_changed_during_preflight')
    frames=[intake.parse_json(line) for line in stream.decode('utf-8').splitlines() if line.strip()]
    k=meta['calibration']
    matrix=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1.]],dtype=float)
    config=dict(CONFIG,seed=seed,wall_budget_s=wall_budget_s,opencv_threads=1,
        opencv_version=cv2.__version__,numpy_version=np.__version__,python_version=platform.python_version(),
        implementation_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    config_bytes=json.dumps(config,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')
    out.mkdir()
    (out/'config.json').write_bytes(config_bytes+b'\n')
    # Config hash binds the exact file, including its newline.
    run_meta=dict(schema_version=1,contract='sitp_slam_run',algorithm='calibrated_two_view_vo',
        modality='rgb',input_sha256=audit['input_sha256'],pose_mode='causal',status='finished',
        failure_reason=None,wall_s=0.,seed=seed,
        config_sha256=hashlib.sha256(config_bytes+b'\n').hexdigest())
    previous=None; previous_time=None; previous_frame_id=None
    diagnostics = [] if diagnostic_path is not None else None
    twc=np.eye(4); map_id=None; next_map_id=0
    old_threads=cv2.getNumThreads(); cv2.setNumThreads(1)
    failure=None
    try:
        with (out/'estimates.jsonl').open('x',encoding='utf-8',newline='\n') as handle:
            for frame in frames:
                begin=time.monotonic()
                row=dict(frame_id=frame['frame_id'],t_sensor_s=frame['t_sensor_s'],status='not_processed',
                         map_id=None,Twc=None,processing_ms=0.)
                diagnostic = new_diagnostic(frame, previous_frame_id) if diagnostics is not None else None
                if failure is None and begin-start>wall_budget_s:
                    failure='wall_budget_exceeded'
                if failure is None:
                    if frame['status']=='dropped':
                        row['status']='missing_input'; previous=None; previous_time=None; map_id=None; twc=np.eye(4)
                        previous_frame_id = None
                        reject(diagnostic, 'missing_input')
                    else:
                        try:
                            name=f"frame_{frame['frame_id']:06}.png"
                            data=intake.regular(root/'rgb'/name,32*1024*1024)
                            if hashlib.sha256(data).hexdigest()!=frame['rgb_sha256']:
                                raise ValueError('input_changed_during_replay')
                            rgb=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_UNCHANGED)
                            current=cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY)
                            interval = None if previous_time is None else frame['t_sensor_s']-previous_time
                            gap = interval is not None and interval > CONFIG['max_pair_gap_s']
                            if diagnostic is not None:
                                diagnostic['pair_interval_s'] = interval
                            if previous is None or gap:
                                row['status']='initializing'; map_id=None; twc=np.eye(4)
                                if diagnostic is not None:
                                    stage = 'pair_clock_gap' if gap else (
                                        'first_frame' if frame['frame_id'] == 0 else 'missing_predecessor')
                                    reject(diagnostic, stage)
                            else:
                                p,q=correspondences(previous,current,diagnostic=diagnostic)
                                relative=relative_pose(p,q,matrix,seed,diagnostic=diagnostic)
                                if relative is None:
                                    row['status']='lost'; map_id=None; twc=np.eye(4)
                                else:
                                    if map_id is None:
                                        map_id=next_map_id; next_map_id+=1
                                    twc=advance_pose(twc,relative)
                                    row.update(status='tracked',map_id=map_id,Twc=twc.reshape(-1).tolist())
                            previous=current; previous_time=frame['t_sensor_s']
                            previous_frame_id = frame['frame_id']
                        except (OSError,ValueError,cv2.error,np.linalg.LinAlgError) as error:
                            failure='sensor_or_geometry_runtime_error'
                            reject(diagnostic, failure)
                            if diagnostic is not None:
                                diagnostic['exception_type'] = type(error).__name__
                    row['processing_ms']=(time.monotonic()-begin)*1000.
                    if time.monotonic()-start>wall_budget_s:
                        failure='wall_budget_exceeded'
                handle.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n')
                handle.flush()
                if diagnostic is not None:
                    if row['status'] == 'not_processed':
                        reject(diagnostic, failure)
                    diagnostic['status'] = row['status']
                    diagnostics.append(diagnostic)
    finally:
        cv2.setNumThreads(old_threads)
    # Check all source files once more; no output is ever written into input.
    final_audit=intake.inspect(root)
    if not final_audit['contract_ready'] or final_audit.get('input_sha256')!=audit['input_sha256']:
        failure='input_changed_during_replay'
    run_meta['wall_s']=time.monotonic()-start
    if run_meta['wall_s']>wall_budget_s and failure is None:
        failure='wall_budget_exceeded'
    if failure is not None: run_meta.update(status='failed',failure_reason=failure)
    (out/'run.json').write_text(json.dumps(run_meta,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    if diagnostics is not None:
        if diagnostic_output(diagnostics_path, out) != diagnostic_path:
            raise ValueError('diagnostic_output_path_changed')
        with diagnostic_path.open('x', encoding='utf-8', newline='\n') as handle:
            for diagnostic in diagnostics:
                for key, value in diagnostic.items():
                    if isinstance(value, float) and not intake.finite(value):
                        diagnostic[key] = None
                handle.write(json.dumps(diagnostic, allow_nan=False, separators=(',', ':'))+'\n')
    return run_meta


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path); parser.add_argument('output',type=Path)
    parser.add_argument('--seed',type=int,default=0)
    parser.add_argument('--wall-budget-s',type=float,default=600.)
    parser.add_argument('--diagnostics', type=Path, help='New JSONL sidecar inside the new dev-loop run')
    args=parser.parse_args()
    try:
        result=run(args.input,args.output,args.seed,args.wall_budget_s,diagnostics_path=args.diagnostics)
    except (OSError,ValueError,cv2.error):
        print(json.dumps(dict(status='rejected',error='invalid_sensor_input_or_output')))
        return 2
    print(json.dumps(result,indent=2,allow_nan=False))
    return 0 if result['status']=='finished' else 2


if __name__=='__main__': raise SystemExit(main())
