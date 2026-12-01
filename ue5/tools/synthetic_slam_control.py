"""Generate NEW analytic CPU controls, always marked synthetic (never UE data)."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

import continuous_slam_input as intake


KINDS=('textured_motion','blank','dropout','variable_speed','rotation')


def make_control(output, kind='textured_motion', frames=24, seed=5):
    output=Path(output).absolute()
    if intake.linked(output) or output.exists(): raise ValueError('new_control_output_required')
    if kind not in KINDS or type(frames) is not int or not 12<=frames<=300:
        raise ValueError('invalid_control_specification')
    if type(seed) is not int or not 0<=seed<2**31: raise ValueError('invalid_control_seed')
    rng=np.random.default_rng(seed)
    world=rng.uniform([-2,-1.3,3],[2,1.3,8],(700,3))
    patches=rng.integers(40,255,(700,5,5),dtype=np.uint8)
    matrix=np.array([[320.,0,319.5],[0,320.,239.5],[0,0,1.]])
    geometry_hash=hashlib.sha256(world.tobytes()+patches.tobytes()+matrix.tobytes()).hexdigest()
    output.mkdir(); source=output/'input'; (source/'rgb').mkdir(parents=True)
    evaluation=output/'evaluation'; evaluation.mkdir()
    meta=dict(schema_version=1,contract='sitp_continuous_sensor',sequence_id='control-'+kind,
        attempt_id=f'synthetic-seed-{seed}',source_kind='synthetic_fixture',
        time_source='sensor_capture_monotonic',expected_frames=frames,target_hz=10.,
        producer_commit='0'*40,scene_sha256=geometry_hash,modality='rgb',depth=None,
        calibration=dict(w=640,h=480,fx=320.,fy=320.,cx=319.5,cy=239.5,
            distortion='none',pixel_centers='integer',axes='right_down_forward'))
    rows=[]; truth=[]
    dropped={frames//3,2*frames//3} if kind=='dropout' else set()
    for i in range(frames):
        # Fixed constructed clocks are part of a synthetic fixture, not measured hardware time.
        sensor=100+i*.1; sim=i*.1
        center=np.array([.05*i,.05*np.sin(i*.2),0.])
        if kind=='variable_speed': center[0]=.02*i+.003*i*i
        rotation=np.eye(3)
        if kind=='rotation':
            center[:]=0; rotation,_=cv2.Rodrigues(np.array([0.,.012*i,0.]))
        pose=np.eye(4); pose[:3,:3]=rotation; pose[:3,3]=center
        truth.append(dict(frame_id=i,t_sensor_s=sensor,Twc=pose.reshape(-1).tolist()))
        row=dict(frame_id=i,status='dropped' if i in dropped else 'captured',
            failure_reason='synthetic_drop_control' if i in dropped else None,
            t_sensor_s=sensor,t_sim_s=sim,capture_start_monotonic_s=sensor-.001,
            capture_end_monotonic_s=sensor+.001,rgb_t_sim_s=None if i in dropped else sim,
            depth_t_sim_s=None,rgb_sha256=None,depth_sha256=None)
        if i not in dropped:
            gray=np.zeros((480,640),np.uint8)
            if kind!='blank':
                points=(world-center)@rotation
                projected=points@matrix.T
                uv=projected[:,:2]/projected[:,2,None]
                # Sparse textured point splats: analytic correspondence control, not photorealism.
                for index in np.argsort(points[:,2])[::-1]:
                    if points[index,2]<=0: continue
                    x,y=np.round(uv[index]).astype(int)
                    if 3<=x<637 and 3<=y<477:
                        gray[y-2:y+3,x-2:x+3]=patches[index]
            image=np.repeat(gray[:,:,None],3,axis=2)
            path=source/'rgb'/f'frame_{i:06}.png'
            if not cv2.imwrite(str(path),image): raise ValueError('control_image_write_failed')
            row['rgb_sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
        rows.append(row)
    (source/'sequence.json').write_text(json.dumps(meta,sort_keys=True)+'\n',encoding='utf-8',newline='\n')
    (source/'frames.jsonl').write_text(''.join(json.dumps(row,sort_keys=True)+'\n' for row in rows),
                                      encoding='utf-8',newline='\n')
    audit=intake.inspect(source)
    if not audit['contract_ready']: raise ValueError('generated_control_contract_failed')
    evaluation_meta=dict(schema_version=1,contract='sitp_slam_truth',input_sha256=audit['input_sha256'],
        sequence_id=meta['sequence_id'],attempt_id=meta['attempt_id'],coordinate_system='cv_right_hand_m',
        pose_direction='Twc',time_source='sensor_capture_monotonic',provenance='synthetic_fixture')
    (evaluation/'evaluation.json').write_text(json.dumps(evaluation_meta,sort_keys=True)+'\n',encoding='utf-8',newline='\n')
    (evaluation/'truth.jsonl').write_text(''.join(json.dumps(row,sort_keys=True)+'\n' for row in truth),
                                        encoding='utf-8',newline='\n')
    fixture=dict(contract='sitp_synthetic_control',schema_version=1,kind=kind,seed=seed,frames=frames,
        generator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        input_sha256=audit['input_sha256'],numpy_version=np.__version__,opencv_version=cv2.__version__,
        producer_commit_note='all-zero marker denotes synthetic fixture, not an actual git revision',
        clock_note='constructed controlled timestamps; no physical timing or UE acceptance',
        purpose='CPU pipeline control, not a SLAM performance benchmark')
    (output/'fixture.json').write_text(json.dumps(fixture,indent=2)+'\n',encoding='utf-8',newline='\n')
    return fixture


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('new_output',type=Path); parser.add_argument('--kind',choices=KINDS,default='textured_motion')
    parser.add_argument('--frames',type=int,default=24); parser.add_argument('--seed',type=int,default=5)
    args=parser.parse_args()
    try: result=make_control(args.new_output,args.kind,args.frames,args.seed)
    except (OSError,ValueError):
        print(json.dumps(dict(status='rejected',error='invalid_control_or_output'))); return 2
    print(json.dumps(result,indent=2)); return 0


if __name__=='__main__': raise SystemExit(main())
