"""Fixed-seed offline RGB replay ledger; every planned run remains in the denominator.

The estimator executes in a child process with only a sensor root and output.
The evaluation root is opened by the parent only after that process has ended.
No UE, weights, network or GPU execution is provided by this entry point.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import continuous_slam_input as intake
import slam_evaluation


def _write_new(path,value):
    with path.open('x',encoding='utf-8',newline='\n') as handle:
        handle.write(json.dumps(value,sort_keys=True,allow_nan=False,indent=2)+'\n')


def _evaluation_equal(root, frozen):
    try:
        return all(intake.regular(root/name,len(data))==data for name,data in frozen.items())
    except (OSError,ValueError):
        return False


def run_suite(input_root, evaluation_root, output, seeds=(0,1,2), wall_budget_s=600., design_path=None):
    roots=[Path(p).absolute() for p in [input_root,evaluation_root,output]]
    if any(intake.linked(p) for p in roots): raise ValueError('unsafe_suite_path')
    source,evaluation,output=[p.resolve() for p in roots]
    if output.exists() or any(a.is_relative_to(b) or b.is_relative_to(a)
        for i,a in enumerate([source,evaluation,output]) for b in [source,evaluation,output][i+1:]):
        raise ValueError('new_separate_suite_output_required')
    if (not isinstance(seeds,(list,tuple)) or not seeds or len(seeds)>10
        or any(type(seed) is not int or not 0<=seed<2**31 for seed in seeds)
        or len(set(seeds))!=len(seeds)):
        raise ValueError('unique_bounded_seeds_required')
    if not intake.finite(wall_budget_s) or not 0<wall_budget_s<=600:
        raise ValueError('invalid_suite_wall_budget')
    audit=intake.inspect(source,design_path)
    if not audit['contract_ready'] or audit['modality']!='rgb':
        raise ValueError('validated_rgb_input_required')
    plan=dict(schema_version=1,contract='sitp_offline_suite_plan',input_sha256=audit['input_sha256'],
        sequence_id=audit['sequence_id'],attempt_id=audit['attempt_id'],source_kind=audit['source_kind'],
        planned_slots_per_run=audit['frames_expected'],seeds=list(seeds),
        algorithm='calibrated_two_view_vo',wall_budget_s=wall_budget_s,
        process_timeout_margin_s=10.,modality='rgb',repeated_runs_are_not_independent_sequences=True)
    output.mkdir(); _write_new(output/'plan.json',plan)
    plan_sha=hashlib.sha256((output/'plan.json').read_bytes()).hexdigest()
    records=[]; ate_square_sum=0.; ate_samples=0
    frozen_evaluation=None
    snapshot=output/'evaluation-frozen'
    started=time.monotonic()
    with (output/'ledger.jsonl').open('x',encoding='utf-8',newline='\n') as ledger:
        for seed in seeds:
            record=dict(run_id=f'seed-{seed}',seed=seed,status='not_started',
                planned_slots=audit['frames_expected'],tracked_frames=None,ate_rmse_m=None,
                ate_samples=0,score_contract_ready=False,process_returncode=None)
            case=output/record['run_id']; case.mkdir()
            current=intake.inspect(source,design_path)
            if not current['contract_ready'] or current.get('input_sha256')!=audit['input_sha256']:
                record['status']='input_changed'
            else:
                command=[sys.executable,str(Path(__file__).with_name('monocular_vo.py').resolve()),
                    str(source),str(case/'run'),'--seed',str(seed),'--wall-budget-s',str(wall_budget_s)]
                try:
                    # Child receives no evaluation path or contents, even for a failed run.
                    with (case/'stdout.json').open('xb') as stdout,(case/'stderr.txt').open('xb') as stderr:
                        process=subprocess.run(command,stdout=stdout,stderr=stderr,
                            timeout=wall_budget_s+10.,check=False)
                    record['process_returncode']=process.returncode
                    post_run=intake.inspect(source,design_path)
                    if not post_run['contract_ready'] or post_run.get('input_sha256')!=audit['input_sha256']:
                        record['status']='input_changed'
                        raise ValueError('input_changed')
                    if frozen_evaluation is None:
                        # First truth read is after the first estimator exits. Keep a
                        # private frozen copy so all seeds use identical evaluation bytes.
                        frozen_evaluation={
                            'evaluation.json':intake.regular(evaluation/'evaluation.json',1024*1024),
                            'truth.jsonl':intake.regular(evaluation/'truth.jsonl',128*1024*1024)}
                        snapshot.mkdir()
                        for name,data in frozen_evaluation.items():
                            with (snapshot/name).open('xb') as handle: handle.write(data)
                    if not _evaluation_equal(evaluation,frozen_evaluation) or not _evaluation_equal(snapshot,frozen_evaluation):
                        record['status']='evaluation_changed'
                        raise ValueError('evaluation_changed')
                    score=slam_evaluation.score_run(source,case/'run',snapshot,design_path)
                    _write_new(case/'score.json',score)
                    record['score_contract_ready']=score['contract_ready']
                    if score['contract_ready']:
                        record.update(tracked_frames=score['coverage']['tracked'],
                            ate_rmse_m=score['ate_rmse_m'],ate_samples=score.get('ate_samples',0))
                        record['status']=('finished' if process.returncode==0 and score['run_status']=='finished'
                                          else 'failed_run')
                        if score['ate_rmse_m'] is not None:
                            ate_samples+=record['ate_samples']
                            ate_square_sum+=record['ate_samples']*score['ate_rmse_m']**2
                    else:
                        record['status']='invalid_score_contract'
                except subprocess.TimeoutExpired:
                    record['status']='process_timeout'
                except (OSError,ValueError,TypeError,KeyError,OverflowError):
                    if record['status'] not in ('input_changed','evaluation_changed'):
                        record['status']='process_or_artifact_error'
            _write_new(case/'record.json',record)
            records.append(record)
            ledger.write(json.dumps(record,sort_keys=True,allow_nan=False)+'\n'); ledger.flush()
    result=dict(schema_version=1,contract='sitp_offline_suite',plan_sha256=plan_sha,
        suite_complete=all(r['status']=='finished' for r in records),runs_planned=len(seeds),
        runs_failed=sum(r['status']!='finished' for r in records),
        planned_slots_total=audit['frames_expected']*len(seeds),
        tracked_frames_total=sum(r['tracked_frames'] or 0 for r in records),
        runs_without_verified_coverage=sum(r['tracked_frames'] is None for r in records),
        runs_without_ate=sum(r['ate_rmse_m'] is None for r in records),
        conditional_ate_rmse_m=(ate_square_sum/ate_samples)**.5 if ate_samples else None,
        ate_samples=ate_samples,ate_is_conditional_on_alignable_frames=True,
        wall_s=time.monotonic()-started,runs=records,ue_capture_accepted=False,method_accepted=False,
        repeated_runs_are_not_independent_sequences=True)
    result['evaluation_frozen']=frozen_evaluation is not None
    if frozen_evaluation is not None:
        result['evaluation_sha256']={name:hashlib.sha256(data).hexdigest()
                                     for name,data in frozen_evaluation.items()}
        result['source_evaluation_unchanged']=(_evaluation_equal(evaluation,frozen_evaluation)
                                               and _evaluation_equal(snapshot,frozen_evaluation))
        if not result['source_evaluation_unchanged']: result['suite_complete']=False
    # A changed input never inherits a valid end-to-end suite claim.
    final=intake.inspect(source,design_path)
    if not final['contract_ready'] or final.get('input_sha256')!=audit['input_sha256']:
        result['suite_complete']=False
        result['input_changed']=True
    _write_new(output/'summary.json',result)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ['input','evaluation','new_output']: parser.add_argument(name,type=Path)
    parser.add_argument('--seeds',type=int,nargs='+',default=[0,1,2])
    parser.add_argument('--wall-budget-s',type=float,default=600.)
    parser.add_argument('--design',type=Path)
    args=parser.parse_args()
    try: result=run_suite(args.input,args.evaluation,args.new_output,args.seeds,args.wall_budget_s,args.design)
    except (OSError,ValueError,TypeError,KeyError):
        print(json.dumps(dict(status='rejected',error='invalid_offline_suite'))); return 2
    print(json.dumps(result,indent=2,allow_nan=False)); return 0 if result['suite_complete'] else 2


if __name__=='__main__': raise SystemExit(main())
