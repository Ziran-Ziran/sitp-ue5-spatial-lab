"""Evaluation-only truth rebinding for a proven, unchanged RGB projection.

This command is never called by the estimator or sensor projection command.
It copies truth bytes unchanged only after checking both frozen sensor roots.
"""
import argparse
import hashlib
import json
from pathlib import Path

import continuous_slam_input as intake
from slam_evaluation import TRUTH, TOLERANCE_S, _pose, _require, _validate_truth


PROVENANCE={'schema_version','contract','operation','source_input_sha256','input_sha256',
            'source_modality','derived_modality','conversion','ground_truth_usage'}


def _json_rows(data):
    lines=data.splitlines()
    _require(all(line.strip() for line in lines),'invalid_projection_rows')
    return [intake.parse_json(line) for line in lines]


def project_truth(source_input, projection_package, source_evaluation, new_evaluation):
    raw=[Path(p).absolute() for p in [source_input,projection_package,source_evaluation,new_evaluation]]
    _require(not any(intake.linked(p) for p in raw),'unsafe_projection_path')
    source,package,evaluation,output=[p.resolve() for p in raw]
    _require(not output.exists() and all(not output.is_relative_to(p) and not p.is_relative_to(output)
        for p in [source,package,evaluation]),'new_separate_evaluation_required')
    _require(all(not a.is_relative_to(b) and not b.is_relative_to(a)
        for i,a in enumerate([source,package,evaluation]) for b in [source,package,evaluation][i+1:]),
        'projection_source_roots_must_be_separate')
    derived=package/'input'
    original=intake.inspect(source); projected=intake.inspect(derived)
    _require(original['contract_ready'] and projected['contract_ready'],'projection_input_not_ready')
    proof_bytes=intake.regular(package/'provenance.json',1024*1024)
    proof=intake.parse_json(proof_bytes)
    _require(intake.exact(proof,PROVENANCE) and type(proof['schema_version']) is int
        and proof['schema_version']==1 and proof['contract']=='sitp_sensor_derivation'
        and proof['operation']=='rgb_projection' and proof['derived_modality']=='rgb'
        and proof['conversion']=='drop_depth_no_image_or_clock_change' and proof['ground_truth_usage']=='none'
        and proof['source_input_sha256']==original['input_sha256']
        and proof['input_sha256']==projected['input_sha256']
        and proof['source_modality']==original['modality'],'invalid_sensor_projection_provenance')
    source_meta=intake.parse_json(intake.regular(source/'sequence.json',1024*1024))
    derived_meta=intake.parse_json(intake.regular(derived/'sequence.json',1024*1024))
    expected_meta=dict(source_meta,modality='rgb',depth=None)
    _require(derived_meta==expected_meta,'projection_changed_sensor_contract')
    source_rows=_json_rows(intake.regular(source/'frames.jsonl',64*1024*1024))
    derived_rows=_json_rows(intake.regular(derived/'frames.jsonl',64*1024*1024))
    expected_rows=[dict(row,depth_sha256=None,depth_t_sim_s=None) for row in source_rows]
    _require(derived_rows==expected_rows,'projection_changed_sensor_observations')
    metadata_bytes=intake.regular(evaluation/'evaluation.json',1024*1024)
    truth_bytes=intake.regular(evaluation/'truth.jsonl',128*1024*1024)
    metadata=intake.parse_json(metadata_bytes); _validate_truth(metadata,original)
    truths=_json_rows(truth_bytes)
    _require(len(truths)==len(source_rows),'incomplete_projection_truth')
    previous=None
    for i,row in enumerate(truths):
        _require(intake.exact(row,TRUTH) and type(row['frame_id']) is int and row['frame_id']==i,
                 'invalid_projection_truth_order')
        time=row['t_sensor_s']
        _require(intake.finite(time) and time>=0 and (previous is None or time>previous)
            and abs(time-source_rows[i]['t_sensor_s'])<=TOLERANCE_S+1e-12,'projection_truth_time_mismatch')
        previous=time
        if row['Twc'] is not None: _pose(row['Twc'])
    _require(intake.inspect(source).get('input_sha256')==original['input_sha256']
        and intake.inspect(derived).get('input_sha256')==projected['input_sha256'],
        'sensor_changed_during_truth_projection')
    _require(intake.regular(package/'provenance.json',len(proof_bytes))==proof_bytes
        and intake.regular(evaluation/'evaluation.json',len(metadata_bytes))==metadata_bytes
        and intake.regular(evaluation/'truth.jsonl',len(truth_bytes))==truth_bytes,
        'evaluation_changed_during_projection')
    new_meta=dict(metadata,input_sha256=projected['input_sha256'])
    output.mkdir()
    (output/'evaluation.json').write_text(json.dumps(new_meta,sort_keys=True)+'\n',encoding='utf-8',newline='\n')
    (output/'truth.jsonl').write_bytes(truth_bytes)
    record=dict(schema_version=1,contract='sitp_truth_projection',
        source_input_sha256=original['input_sha256'],input_sha256=projected['input_sha256'],
        original_truth_sha256=hashlib.sha256(truth_bytes).hexdigest(),
        sensor_derivation_sha256=hashlib.sha256(proof_bytes).hexdigest(),
        operation='rebind_input_identity_only_truth_bytes_unchanged')
    (output/'projection.json').write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8',newline='\n')
    return record


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ['source_input','projection_package','source_evaluation','new_evaluation']:
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    try: result=project_truth(args.source_input,args.projection_package,args.source_evaluation,args.new_evaluation)
    except (OSError,ValueError,TypeError,KeyError,OverflowError):
        print(json.dumps(dict(status='rejected',error='invalid_truth_projection'))); return 2
    print(json.dumps(result,indent=2)); return 0


if __name__=='__main__': raise SystemExit(main())
