"""Explicit RGB projection of a frozen sensor package; never opens truth.

The preprocessing audit may validate source depth, but the derived input has no
depth directory, depth values, truth or privileged metadata. Estimation receives
only the new input root. Provenance lives outside that sensor root.
"""
import argparse
import hashlib
import json
from pathlib import Path

import continuous_slam_input as intake


def derive_rgb(source, output):
    source=Path(source).absolute(); output=Path(output).absolute()
    if intake.linked(source) or intake.linked(output):
        raise ValueError('new_separate_output_required')
    source=source.resolve(); output=output.resolve()
    if (output.exists()
        or source==output or source in output.parents or output in source.parents):
        raise ValueError('new_separate_output_required')
    audit=intake.inspect(source)
    if not audit['contract_ready']: raise ValueError('source_sensor_contract_not_ready')
    meta=intake.parse_json(intake.regular(source/'sequence.json',1024*1024))
    rows=[intake.parse_json(line) for line in intake.regular(source/'frames.jsonl',64*1024*1024)
          .decode('utf-8').splitlines() if line.strip()]
    source_modality=meta['modality']; meta['modality']='rgb'; meta['depth']=None
    output.mkdir(); target=output/'input'; target.mkdir(); (target/'rgb').mkdir()
    for row in rows:
        row['depth_sha256']=row['depth_t_sim_s']=None
        if row['status']=='captured':
            name=f"frame_{row['frame_id']:06}.png"
            data=intake.regular(source/'rgb'/name,32*1024*1024)
            if hashlib.sha256(data).hexdigest()!=row['rgb_sha256']:
                raise ValueError('source_changed_during_projection')
            (target/'rgb'/name).write_bytes(data)
    (target/'sequence.json').write_text(json.dumps(meta,sort_keys=True,allow_nan=False)+'\n',
                                      encoding='utf-8',newline='\n')
    (target/'frames.jsonl').write_text(''.join(json.dumps(row,sort_keys=True,allow_nan=False)+'\n'
                                              for row in rows),encoding='utf-8',newline='\n')
    final_source=intake.inspect(source); derived=intake.inspect(target)
    if (not final_source['contract_ready'] or final_source.get('input_sha256')!=audit['input_sha256']
        or not derived['contract_ready']):
        raise ValueError('sensor_projection_verification_failed')
    provenance=dict(schema_version=1,contract='sitp_sensor_derivation',operation='rgb_projection',
        source_input_sha256=audit['input_sha256'],input_sha256=derived['input_sha256'],
        source_modality=source_modality,derived_modality='rgb',
        conversion='drop_depth_no_image_or_clock_change',ground_truth_usage='none')
    (output/'provenance.json').write_text(json.dumps(provenance,indent=2,allow_nan=False)+'\n',
                                         encoding='utf-8',newline='\n')
    return provenance


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path); parser.add_argument('new_output',type=Path)
    args=parser.parse_args()
    try: result=derive_rgb(args.source,args.new_output)
    except (OSError,ValueError,TypeError,KeyError):
        print(json.dumps(dict(status='rejected',error='invalid_source_or_output')))
        return 2
    print(json.dumps(result,indent=2)); return 0


if __name__=='__main__': raise SystemExit(main())
