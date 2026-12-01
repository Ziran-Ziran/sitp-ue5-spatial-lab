"""CPU ray-box controls and isolated evaluation evidence; never runs UE."""
from contextlib import redirect_stdout
import hashlib
import importlib
from io import StringIO
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import test_continuous_capture as fixtures


class BuiltinGeometryTests(unittest.TestCase):
    def setUp(self):
        f=fixtures.CaptureTests(); f.setUp(); self.addCleanup(f.doCleanups)
        self.fixture=f; self.input=f.root; self.raw=f.raw
        self.scene=self.input.parent/'scene.json'

    def tool(self): return importlib.import_module('builtin_control_geometry')

    def prepare(self):
        tool=self.tool()
        cpp=Path(tool.SOURCE)
        self.scene.write_text(json.dumps(dict(recipe=tool.RECIPE,
            source_and_direct_assets_sha256={str(cpp):hashlib.sha256(cpp.read_bytes()).hexdigest()})))
        f=self.fixture
        f.fixture.meta['scene_sha256']=hashlib.sha256(self.scene.read_bytes()).hexdigest()
        for i,row in enumerate(f.rows):
            row['ue_translation_cm']=[0,0,150]
            k=f.fixture.meta['calibration']
            boxes=tool.load_geometry(cpp)
            expected=tool.expected_depth_mm(k,row['ue_rotation'],row['ue_translation_cm'],boxes)
            p=self.input/'depth'/f'frame_{i:06}.png'
            cv2.imwrite(str(p),expected)
            f.fixture.rows[i]['depth_sha256']=f.sha(p)
        f.fixture.save()
        f.rawmeta.update(scene_sha256=f.fixture.meta['scene_sha256'],
            sequence_sha256=f.sha(self.input/'sequence.json'),frames_sha256=f.sha(self.input/'frames.jsonl'))
        f.save()

    def score(self, **kwargs): return self.tool().evaluate(self.input,self.raw,self.scene,**kwargs)

    def source_copy(self, directory, data=None):
        directory.mkdir(exist_ok=True)
        source=self.tool().SOURCE
        copy=directory/source.name
        copy.write_bytes(source.read_bytes() if data is None else data)
        return copy

    def test_entrypoint_exists(self):
        self.assertIsNotNone(importlib.util.find_spec('builtin_control_geometry'))

    def test_first_hit_is_optical_axis_parameter_not_euclidean_range(self):
        tool=self.tool()
        rays=np.array([[1,0,0],[1,.5,.5],[1,0,2]],float)
        depth=tool.ray_box_first_hit([0,0,0],rays,[200,-100,-100],[202,100,100])
        np.testing.assert_allclose(depth[:2],[200,200])
        self.assertTrue(np.isinf(depth[2]))
        reverse=tool.ray_box_first_hit([0,0,0],np.array([[-1,0,0.]]),[200,-1,-1],[202,1,1])
        self.assertTrue(np.isinf(reverse[0]))

    def test_parallel_inside_and_rotated_camera(self):
        tool=self.tool()
        boxes=[dict(center_cm=[0,201,150],scale=[16,.02,8])]
        k=dict(w=3,h=3,fx=2,fy=2,cx=1,cy=1)
        depth=tool.expected_depth_mm(k,[0,-1,0,1,0,0,0,0,1],[0,0,150],boxes)
        np.testing.assert_array_equal(depth,np.full((3,3),2000,np.uint16))
        with self.assertRaises(ValueError): tool.expected_depth_mm(k,[2,0,0,0,1,0,0,0,1],[0,0,0],boxes)

    def test_reads_eleven_cube_geometry_from_current_source(self):
        boxes=self.tool().load_geometry(self.tool().SOURCE)
        self.assertEqual(len(boxes),11)
        self.assertEqual(boxes[0]['center_cm'],[201,0,160])
        self.assertEqual(boxes[8]['center_cm'],[168,-169,167])
        self.assertEqual(boxes[-1]['scale'],[.3,.3,.4])

    def test_exact_fixture_reports_all_denominators_and_freezes_inputs(self):
        self.prepare()
        before={p:p.read_bytes() for root in [self.input,self.raw] for p in root.rglob('*') if p.is_file()}
        result=self.score()
        self.assertTrue(result['contract_ready'],result)
        self.assertTrue(result['geometry_provenance_verified'])
        self.assertFalse(result['calibration_accepted'])
        self.assertEqual(result['regions']['full']['mean_absolute_error_mm'],0)
        self.assertEqual(result['regions']['full']['scheduled_pixels'],4*8*6)
        self.assertEqual(result['regions']['interior']['selected_pixels']+
                         result['regions']['excluded_boundary_or_invalid']['selected_pixels'],4*8*6)
        self.assertEqual(before,{p:p.read_bytes() for p in before})

    def test_interior_mask_excludes_edges_invalid_and_nearby_depth_discontinuities(self):
        depth=np.full((9,12),2000,np.uint16); depth[:,6:]=1000
        mask=self.tool().interior_mask(depth)
        self.assertFalse(mask[0].any()); self.assertFalse(mask[:,0].any())
        self.assertFalse(mask[:,5:7].any())
        self.assertTrue(mask[3,3]); self.assertTrue(mask[3,9])

    def test_depth_mismatch_and_missing_actual_pixels_do_not_disappear(self):
        self.prepare()
        p=self.input/'depth/frame_000000.png'
        depth=cv2.imread(str(p),cv2.IMREAD_UNCHANGED); depth[:]=0
        cv2.imwrite(str(p),depth)
        f=self.fixture
        f.fixture.rows[0]['depth_sha256']=f.sha(p); f.fixture.save()
        f.rawmeta['frames_sha256']=f.sha(self.input/'frames.jsonl'); f.save()
        result=self.score(); region=result['regions']['full']
        self.assertGreater(region['expected_valid_actual_invalid'],0)
        self.assertLess(region['compared_pixels'],region['expected_valid_pixels'])

    def test_scene_binding_recipe_time_rotation_and_raw_hash_rejections(self):
        self.prepare()
        for mutation in ['scene','time','rotation','hash']:
            f=self.fixture; original=f.rows[0].copy(); original_meta=f.rawmeta.copy()
            scene_before=self.scene.read_bytes()
            if mutation=='scene': self.scene.write_bytes(scene_before+b' ')
            if mutation=='time': f.rows[0]['t_sensor_s']+=1e-6
            if mutation=='rotation': f.rows[0]['ue_rotation']=[2,0,0,0,1,0,0,0,1]
            if mutation=='hash': f.rawmeta['frames_sha256']='0'*64
            f.save()
            with self.subTest(mutation=mutation): self.assertFalse(self.score()['contract_ready'])
            f.rows[0]=original; f.rawmeta=original_meta; self.scene.write_bytes(scene_before); f.save()

    def test_old_source_hash_is_explicitly_unverified_exploratory_comparison(self):
        self.prepare()
        definition=json.loads(self.scene.read_bytes())
        definition['source_and_direct_assets_sha256']={str(self.tool().SOURCE):'0'*64}
        self.scene.write_text(json.dumps(definition))
        f=self.fixture
        f.fixture.meta['scene_sha256']=hashlib.sha256(self.scene.read_bytes()).hexdigest(); f.fixture.save()
        f.rawmeta.update(scene_sha256=f.fixture.meta['scene_sha256'],sequence_sha256=f.sha(self.input/'sequence.json')); f.save()
        result=self.score()
        self.assertTrue(result['contract_ready'],result)
        self.assertFalse(result['geometry_provenance_verified'])
        self.assertIn('capture_source_differs_from_current_geometry_reference',result['warnings'])

    def test_frozen_source_restores_provenance_after_checkout_changes(self):
        self.prepare()
        tool=self.tool()
        old=self.source_copy(self.input.parent/'frozen')
        current=self.source_copy(self.input.parent/'current',old.read_bytes()+b'\n// checkout changed\n')
        with patch.object(tool,'SOURCE',current):
            default=self.score()
            frozen=self.score(geometry_source=old)
        self.assertTrue(default['contract_ready'],default)
        self.assertFalse(default['geometry_provenance_verified'])
        self.assertEqual(default['geometry_source_kind'],'current_checkout')
        self.assertEqual(default['geometry_source_sha256'],self.fixture.sha(current))
        self.assertTrue(frozen['contract_ready'],frozen)
        self.assertTrue(frozen['geometry_provenance_verified'])
        self.assertEqual(frozen['geometry_source_kind'],'explicit_frozen_source')
        self.assertEqual(frozen['geometry_source_sha256'],self.fixture.sha(old))
        self.assertEqual(frozen['regions'],default['regions'])
        self.assertFalse(frozen['calibration_accepted'])
        self.assertNotIn(str(old),str(frozen))

    def test_different_frozen_source_hash_is_exploratory(self):
        self.prepare()
        data=self.tool().SOURCE.read_bytes()+b'\n// different snapshot\n'
        source=self.source_copy(self.input.parent/'frozen',data)
        result=self.score(geometry_source=source)
        self.assertTrue(result['contract_ready'],result)
        self.assertFalse(result['geometry_provenance_verified'])
        self.assertIn('capture_source_differs_from_explicit_frozen_geometry_reference',result['warnings'])

    def test_unrecognized_frozen_geometry_is_rejected(self):
        self.prepare()
        data=self.tool().SOURCE.read_bytes().replace(b'FVector(201,0,160)',b'FVector(202,0,160)')
        source=self.source_copy(self.input.parent/'frozen',data)
        result=self.score(geometry_source=source)
        self.assertFalse(result['contract_ready'])
        self.assertIn('unrecognized_builtin_geometry',result['errors'])

    def test_frozen_source_cannot_be_inside_inputs_or_raw(self):
        self.prepare()
        for root in [self.input,self.raw]:
            with self.subTest(root=root.name):
                copy=self.source_copy(root/'frozen')
                result=self.score(geometry_source=copy)
                self.assertFalse(result['contract_ready'])
                self.assertIn('geometry_source_inside_inputs',result['errors'])

    def source_alias(self, source):
        alias=self.input.parent/'source-alias'
        if os.name=='nt':
            completed=subprocess.run(['cmd','/c','mklink','/J',str(alias),str(source.parent)],capture_output=True)
            if completed.returncode: self.skipTest('junction creation unavailable')
            self.addCleanup(os.rmdir,alias)
        else:
            try:
                alias.symlink_to(source.parent,target_is_directory=True)
            except OSError:
                self.skipTest('symlink creation unavailable')
            self.addCleanup(alias.unlink)
        return alias/source.name

    def test_frozen_source_rejects_linked_ancestor(self):
        self.prepare()
        copy=self.source_copy(self.input.parent/'frozen')
        result=self.score(geometry_source=self.source_alias(copy))
        self.assertFalse(result['contract_ready'])
        self.assertIn('unsafe_geometry_path',result['errors'])

    def test_frozen_source_requires_expected_name_and_regular_bounded_file(self):
        self.prepare()
        source=self.tool().SOURCE
        wrong=self.input.parent/'wrong.cpp'
        wrong.write_bytes(source.read_bytes())
        result=self.score(geometry_source=wrong)
        self.assertIn('invalid_geometry_source_name',result['errors'])
        oversized=self.source_copy(self.input.parent/'oversized',b' '*((1024*1024)+1))
        directory=self.input.parent/source.name
        directory.mkdir()
        for invalid in [oversized,directory]:
            with self.subTest(path=invalid):
                result=self.score(geometry_source=invalid)
                self.assertFalse(result['contract_ready'])
                self.assertIn('unsafe_or_oversized_sensor_file',result['errors'])

    def test_frozen_source_mutation_during_comparison_is_rejected(self):
        self.prepare()
        copy=self.source_copy(self.input.parent/'frozen')
        tool=self.tool()
        original=tool.expected_depth_mm
        def mutate(*args,**kwargs):
            result=original(*args,**kwargs)
            copy.write_bytes(copy.read_bytes()+b'\n')
            return result
        with patch.object(tool,'expected_depth_mm',mutate):
            result=self.score(geometry_source=copy)
        self.assertFalse(result['contract_ready'])
        self.assertFalse(result['geometry_provenance_verified'])
        self.assertIn('artifacts_changed_during_evaluation',result['errors'])

    def test_raw_mutation_during_comparison_is_rejected(self):
        self.prepare(); tool=self.tool(); original=tool.expected_depth_mm
        def mutate(*args,**kwargs):
            result=original(*args,**kwargs)
            p=self.raw/'truth.jsonl'; p.write_bytes(p.read_bytes()+b'\n')
            return result
        with patch.object(tool,'expected_depth_mm',mutate):
            result=self.score()
        self.assertFalse(result['contract_ready'])

    def test_known_valid_depth_bias_remains_in_full_error_summary(self):
        self.prepare(); f=self.fixture
        p=self.input/'depth/frame_000000.png'
        values=cv2.imread(str(p),cv2.IMREAD_UNCHANGED)
        self.assertTrue((values>0).all())
        cv2.imwrite(str(p),values+17)
        f.fixture.rows[0]['depth_sha256']=f.sha(p); f.fixture.save()
        f.rawmeta['frames_sha256']=f.sha(self.input/'frames.jsonl'); f.save()
        result=self.score()
        self.assertEqual(result['regions']['full']['max_absolute_error_mm'],17)
        self.assertEqual(result['regions']['full']['mean_absolute_error_mm'],17/4)

    def test_cli_new_report_outside_artifacts_and_no_overwrite(self):
        self.prepare(); output=self.input.parent/'geometry-report.json'
        cmd=[sys.executable,self.tool().__file__,str(self.input),str(self.raw),
             '--scene-definition',str(self.scene),'--report',str(output)]
        completed=subprocess.run(cmd,capture_output=True)
        self.assertEqual(completed.returncode,0,completed.stderr)
        self.assertTrue(json.loads(completed.stdout)['contract_ready'])
        before=output.read_bytes()
        self.assertEqual(subprocess.run(cmd,capture_output=True).returncode,2)
        self.assertEqual(output.read_bytes(),before)
        cmd[-1]=str(self.raw/'report.json')
        self.assertEqual(subprocess.run(cmd,capture_output=True).returncode,2)
        self.assertFalse((self.raw/'report.json').exists())

    def test_cli_report_cannot_overwrite_frozen_source(self):
        self.prepare()
        copy=self.source_copy(self.input.parent/'frozen')
        before=copy.read_bytes()
        cmd=[sys.executable,self.tool().__file__,str(self.input),str(self.raw),
             '--scene-definition',str(self.scene),'--geometry-source',str(copy),'--report',str(copy)]
        completed=subprocess.run(cmd,capture_output=True)
        self.assertEqual(completed.returncode,2,completed.stderr)
        result=json.loads(completed.stdout)
        self.assertTrue(result['geometry_provenance_verified'])
        self.assertIn('report_path_unavailable_or_unsafe',result['errors'])
        self.assertEqual(copy.read_bytes(),before)

    def test_cli_report_rejects_linked_evidence_before_resolving_it(self):
        self.prepare()
        copy=self.source_copy(self.input.parent/'frozen')
        source=self.source_alias(copy)
        report=self.input.parent/'geometry-report.json'
        tool=self.tool()
        args=[tool.__file__,str(self.input),str(self.raw),'--scene-definition',str(self.scene),
              '--geometry-source',str(source),'--report',str(report)]
        original_resolve=Path.resolve
        def resolve(path,*args,**kwargs):
            self.assertNotEqual(path,source,'CLI resolved the rejected linked evidence path')
            return original_resolve(path,*args,**kwargs)
        stdout=StringIO()
        with patch.object(Path,'resolve',resolve), patch.object(sys,'argv',args), redirect_stdout(stdout):
            self.assertEqual(tool.main(),2)
        result=json.loads(stdout.getvalue())
        self.assertIn('unsafe_geometry_path',result['errors'])
        self.assertIn('report_path_unavailable_or_unsafe',result['errors'])
        self.assertFalse(report.exists())


if __name__=='__main__': unittest.main()
