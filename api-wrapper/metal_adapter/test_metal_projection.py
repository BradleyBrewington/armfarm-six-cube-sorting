"""Saved geometry and lease-bound projection only; no camera or controller I/O."""
import copy
from contextlib import closing
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from metal_projection import project,projector,calibration_evidence
import test_metal_rental_reads as fixtures
from protected_rental.gateway import read_result,validate,Problem


def jpeg(width=640,height=360):
    return bytes([255,216,255,192,0,17,8])+height.to_bytes(2,'big')+width.to_bytes(2,'big')+bytes([3,1,17,0,2,17,1,3,17,1,255,217])


def intrinsics():
    return dict(image_size=[1920,1080],camera_matrix=[[1000.,0.,960.],[0.,1000.,540.],[0.,0.,1.]],
        distortion=[0.,0.,0.,0.,0.],validation=dict(independent_dots_count=12,independent_dots_max_xy_mm=2.4))


def frame():
    return dict(frame='camera_wood',arm='left',camera_T_wood=[[1.,0.,0.,0.],[0.,-1.,0.,0.],[0.,0.,-1.,1.],[0.,0.,0.,1.]],
        status='Operator calibration evidence retained',motion_validation_passed=False)


class ProjectionTests(unittest.TestCase):
    def test_native_geometry_uses_physical_datum_not_fitted_model_base(self):
        from metal_armfarm_bridge import public_workspace_geometry
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            matrix=[[1,0,0,.9],[0,1,0,.8],[0,0,1,0],[0,0,0,1]]
            physical=copy.deepcopy(matrix);physical[0][3]=.1;physical[1][3]=.2
            path=root/'camera-wood-frame-provisional.json'
            path.write_text(json.dumps(dict(frame='camera_wood',arm='left',wood_T_left_base=matrix,physical_datum_wood_T_left_base=physical)))
            result=public_workspace_geometry('left',root)['workspace_geometry']
            self.assertEqual(result['j1_xy_mm'],[100.,200.])
            self.assertEqual(result['datum_kind'],'physical_datum')
            self.assertFalse(result['pixel_calibration_known'])
            path.write_text('{}')
            self.assertEqual(public_workspace_geometry('left',root),{})

    def test_resized_image_and_explicit_height_match_calibrated_ray(self):
        result=project(jpeg(),[420.,180.],30.,intrinsics(),frame())
        self.assertAlmostEqual(result['wood_xyz_mm'][0],291.)
        self.assertAlmostEqual(result['wood_xyz_mm'][1],0.)
        self.assertAlmostEqual(result['wood_xyz_mm'][2],30.)
        self.assertEqual(result['query_kind'],'geometry_only')
        evidence=calibration_evidence(intrinsics(),frame(),'a'*64,'b'*64)
        self.assertEqual(evidence['observed_validation_metrics']['independent_dots_max_xy_mm'],2.4)
        self.assertIsNone(evidence['guaranteed_error_bound_mm'])
        self.assertFalse(evidence['motion_validation_passed'])

    def test_invalid_geometry_or_pixel_never_falls_back_to_guessed_transform(self):
        for pixel,height in (([-1,0],0),([640,0],0),([320,180],501),([float('nan'),0],0)):
            with self.assertRaises(ValueError):
                project(jpeg(),pixel,height,intrinsics(),frame())
        with self.assertRaises(ValueError):
            project(jpeg(640,480),[100,100],0,intrinsics(),frame())
        bad=frame();bad['camera_T_wood'][0][0]=2.
        with self.assertRaises(ValueError):
            project(jpeg(),[320,180],0,intrinsics(),bad)

    def test_saved_active_files_are_not_overwritten_or_selected_by_client(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);cal=root/'camera-wood-frame-provisional.json';intr=root/'intrinsics.json'
            cal.write_text(json.dumps(frame()));intr.write_text(json.dumps(intrinsics()))
            before=(cal.read_bytes(),intr.read_bytes())
            result=projector('left',root=root,intrinsics_path=intr)(jpeg(),[320,180],0)
            self.assertEqual((cal.read_bytes(),intr.read_bytes()),before)
            self.assertEqual(result['calibration']['active_frame_sha256'],hashlib.sha256(before[0]).hexdigest())


class BoundProjectionTests(unittest.TestCase):
    setUp=fixtures.RecordedReadTests.setUp
    request=fixtures.RecordedReadTests.request
    frame=fixtures.RecordedReadTests.frame
    available_frame=fixtures.RecordedReadTests.available_frame
    def projection(self,token,**changes):
        request=dict(operation='project_pixel',arm='left',request_id='projection',camera_id='overhead',
            frame_id=token,pixel=[420.,180.],height_mm=30.)
        request.update(changes)
        def calculate(image,pixel,height):
            return dict(project(image,pixel,height,intrinsics(),frame()),calibration=calibration_evidence(intrinsics(),frame(),'a'*64,'b'*64))
        return request,self.reader.handle(request,self.context,expected=self.expected,load=self.load,
            guard=self.guard,qualify=self.qualify,projector=calculate)
    def test_projection_is_same_lease_frame_sha_and_public_shape(self):
        self.image=jpeg();packet=self.available_frame()
        request,result=self.projection(packet['frame_id'])
        public={key:value for key,value in request.items() if key!='arm'}
        validate(public);clean=read_result('project_pixel',result,public)
        self.assertEqual(clean['sha256'],packet['sha256'])
        self.assertEqual(clean['frame_id'],packet['frame_id'])
        self.assertNotIn('data_base64',clean)
        self.assertAlmostEqual(clean['wood_xyz_mm'][0],291.)
        self.context['generation']='successor'
        with self.assertRaises(ValueError):self.projection(packet['frame_id'])

    def test_expired_cached_receipt_and_forged_token_or_wrist_are_rejected(self):
        self.image=jpeg();packet=self.available_frame()
        for changes in ({'frame_id':'forged'},{'camera_id':'wrist_left'},{'pixel':[9000.,0.]},{'height_mm':float('inf')}):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                self.projection(packet['frame_id'],**changes)
        self.wall+=11.;self.mono+=11.
        with self.assertRaises(ValueError):self.projection(packet['frame_id'])

    def test_same_length_changed_jpeg_is_not_accepted_under_old_sha(self):
        import sqlite3
        self.image=jpeg();packet=self.available_frame()
        changed=bytearray(self.image);changed[16]=changed[16]^1
        with closing(sqlite3.connect(self.path)) as db:
            db.execute('UPDATE frames SET jpeg=?',(bytes(changed),))
            db.commit()
        with self.assertRaises(ValueError):self.projection(packet['frame_id'])
