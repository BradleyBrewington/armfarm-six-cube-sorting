"""Read-only calibrated overhead pixel projection; no controller/planner calls.

Uses the saved Brown-Conrady camera and active wood-frame transforms already
consumed by the operator projection tool. Reports evidence, never calibration
qualification or physical task success.
"""
import hashlib
import json
import math
from pathlib import Path


def _finite(v):return type(v) in (int,float) and math.isfinite(v)


def document(path):
    path=Path(path)
    if not path.is_file() or path.stat().st_size>262144:
        raise ValueError('Bounded saved calibration required')
    raw=path.read_bytes()
    value=json.loads(raw,parse_constant=lambda _:(_ for _ in ()).throw(ValueError('Nonfinite calibration')))
    if type(value) is not dict:raise ValueError('Saved calibration object required')
    return value,hashlib.sha256(raw).hexdigest()


def image_size(raw):
    if type(raw) is not bytes or not raw.startswith(bytes([255,216])) or not raw.endswith(bytes([255,217])):
        raise ValueError('Complete JPEG required')
    offset=2
    while offset<len(raw)-3:
        if raw[offset]!=255:raise ValueError('Invalid JPEG header')
        while offset<len(raw) and raw[offset]==255:offset+=1
        marker=raw[offset];offset+=1
        if marker in (0xd8,0xd9):continue
        if marker==0xda:break
        length=int.from_bytes(raw[offset:offset+2],'big')
        if length<2 or offset+length>len(raw):raise ValueError('Invalid JPEG segment')
        if marker in (0xc0,0xc1,0xc2):
            height=int.from_bytes(raw[offset+3:offset+5],'big');width=int.from_bytes(raw[offset+5:offset+7],'big')
            if length<8 or not 1<=width<=8192 or not 1<=height<=8192:raise ValueError('Bounded JPEG dimensions required')
            return [width,height]
        offset+=length
    raise ValueError('Supported JPEG dimensions unavailable')


def _matrix(value,size):
    if (type(value) is not list or len(value)!=size or any(type(row) is not list or len(row)!=size for row in value)
            or any(not _finite(v) for row in value for v in row)):
        raise ValueError('Finite calibration matrix required')
    return value


def project(image,pixel,height_mm,intrinsics,frame):
    width,height=image_size(image)
    reference=intrinsics.get('image_size')
    if (type(reference) is not list or len(reference)!=2 or any(type(v) is not int or not 1<=v<=8192 for v in reference)
            or width*reference[1]!=height*reference[0]):
        raise ValueError('Frame dimensions do not match saved camera aspect ratio')
    if (type(pixel) is not list or len(pixel)!=2 or not all(map(_finite,pixel))
            or not 0<=pixel[0]<width or not 0<=pixel[1]<height or not _finite(height_mm) or not 0<=height_mm<=500):
        raise ValueError('Bounded pixel and explicit wood height plane required')
    k=_matrix(intrinsics.get('camera_matrix'),3)
    if k[0][0]<=0 or k[1][1]<=0 or k[1][0]!=0 or k[2]!=[0,0,1]:
        raise ValueError('Supported saved pinhole intrinsics required')
    distortion=intrinsics.get('distortion')
    if type(distortion) is list and len(distortion)==1 and type(distortion[0]) is list:distortion=distortion[0]
    if type(distortion) is not list or len(distortion)!=5 or not all(map(_finite,distortion)):
        raise ValueError('Saved five-coefficient Brown-Conrady distortion required')
    u=pixel[0]*reference[0]/width;v=pixel[1]*reference[1]/height
    yd=(v-k[1][2])/k[1][1];xd=(u-k[0][2]-k[0][1]*yd)/k[0][0]
    x,y=xd,yd;k1,k2,p1,p2,k3=distortion
    for _ in range(20):
        r2=x*x+y*y;radial=1+k1*r2+k2*r2*r2+k3*r2*r2*r2
        if not _finite(radial) or abs(radial)<1e-9:raise ValueError('Distortion inversion unavailable')
        dx=2*p1*x*y+p2*(r2+2*x*x);dy=p1*(r2+2*y*y)+2*p2*x*y
        x,y=(xd-dx)/radial,(yd-dy)/radial
        if not _finite(x) or not _finite(y):raise ValueError('Distortion inversion unavailable')
    r2=x*x+y*y;radial=1+k1*r2+k2*r2*r2+k3*r2*r2*r2
    residual=math.hypot((x*radial+2*p1*x*y+p2*(r2+2*x*x)-xd)*k[0][0],
        (y*radial+p1*(r2+2*y*y)+2*p2*x*y-yd)*k[1][1])
    if residual>.05:raise ValueError('Distortion inversion did not converge')
    transform=_matrix(frame.get('camera_T_wood'),4)
    if transform[3]!=[0,0,0,1]:raise ValueError('Rigid saved camera/wood transform required')
    rotation=[row[:3] for row in transform[:3]]
    if any(abs(sum(rotation[i][n]*rotation[j][n] for n in range(3))-(1 if i==j else 0))>1e-5 for i in range(3) for j in range(3)):
        raise ValueError('Saved camera rotation must be orthonormal')
    determinant=(rotation[0][0]*(rotation[1][1]*rotation[2][2]-rotation[1][2]*rotation[2][1])
        -rotation[0][1]*(rotation[1][0]*rotation[2][2]-rotation[1][2]*rotation[2][0])
        +rotation[0][2]*(rotation[1][0]*rotation[2][1]-rotation[1][1]*rotation[2][0]))
    if abs(determinant-1)>1e-5:raise ValueError('Saved camera rotation must be proper')
    origin=[-sum(rotation[j][i]*transform[j][3] for j in range(3)) for i in range(3)]
    ray=[x,y,1.];direction=[sum(rotation[j][i]*ray[j] for j in range(3)) for i in range(3)]
    if abs(direction[2])<1e-9:raise ValueError('Pixel ray is parallel to selected height plane')
    distance=(height_mm/1000-origin[2])/direction[2]
    if distance<=0:raise ValueError('Selected height plane is behind camera')
    point=[1000*(origin[i]+distance*direction[i]) for i in range(3)]
    if not all(map(_finite,point)):raise ValueError('Finite projected point unavailable')
    return dict(wood_xyz_mm=point,image_size=[width,height],pixel=list(pixel),height_mm=height_mm,
        coordinate_frame='wood',position_units='mm',query_kind='geometry_only',
        point_semantics='Pixel ray and caller-selected height plane intersection; not object detection, grasp pose or success verification.')


def calibration_evidence(intrinsics,frame,intrinsics_hash,frame_hash):
    metrics={}
    for source in (intrinsics.get('validation',{}),frame.get('validation',{})):
        if type(source) is not dict:continue
        for key in ('independent_dots_count','independent_dots_rms_xy_mm','independent_dots_max_xy_mm',
                    'heldout_mean_rms_px','validation_board_reprojection_rms_px','folded_rms_px'):
            if _finite(source.get(key)):metrics[key]=source[key]
    return dict(intrinsics_sha256=intrinsics_hash,active_frame_sha256=frame_hash,
        intrinsics_status=str(intrinsics.get('status','not_recorded'))[:500],active_frame_status=str(frame.get('status','not_recorded'))[:500],
        observed_validation_metrics=metrics,motion_validation_passed=frame.get('motion_validation_passed') if type(frame.get('motion_validation_passed')) is bool else None,
        guaranteed_error_bound_mm=None,qualification='Saved calibration and recorded validation evidence; no new qualification inferred.')


def projector(arm,*,root=None,intrinsics_path=None):
    from emma_joint_profile import ROOT
    base=Path(root) if root is not None else ROOT
    path=base/('camera-wood-frame-provisional.json' if arm=='left' else 'right-camera-wood-frame-provisional.json')
    intrinsics_path=Path(intrinsics_path) if intrinsics_path is not None else Path.home()/'armfarm-metal/camera-intrinsics-resume.json'
    def calculate(image,pixel,height_mm):
        intrinsics,ih=document(intrinsics_path);frame,fh=document(path)
        if frame.get('arm','left')!=arm or frame.get('frame')!='camera_wood':
            raise ValueError('Active calibration does not belong to selected arm/wood frame')
        result=project(image,pixel,height_mm,intrinsics,frame)
        result['calibration']=calibration_evidence(intrinsics,frame,ih,fh)
        if document(intrinsics_path)[1]!=ih or document(path)[1]!=fh:
            raise ValueError('Saved calibration changed during projection')
        return result
    return calculate
