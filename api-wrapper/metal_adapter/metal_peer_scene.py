"""Project the peer's padded link geometry into an active arm's MoveIt scene."""

import math
import xml.etree.ElementTree as ET
from itertools import product
from pathlib import Path

import numpy as np

from metal_benchmark import bench
from metal_operating_bounds import LeftJawOperatingBounds, _origin_transform, _rotation
from metal_wrist_camera_model import specification


LINKS = ('base_link', *(f'link{i}' for i in range(1, 7)),
         'gripper_base', 'link7', 'link8')
PEER_PADDING_M = .010
FOLDED_PADDING_M = .025


def full_gripper_vertices(vertices, reference_stroke_mm, link):
    """Enclose the installed symmetric prismatic jaws at every 0..80 mm stroke.

    Vertices are expressed in the jaw frame at the sampled reference stroke;
    the two endpoint clouds form a convex enclosure of all intermediate poses.
    """
    if link not in ('link7', 'link8') or not math.isfinite(reference_stroke_mm) or not 0 <= reference_stroke_mm <= 80:
        raise ValueError('Invalid jaw envelope reference')
    direction = 1 if link == 'link7' else -1
    shift = reference_stroke_mm / 2000
    return np.concatenate((vertices + [direction * shift, 0, 0],
                           vertices + [direction * (shift - .04), 0, 0]))


def scene_id(peer):
    return f'peer_{peer.arm}_{peer.source}'


def link_transforms(root, joint_positions):
    joints = {j.find('child').attrib['link']: j for j in root.findall('joint')}
    transforms = {'base_link': np.eye(4)}

    def transform(link):
        if link in transforms:
            return transforms[link]
        joint = joints[link]
        motion = np.eye(4)
        kind = joint.attrib['type']
        if kind != 'fixed':
            axis = np.fromstring(joint.find('axis').attrib['xyz'], sep=' ')
            mimic = joint.find('mimic')
            value = (float(mimic.get('multiplier', 1)) * joint_positions[mimic.attrib['joint']]
                     + float(mimic.get('offset', 0))) if mimic is not None else joint_positions[joint.attrib['name']]
            if kind == 'revolute':
                motion[:3, :3] = _rotation(axis, value)
            elif kind == 'prismatic':
                motion[:3, 3] = axis * value
            else:
                raise ValueError(f'Unsupported peer joint type: {kind}')
        origin = joint.find('origin')
        pose = np.eye(4) if origin is None else _origin_transform(origin)
        transforms[link] = transform(joint.find('parent').attrib['link']) @ pose @ motion
        return transforms[link]

    return {link: transform(link) for link in LINKS}


def stl_vertices(path):
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    if not count or len(data) != 84 + 50 * count:
        raise ValueError(f'Expected the installed binary STL: {path.name}')
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
    triangles = np.frombuffer(data, dtype=dtype, offset=84, count=count)
    return np.unique(triangles['vertices'].reshape(-1, 3).astype(float), axis=0)


def padded_hull(vertices, pad):
    from scipy.spatial import ConvexHull

    # A convex hull plus a cube of radius pad conservatively encloses the mesh
    # and its clearance. Meshes stay separate to preserve gaps between links.
    corners = np.array(list(product((-pad, pad), repeat=3)))
    boundary = vertices[ConvexHull(vertices).vertices]
    expanded = (boundary[:, None, :] + corners).reshape(-1, 3)
    hull = ConvexHull(expanded)
    boundary_indices = {old: new for new, old in enumerate(hull.vertices)}
    triangles = []
    for face, equation in zip(hull.simplices, hull.equations):
        a, b, c = expanded[face]
        if np.dot(np.cross(b-a, c-a), equation[:3]) < 0:
            face = face[::-1]
        triangles.append(tuple(boundary_indices[index] for index in face))
    return expanded[hull.vertices], triangles


def collision_pose(transform):
    from geometry_msgs.msg import Pose
    from scipy.spatial.transform import Rotation

    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, transform[:3, 3])
    q = Rotation.from_matrix(transform[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
    return pose


@bench.measure('Build peer collision geometry')
def peer_collision_object(peer, active_bounds, peer_frame):
    return PeerCollisionGeometry(peer, active_bounds, peer_frame).build(peer)


class PeerCollisionGeometry:
    def __init__(self, peer, active_bounds, peer_frame):
        from ament_index_python.packages import get_package_share_directory

        self.description = Path(get_package_share_directory('metal_description'))
        urdf = self.description / 'urdf' / 'metal_with_gripper.urdf'
        from metal_kinematic_model import select_model
        selected = select_model(peer_frame)
        self.model = ET.parse(selected.moveit_urdf or urdf).getroot()
        bounds = LeftJawOperatingBounds(peer_frame, selected.moveit_urdf or urdf)
        if bounds.arm != peer.arm:
            raise ValueError('Peer calibration is for the wrong arm')
        self.offsets = bounds.model_offsets_rad
        self.active_t_peer = np.linalg.inv(active_bounds.wood_t_base) @ bounds.wood_t_base
        self.camera = specification(peer_frame)
        self.object_id = scene_id(peer)
        self.folded = peer.source == 'fold_median'
        self.mesh_links = []

    def at_pose(self, peer):
        from moveit_msgs.msg import CollisionObject

        if scene_id(peer) != self.object_id:
            raise ValueError('Peer pose does not match collision geometry')
        positions = {f'joint{i}': value for i, value in
                     enumerate(np.asarray(peer.joints_rad) + self.offsets, 1)}
        positions['joint7'] = -peer.stroke_mm / 2000
        transforms = link_transforms(self.model, positions)
        obj = CollisionObject()
        obj.id = self.object_id
        obj.header.frame_id = 'base_link'
        obj.pose.orientation.w = 1.0
        obj.operation = CollisionObject.ADD
        obj.meshes = self.meshes
        obj.mesh_poses = [collision_pose(self.active_t_peer @ transforms[link])
                          for link in self.mesh_links]
        camera_t = np.eye(4)
        camera_t[:3, 3] = self.camera['center_link6_m']
        obj.primitives = self.primitives
        obj.primitive_poses = [
            collision_pose(self.active_t_peer @ transforms['link6'] @ camera_t)]
        return obj

    def build(self, peer, *, gripper_envelope=False):
        from geometry_msgs.msg import Point
        from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive

        pad = FOLDED_PADDING_M if self.folded else PEER_PADDING_M
        meshes = []
        self.mesh_links = []
        for link in LINKS:
            definition = self.model.find(f"link[@name='{link}']")
            collisions = definition.findall('collision')
            if not collisions:
                raise ValueError(f'Peer model is missing collision geometry for {link}')
            for collision in collisions:
                mesh = collision.find('geometry/mesh')
                if mesh is None or not mesh.attrib['filename'].startswith('package://metal_description/meshes/'):
                    raise ValueError(f'Unsupported peer collision mesh at {link}')
                path = self.description / 'meshes' / Path(mesh.attrib['filename']).name
                scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
                origin = collision.find('origin')
                geometry = np.eye(4) if origin is None else _origin_transform(origin)
                vertices = stl_vertices(path) * scale
                vertices = vertices @ geometry[:3, :3].T + geometry[:3, 3]
                if (self.folded or gripper_envelope) and link in ('link7', 'link8'):
                    # Unpowered or concurrently moving jaws may occupy the entire stroke.
                    vertices = full_gripper_vertices(vertices, peer.stroke_mm, link)
                vertices, triangles = padded_hull(vertices, pad)
                meshes.append(Mesh(
                    vertices=[Point(x=float(x), y=float(y), z=float(z)) for x, y, z in vertices],
                    triangles=[MeshTriangle(vertex_indices=list(face)) for face in triangles]))
                self.mesh_links.append(link)
        self.meshes = meshes
        self.primitives = [SolidPrimitive(
            type=SolidPrimitive.BOX,
            dimensions=[d + 2 * pad for d in self.camera['dimensions_m']])]
        return self.at_pose(peer)
