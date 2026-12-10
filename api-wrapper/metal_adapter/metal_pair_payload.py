"""Registered conservative boxes for limited paired loaded-path qualification.

Registration is an operator/observation input, not validated by naming an ID.
Boxes must enclose the actual held object in link6 axes, including grasp offset.
This module never changes a gripper target and never exempts table contact.
"""
from contextlib import contextmanager
import math

PAYLOAD_PREFIX = 'pair_payload_'
FIELDS = {'kind', 'registration_id', 'center_link6_m', 'dimensions_m', 'uncertainty_m'}


def validate_payload(value):
    if not isinstance(value, dict) or set(value) != FIELDS or value.get('kind') != 'registered_box':
        raise ValueError('Supply the registered held-object bounding-box contract')
    identifier = value['registration_id']
    if not isinstance(identifier, str) or not identifier.strip() or len(identifier) > 256:
        raise ValueError('Payload requires a grasp-registration evidence identifier')
    center, dimensions, uncertainty = value['center_link6_m'], value['dimensions_m'], value['uncertainty_m']
    if (not isinstance(center, (list, tuple)) or len(center) != 3
            or not isinstance(dimensions, (list, tuple)) or len(dimensions) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in (*center, *dimensions))
            or any(abs(v) > .4 for v in center)
            or any(not .06 <= v <= .20 for v in dimensions)
            or type(uncertainty) not in (int, float) or not math.isfinite(uncertainty)
            or not .005 <= uncertainty <= .05):
        raise ValueError('Payload needs finite registered center, 60–200 mm bounds and 5–50 mm uncertainty')
    return dict(kind='registered_box', registration_id=identifier,
                center_link6_m=list(center), dimensions_m=list(dimensions), uncertainty_m=uncertainty)


def require_registered_load(member):
    payload = member.get('payload')
    if payload is not None:
        validate_payload(payload)
        if member.get('start_state') != 'holding':
            raise ValueError('Loaded paired paths require holding starts without parked contact exemptions')
        return
    stroke = member['fixed_stroke_mm']
    bounds = member.get('gripper_stroke_bounds_mm') or [stroke, stroke]
    if (type(stroke) not in (int, float) or not math.isfinite(stroke)
            or len(bounds) != 2 or not 78 <= bounds[0] <= stroke <= bounds[1] <= 80):
        raise ValueError('A possibly loaded gripper requires registered payload bounds; payloadless pairs require an open gripper and separate visual empty verification')


def inflated_dimensions(payload):
    value = validate_payload(payload)
    return [v + 2 * value['uncertainty_m'] for v in value['dimensions_m']]


def verify_payload_scene(guard, world, attached):
    guard._pair_payload_world = world
    expected = getattr(guard, '_pair_payload', None)
    ids = {name for name in (*world, *attached) if name.startswith(PAYLOAD_PREFIX)}
    if expected is None:
        if ids:
            raise RuntimeError('Unexpected stale paired-payload collision object')
        return
    name, payload = expected
    if ids != {name} or name in world or name not in attached:
        raise RuntimeError('Paired payload missing or duplicated in the collision scene')
    obj = attached[name]
    if (obj.link_name != 'link6' or obj.object.header.frame_id != 'link6'
            or set(obj.touch_links) != {'link6', 'link7', 'link8'}
            or obj.object.meshes or obj.object.mesh_poses or obj.object.planes or obj.object.plane_poses
            or len(obj.object.primitives) != 1 or len(obj.object.primitive_poses) != 1
            or obj.object.primitives[0].type != 1
            or len(obj.object.primitives[0].dimensions) != 3
            or any(not math.isfinite(a) or abs(a-b) > 1e-9 for a,b in
                   zip(obj.object.primitives[0].dimensions,inflated_dimensions(payload)))):
        raise RuntimeError('Paired payload collision shape or touch links changed')
    pose = obj.object.primitive_poses[0]
    if (any(abs(a-b) > 1e-9 for a,b in zip((pose.position.x,pose.position.y,pose.position.z),
                                         payload['center_link6_m']))
            or any(abs(v) > 1e-9 for v in (pose.orientation.x,pose.orientation.y,pose.orientation.z))
            or abs(pose.orientation.w - 1.) > 1e-9):
        raise RuntimeError('Paired payload registration changed in the scene')


@contextmanager
def payload_scope(guard, payload):
    if payload is None:
        yield
        return
    payload = validate_payload(payload)
    if getattr(guard, 'can_attached', False) or getattr(guard, '_pair_payload', None) is not None:
        raise ValueError('A different payload is already attached')
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
    from shape_msgs.msg import SolidPrimitive
    guard.verify_scene()
    name = PAYLOAD_PREFIX + guard.bounds.arm
    held = AttachedCollisionObject()
    held.link_name = 'link6'; held.object.header.frame_id = 'link6'; held.object.id = name
    held.object.operation = CollisionObject.ADD
    held.touch_links = ['link6', 'link7', 'link8']
    primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=inflated_dimensions(payload))
    pose = Pose(); pose.orientation.w = 1.
    pose.position.x, pose.position.y, pose.position.z = payload['center_link6_m']
    held.object.primitives = [primitive]; held.object.primitive_poses = [pose]
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.robot_state.attached_collision_objects = [held]
    if not guard._call(guard.apply_client, guard.apply_request_type.Request(scene=scene)).success:
        raise RuntimeError('MoveIt rejected registered payload attachment')
    guard._pair_payload = (name, payload)
    try:
        guard.verify_scene()
        yield
    finally:
        # Detaching in MoveIt also adds a world object: remove both representations.
        held.object.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True); scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [held]
        if not guard._call(guard.apply_client, guard.apply_request_type.Request(scene=scene)).success:
            raise RuntimeError('MoveIt failed to remove paired payload attachment')
        cleanup = PlanningScene(is_diff=True)
        duplicate = CollisionObject(); duplicate.header.frame_id = 'base_link'
        duplicate.id = name; duplicate.operation = CollisionObject.REMOVE
        cleanup.world.collision_objects = [duplicate]
        if not guard._call(guard.apply_client, guard.apply_request_type.Request(scene=cleanup)).success:
            raise RuntimeError('MoveIt failed to remove detached paired payload')
        guard._pair_payload = None
        guard.verify_scene()


def _pose_matrix(pose):
    import numpy as np
    from scipy.spatial.transform import Rotation
    q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    xyz = [pose.position.x, pose.position.y, pose.position.z]
    if not all(math.isfinite(v) for v in (*q, *xyz)) or abs(sum(v*v for v in q)-1) > 1e-6:
        raise ValueError('Invalid fixture pose')
    result = np.eye(4)
    result[:3,:3] = Rotation.from_quat(q).as_matrix()
    result[:3,3] = xyz
    return result


def fixture_boxes(world, wood_t_base, peer_object):
    """Conservatively bound the commissioned fixture geometry in wood axes."""
    import numpy as np
    from metal_pair_clearance import corners
    result = []
    for name, obj in world.items():
        if name == peer_object:
            continue  # Independently progressing peer and its payload are screened separately.
        if name.startswith(PAYLOAD_PREFIX) or obj.header.frame_id != 'base_link' or obj.planes:
            raise ValueError('Unsupported or duplicate payload fixture geometry: '+name)
        if len(obj.primitives) != len(obj.primitive_poses) or len(obj.meshes) != len(obj.mesh_poses):
            raise ValueError('Incomplete fixture poses: '+name)
        shapes = []
        for primitive, pose in zip(obj.primitives, obj.primitive_poses):
            d = list(primitive.dimensions)
            if not d or any(not math.isfinite(v) or v <= 0 for v in d):
                raise ValueError('Invalid fixture dimensions: '+name)
            if primitive.type == 1 and len(d) == 3:
                half = np.array(d)/2
            elif primitive.type == 2 and len(d) == 1:
                half = np.repeat(d[0], 3)
            elif primitive.type in (3,4) and len(d) == 2:
                half = np.array([d[1],d[1],d[0]/2])
            else:
                raise ValueError('Unsupported fixture primitive: '+name)
            shapes.append((corners(-half,half),pose))
        for mesh, pose in zip(obj.meshes,obj.mesh_poses):
            vertices = np.array([[v.x,v.y,v.z] for v in mesh.vertices])
            if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices) or not np.isfinite(vertices).all():
                raise ValueError('Invalid fixture mesh: '+name)
            shapes.append((vertices,pose))
        if not shapes:
            raise ValueError('Fixture has no checked geometry: '+name)
        for vertices, pose in shapes:
            transform = wood_t_base @ _pose_matrix(pose)
            points = vertices @ transform[:3,:3].T + transform[:3,3]
            result.append((name, points.min(axis=0), points.max(axis=0)))
    return result


def check_payload_route(guard, member, route):
    """Screen payload tracking sweep vs fixtures and its own non-touch geometry."""
    payload = member.get('payload')
    if payload is None:
        return
    import numpy as np
    from metal_pair_clearance import ArmSweep, path_sweeps
    from metal_pair_coordinator import CheckedPath
    from metal_pair_preview import subdivide
    if member['start_state'] != 'holding':
        raise ValueError('Payload screening does not permit parked contact exemptions')
    guard.verify_scene()
    if getattr(guard, '_pair_payload', None) is None:
        raise RuntimeError('Payload must be attached before checking its swept bounds')
    checked = CheckedPath(route, member['joint_margin_rad'], member['fixed_stroke_mm'],
                          member.get('gripper_stroke_bounds_mm'))
    fixtures = fixture_boxes(guard._pair_payload_world, guard.bounds.wood_t_base, guard.peer_object)
    path = subdivide(route)
    for stroke in sorted(set(checked.stroke_bounds)):
        model = ArmSweep(guard.bounds.arm, guard.frame_path, stroke, payload)
        sweeps = path_sweeps(model,path,joint_margin_rad=member['joint_margin_rad'],
                            linear_margin_m=member['linear_margin_m'])
        for sweep in sweeps:
            index = sweep.names.index('held_registered_box')
            low, high = sweep.low[index], sweep.high[index]
            for name, other_low, other_high in fixtures:
                if np.all(low <= other_high) and np.all(other_low <= high):
                    raise ValueError('Tracked payload sweep may touch fixture '+name)
            for n, name in enumerate(sweep.names):
                if name in ('held_registered_box','link6','link7','link8'):
                    continue
                if np.all(low <= sweep.high[n]) and np.all(sweep.low[n] <= high):
                    raise ValueError('Tracked payload sweep may touch own '+name)
