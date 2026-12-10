"""Fail-closed MoveIt swept-route and jaw-tip operating-bound checks."""

from emma_joint_profile import check_joint_limits
from metal_benchmark import bench
import numpy as np
import json
from pathlib import Path
import math
import os
import re

from metal_operating_bounds import LeftJawOperatingBounds
from metal_peer_scene import LINKS, PeerCollisionGeometry, peer_collision_object, scene_id
from metal_peer_state import PeerPose, other_arm
from metal_wrist_camera_model import specification


HIGH_QUALITY_STEP_DEG = .25
CAMERA_TABLE_CLEARANCE_MM = 10.0


class CameraTableClearanceRejected(ValueError):
    """A proposed pose is too close; this is not itself a hardware failure."""


class OperatingBoundRejected(ValueError):
    """A proposed route exceeds a configured finite workspace limit."""


def check_camera_table_clearance(bounds, joints_rad, camera):
    """Keep the padded housing above wood Z=0 using the controller's own FK.

    This operating clearance supplements the existing camera padding and
    MoveIt checks. It does not change measured geometry or calibration.
    """
    transform = np.asarray(bounds.link6_transform_wood(joints_rad), dtype=float)
    center = np.asarray(camera['center_link6_m'], dtype=float)
    dimensions = np.asarray(camera['dimensions_m'], dtype=float)
    if (transform.shape != (4, 4) or center.shape != (3,) or dimensions.shape != (3,) or
            not np.isfinite(transform).all() or not np.isfinite(center).all() or
            not np.isfinite(dimensions).all() or np.any(dimensions <= 0)):
        raise ValueError('Invalid wrist-camera clearance geometry')
    # Lowest of all eight oriented-box corners; the center alone is insufficient.
    minimum_z_mm = 1000 * (transform[2, :3] @ center + transform[2, 3] -
                           np.abs(transform[2, :3]) @ (dimensions / 2))
    if minimum_z_mm < CAMERA_TABLE_CLEARANCE_MM:
        raise CameraTableClearanceRejected(f'Wrist-camera/table clearance {minimum_z_mm:.1f} mm is below '
                         f'{CAMERA_TABLE_CLEARANCE_MM:.1f} mm operating minimum '
                         '(padded housing, controller FK).')
    return float(minimum_z_mm)


class RouteCollision(RuntimeError):
    def __init__(self, joints_rad, contacts):
        self.contacts = contacts
        super().__init__('Collision or joint-limit check rejected route at '
                         f'{[round(math.degrees(v), 2) for v in joints_rad]} deg: {contacts}')


def allow_mount_contact(matrix):
    """The fixed base is bolted to the table. Preserve every other pair."""
    from moveit_msgs.msg import AllowedCollisionEntry

    for name in ('base_link', 'wood_table'):
        if name not in matrix.entry_names:
            matrix.entry_names.append(name)
            for row in matrix.entry_values:
                row.enabled.append(False)
            matrix.entry_values.append(AllowedCollisionEntry(
                enabled=[False] * len(matrix.entry_names)))
    base = matrix.entry_names.index('base_link')
    table = matrix.entry_names.index('wood_table')
    matrix.entry_values[base].enabled[table] = True
    matrix.entry_values[table].enabled[base] = True
    return matrix


class MotionRouteGuard:
    def __init__(self, frame_path, urdf_path, max_step_deg=HIGH_QUALITY_STEP_DEG,
                 station_lease=None, *, offline_peer=None):
        import rclpy
        from moveit_msgs.msg import PlanningSceneComponents
        from moveit_msgs.msg import PlanningScene
        from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity

        self.rclpy = rclpy
        self.frame_path = Path(frame_path)
        self.max_step_rad = math.radians(max_step_deg)
        if not math.isfinite(self.max_step_rad) or self.max_step_rad <= 0:
            raise ValueError('Invalid route sample step')
        self.bounds = LeftJawOperatingBounds(frame_path, urdf_path)
        self.camera_spec = specification(frame_path)
        frame = json.loads(Path(frame_path).read_text())
        self.wrist_object = frame.get('wrist_collision_object',
            'right_wrist_tag' if self.bounds.arm == 'right' else 'left_wrist_camera_housing')
        self.station_lease = station_lease
        peer_arm = other_arm(self.bounds.arm)
        peer_fixture = os.environ.get('METAL_OFFLINE_PEER_POSE')
        if offline_peer is not None and (station_lease is not None or offline_peer.source != 'offline'):
            raise ValueError('Moving peer geometry is available only for offline checks')
        peer = (offline_peer if offline_peer is not None else
                station_lease.pose if station_lease else
                PeerPose.offline(peer_fixture, peer_arm) if peer_fixture else PeerPose.folded(peer_arm))
        if peer.arm != peer_arm:
            raise ValueError('Collision peer is for the wrong arm')
        peer_frame_name = ('right-camera-wood-frame-provisional.json' if peer_arm == 'right'
                           else 'camera-wood-frame-provisional.json')
        self.peer = peer
        self.peer_gripper_envelope = False
        self.peer_object = scene_id(peer)
        peer_frame = Path(frame_path).with_name(peer_frame_name)
        self.paired_geometry = PeerCollisionGeometry(peer, self.bounds, peer_frame)
        model = self.paired_geometry.build(peer)
        rclpy.init()
        self.node = rclpy.create_node('metal_live_motion_route_guard')
        self.model_verify_client = None
        from metal_kinematic_model import select_model, robot_model_digest
        selected = select_model(frame_path)
        if selected.calibrated:
            from rcl_interfaces.srv import GetParameters
            self.model_parameter_request = GetParameters.Request
            self.expected_robot_model_digest = robot_model_digest(selected.moveit_urdf.read_bytes())
            self.model_verify_client = self.node.create_client(GetParameters, '/move_group/get_parameters')
            if not self.model_verify_client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Cannot verify the loaded calibrated collision model')
        self.scene_client = self.node.create_client(GetPlanningScene, '/get_planning_scene')
        self.validity_client = self.node.create_client(GetStateValidity, '/check_state_validity')
        if not self.scene_client.wait_for_service(timeout_sec=5):
            raise RuntimeError('MoveIt planning scene unavailable; arm motion locked')
        if not self.validity_client.wait_for_service(timeout_sec=5):
            raise RuntimeError('MoveIt state validity unavailable; arm motion locked')
        self.scene_components = PlanningSceneComponents
        self.scene_request_type = GetPlanningScene
        self.validity_request_type = GetStateValidity
        self.apply_request_type = ApplyPlanningScene
        self.can_attached = False
        self.apply_client = self.node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        if not self.apply_client.wait_for_service(timeout_sec=5):
            raise RuntimeError('MoveIt peer collision scene update unavailable')
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [model]
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        matrix = self._call(self.scene_client, request).scene.allowed_collision_matrix
        scene.allowed_collision_matrix = allow_mount_contact(matrix)
        if not self._call(self.apply_client, ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError('MoveIt rejected peer collision geometry')
        self.verify_scene()

    def refresh_peer(self):
        """Update this arm's isolated MoveIt scene at a serialized command boundary."""
        if self.station_lease is None:
            return
        self.station_lease.check()
        peer = self.station_lease.pose
        envelope = self.station_lease.gripper_envelope
        if peer == self.peer and envelope == self.peer_gripper_envelope:
            return
        from moveit_msgs.msg import PlanningScene

        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [self.paired_geometry.build(peer, gripper_envelope=envelope)]
        request = self.apply_request_type.Request(scene=scene)
        if not self._call(self.apply_client, request).success:
            raise RuntimeError('MoveIt rejected the fresh peer collision pose')
        self.peer = peer
        self.peer_gripper_envelope = envelope
        self.verify_scene()

    def check_paired_sample(self, joints_rad, stroke_mm, peer, *, fold_release_origin=None):
        from moveit_msgs.msg import PlanningScene

        if self.station_lease is not None or self.can_attached:
            raise RuntimeError('Paired collision checks require an empty offline scene')
        if peer != self.peer:
            scene = PlanningScene(is_diff=True)
            # Replace the object so every link pose is updated in MoveIt Humble.
            scene.world.collision_objects = [self.paired_geometry.at_pose(peer)]
            request = self.apply_request_type.Request(scene=scene)
            if not self._call(self.apply_client, request).success:
                raise RuntimeError('MoveIt rejected the synchronized peer pose')
            self.peer = peer
        return self._check_state(joints_rad, stroke_mm, fold_release_origin=fold_release_origin)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()

    def check_camera_table(self, joints_rad):
        return check_camera_table_clearance(self.bounds, joints_rad, self.camera_spec)

    def _call(self, client, request, timeout=5):
        future = client.call_async(request)
        self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        response = future.result()
        if response is None:
            raise RuntimeError('MoveIt safety check timed out; arm motion locked')
        return response

    @bench.measure('Verify planning scene')
    def verify_scene(self):
        if getattr(self, 'model_verify_client', None) is not None:
            from metal_kinematic_model import robot_model_digest
            request = self.model_parameter_request()
            request.names = ['robot_description']
            response = self._call(self.model_verify_client, request)
            if (len(response.values) != 1 or not response.values[0].string_value or
                    robot_model_digest(response.values[0].string_value) != self.expected_robot_model_digest):
                raise RuntimeError('Loaded collision model does not match this arm calibration')
        if self.station_lease is not None:
            self.station_lease.check()
        request = self.scene_request_type.Request()
        request.components.components = (self.scene_components.WORLD_OBJECT_GEOMETRY |
                                          self.scene_components.ROBOT_STATE_ATTACHED_OBJECTS)
        scene = self._call(self.scene_client, request).scene
        world = {obj.id: obj for obj in scene.world.collision_objects}
        attached = {obj.object.id: obj for obj in
                    scene.robot_state.attached_collision_objects}
        from metal_pair_payload import verify_payload_scene
        verify_payload_scene(self, world, attached)
        required = {'wood_table', 'camera_pole', 'overhead_camera_envelope', self.peer_object}
        required.update(filter(None, os.environ.get('METAL_REQUIRED_WORLD_OBJECTS', '').split(',')))
        if self.can_attached:
            required.discard('epoxy_can')
        missing = required - set(world)
        if missing or self.wrist_object not in attached:
            raise RuntimeError(f'Collision scene incomplete: world {sorted(missing)}, '
                               f'wrist attached {self.wrist_object in attached}')
        if attached[self.wrist_object].link_name != 'link6':
            raise RuntimeError('Wrist camera attached to unexpected link')
        peer = world[self.peer_object]
        if getattr(self, 'peer_gripper_envelope', False) and peer.meshes != self.paired_geometry.meshes:
            raise RuntimeError('Concurrent peer jaw envelope is missing or changed')
        if len(peer.meshes) < len(LINKS) or len(peer.primitives) != 1:
            raise RuntimeError('Peer collision scene lacks links, jaws, or wrist camera')
        if self.can_attached and ('epoxy_can_held' not in attached or
                                  'epoxy_can' in world):
            raise RuntimeError('Held can is missing or still present as a world object')
        if not self.can_attached and ('epoxy_can_held' in world or 'epoxy_can_held' in attached):
            raise RuntimeError('Duplicate held-can collision object in detached scene')
        self.scene_ids = sorted(world) + sorted(attached)
        self.world_ids = sorted(world)
        self.attached_ids = sorted(attached)

    @bench.measure('Transfer payload in scene (inclusive)')
    def set_can_attached(self, attached, joints_rad, x_mm=-317.5,
                         y_mm=-166.0, body_height_mm=160.0,
                         cloth_height_mm=3.0, radius_mm=33.3):
        """Transfer a stationary can between the world and the gripper scene."""
        import numpy as np
        from scipy.spatial.transform import Rotation
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject,
                                     PlanningScene)
        from moveit_msgs.srv import ApplyPlanningScene
        from shape_msgs.msg import SolidPrimitive

        if self.can_attached == attached:
            raise RuntimeError('Can collision attachment is already in requested state')
        if not all(math.isfinite(v) for v in
                   (x_mm, y_mm, body_height_mm, cloth_height_mm, radius_mm)):
            raise ValueError('Invalid can dimensions or location')
        if not (150 <= body_height_mm <= 170 and 0 <= cloth_height_mm <= 5 and
                30 <= radius_mm <= 35):
            raise ValueError('Can outside measured dimensions')
        self.verify_scene()
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        world = CollisionObject()
        world.header.frame_id = 'base_link'
        world.id = 'epoxy_can'
        held = AttachedCollisionObject()
        held.link_name = 'link6'
        held.object.header.frame_id = 'link6'
        held.object.id = 'epoxy_can_held'
        if attached:
            world.operation = CollisionObject.REMOVE
            held.object.operation = CollisionObject.ADD
            can_wood = np.eye(4)
            can_wood[:3, 3] = [x_mm/1000, y_mm/1000,
                                (cloth_height_mm + body_height_mm/2)/1000]
            link6_wood = np.linalg.inv(self.bounds.link6_transform_wood(joints_rad))
            can_link6 = link6_wood @ can_wood
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.CYLINDER
            primitive.dimensions = [body_height_mm/1000, radius_mm/1000]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, can_link6[:3, 3])
            q = Rotation.from_matrix(can_link6[:3, :3]).as_quat()
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
            held.object.primitives = [primitive]
            held.object.primitive_poses = [pose]
            held.touch_links = ['link6', 'link7', 'link8']
        else:
            held.object.operation = CollisionObject.REMOVE
            world.operation = CollisionObject.ADD
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.CYLINDER
            primitive.dimensions = [(body_height_mm + cloth_height_mm)/1000,
                                    radius_mm/1000]
            base_wood = np.linalg.inv(self.bounds.wood_t_base)
            center = base_wood @ np.array([x_mm/1000, y_mm/1000,
                                            (body_height_mm + cloth_height_mm)/2000, 1.0])
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, center[:3])
            q = Rotation.from_matrix(base_wood[:3, :3]).as_quat()
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
            world.primitives = [primitive]
            world.primitive_poses = [pose]
        scene.world.collision_objects = [world]
        scene.robot_state.attached_collision_objects = [held]
        client = self.node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('Planning-scene update unavailable')
        response = self._call(client, ApplyPlanningScene.Request(scene=scene))
        if not response.success:
            raise RuntimeError('Planning scene rejected can transfer')
        if not attached:
            # MoveIt detaches an attached body into the world under its old ID.
            duplicate = CollisionObject()
            duplicate.header.frame_id = 'base_link'
            duplicate.id = 'epoxy_can_held'
            duplicate.operation = CollisionObject.REMOVE
            cleanup = PlanningScene(is_diff=True)
            cleanup.world.collision_objects = [duplicate]
            response = self._call(client, ApplyPlanningScene.Request(scene=cleanup))
            if not response.success:
                raise RuntimeError('Could not remove the detached duplicate can')
        self.can_attached = attached
        self.verify_scene()

    @bench.measure('Full route check (inclusive)')
    def check_route(self, waypoints_rad, gripper_stroke_mm=0.0,
                    allow_initial_gripper_can_contact=False,
                    fold_release_origin=None, measured_fold_settle=False, gripper_stroke_bounds_mm=None):
        if gripper_stroke_bounds_mm is not None:
            bounds = gripper_stroke_bounds_mm
            if (not isinstance(bounds, (list, tuple)) or len(bounds) != 2
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in bounds)
                    or not 0 <= bounds[0] <= gripper_stroke_mm <= bounds[1] <= 80):
                raise ValueError('Invalid paired gripper stroke bounds')
            count = max(1, math.ceil(bounds[1]-bounds[0]))
            return sum(self.check_route(waypoints_rad, bounds[0]+(bounds[1]-bounds[0])*i/count,
                       allow_initial_gripper_can_contact, fold_release_origin, measured_fold_settle)
                       for i in range(count+1))
        if not waypoints_rad:
            return 0
        if not math.isfinite(gripper_stroke_mm) or not 0 <= gripper_stroke_mm <= 80:
            raise ValueError('Gripper stroke for collision check must be 0..80 mm')
        if measured_fold_settle:
            # This is a post-motion observation, never a planning exemption.
            # The measured rest must meet the same 2 degree endpoint tolerance
            # used by the worker before its known support contact is accepted.
            endpoint = waypoints_rad[-1]
            if (fold_release_origin is None or len(endpoint) != 6 or
                    len(fold_release_origin) != 6 or
                    not all(math.isfinite(v) for v in endpoint + list(fold_release_origin)) or
                    any(abs(math.degrees(a-b)) > 2 for a, b in
                        zip(endpoint, fold_release_origin))):
                raise ValueError('Measured fold settle requires a reached rest endpoint')
        self.verify_scene()
        checked = 0
        clear = 0
        for segment, (start, end) in enumerate(zip(waypoints_rad, waypoints_rad[1:])):
            if (len(start) != 6 or len(end) != 6 or
                    not all(math.isfinite(v) for v in start + end)):
                raise ValueError('Route requires six finite joints at each waypoint')
            count = max(1, math.ceil(max(abs(b-a) for a, b in zip(start, end)) /
                                     self.max_step_rad))
            for index in range(count + 1):
                if segment and index == 0:
                    continue
                q = [a + (b-a)*index/count for a, b in zip(start, end)]
                exempt = self._check_state(q, gripper_stroke_mm,
                                           allow_initial_gripper_can_contact and segment == 0 and index == 0,
                                           fold_release_origin=fold_release_origin,
                                           measured_fold_settle=measured_fold_settle)
                clear += not exempt
                checked += 1
        if len(waypoints_rad) == 1:
            exempt = self._check_state(waypoints_rad[0], gripper_stroke_mm,
                                       fold_release_origin=fold_release_origin,
                                       measured_fold_settle=measured_fold_settle)
            clear += not exempt
            checked = 1
        if fold_release_origin is not None and not clear:
            raise RuntimeError('Fold release route never reaches a collision-free sample')
        return checked

    @staticmethod
    def _fold_release_contact(q, origin, contacts, measured_fold_settle=False):
        """Permit only the known modeled link1/link5 contact while J3 opens the fold."""
        tolerance = 2. if measured_fold_settle else .5
        minimum_j3 = -2. if measured_fold_settle else -.25
        if (len(origin) != 6 or
                any(abs(math.degrees(q[i] - origin[i])) > tolerance for i in (0, 1, 3, 4, 5)) or
                not minimum_j3 <= math.degrees(q[2] - origin[2]) <= 10.25):
            return False
        return bool(contacts) and all(
            frozenset((c.contact_body_1, c.contact_body_2)) == frozenset(('link1', 'link5'))
            for c in contacts)

    @staticmethod
    def _only_shallow_gripper_can_contact(contacts):
        return (MotionRouteGuard._only_gripper_can_contact(contacts) and
                all(math.isfinite(c.depth) and 0 <= c.depth <= .0005 for c in contacts))

    @staticmethod
    def _only_gripper_can_contact(contacts):
        if not contacts:
            return False
        allowed = {frozenset(('epoxy_can', 'link7')),
                   frozenset(('epoxy_can', 'link8'))}
        return all(frozenset((c.contact_body_1, c.contact_body_2)) in allowed for c in contacts)

    @bench.measure('Gripper sweep collision check')
    def check_gripper_sweep(self, q, start, end, allow_can_contact=False, fold_origin=None):
        if not all(math.isfinite(v) and 0 <= v <= 80 for v in (start, end)):
            raise ValueError('Gripper sweep requires strokes from 0 to 80 mm')
        self.verify_scene()
        if (fold_origin is not None and max(start, end) <= 4
                and len(q) == len(fold_origin) == 6
                and all(abs(math.degrees(a-b)) <= .5 for a, b in zip(q, fold_origin))):
            baseline = self._check_state(q, start, fold_release_origin=fold_origin,
                                         report_fold_depth=True)
            count = max(1, math.ceil(abs(end-start)))
            for index in range(1, count + 1):
                depth = self._check_state(q, start + (end-start)*index/count,
                                          fold_release_origin=fold_origin, report_fold_depth=True)
                if depth > baseline + .000001:
                    raise RuntimeError('Gripper sweep increases modeled fold contact')
            return
        count = max(1, math.ceil(abs(end-start)))
        for index in range(count + 1):
            self._check_state(q, start + (end-start)*index/count,
                              allow_grip_can_contact=allow_can_contact)

    def _check_state(self, q, gripper_stroke_mm, allow_initial_contact=False,
                     allow_grip_can_contact=False, fold_release_origin=None,
                     report_fold_depth=False, measured_fold_settle=False):
        check_joint_limits(q)
        try:
            with bench.measure('FK and workspace bounds'):
                try:
                    self.bounds.check(q)
                except ValueError as exc:
                    # The commissioned SDK has no typed bound exception. Match
                    # only its finite XYZ/radius limit diagnostics; malformed
                    # inputs, FK and geometry errors must still fault closed.
                    number = r'-?\d+\.\d+'
                    if re.fullmatch(
                            rf'Jaw-tip (?:[XYZ]={number} mm outside \[{number}, {number}\] mm|'
                            rf'XY radius={number} mm exceeds {number} mm from (?:left|right) J1)', str(exc)):
                        raise OperatingBoundRejected(f'Operating bound rejected route: {exc}') from exc
                    raise
                self.check_camera_table(q)
        except (CameraTableClearanceRejected, OperatingBoundRejected):
            # Preview/route admission rejects the candidate without faulting a
            # stationary session. Measured streaming breaches remain faults.
            raise
        except ValueError as exc:
            raise RuntimeError(f'Operating bound rejected route: {exc}') from exc
        request = self.validity_request_type.Request()
        request.group_name = ''
        request.robot_state.joint_state.name = [f'joint{i}' for i in range(1, 8)]
        request.robot_state.joint_state.position = (list(np.asarray(q) + self.bounds.model_offsets_rad) +
                                                      [-gripper_stroke_mm / 2000.0])
        with bench.measure('MoveIt collision round trip'):
            response = self._call(self.validity_client, request)
        if not response.valid:
            if allow_initial_contact and self._only_shallow_gripper_can_contact(response.contacts):
                return
            if allow_grip_can_contact and self._only_gripper_can_contact(response.contacts):
                return
            if (fold_release_origin is not None and
                    self._fold_release_contact(q, fold_release_origin, response.contacts,
                                               measured_fold_settle)):
                if report_fold_depth:
                    depths = [c.depth for c in response.contacts]
                    if not all(math.isfinite(depth) and 0 <= depth <= .005 for depth in depths):
                        raise RouteCollision(q, [('link1', 'link5')])
                    return max(depths)
                return True
            contacts = sorted({(c.contact_body_1, c.contact_body_2)
                               for c in response.contacts})
            raise RouteCollision(q, contacts)
        if report_fold_depth:
            return 0.
