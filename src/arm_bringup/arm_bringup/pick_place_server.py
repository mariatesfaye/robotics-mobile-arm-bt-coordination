"""Internal pick-and-place. Public name is served by the fault-injection proxy.

MoveIt 2 plans every motion: joint goals with OMPL RRT-Connect between the dock
and the shelf, straight Cartesian lines for approach, lift and release. The part
is held by finger friction only. The gripper checks its own opening after closing,
after lifting and before release, so an empty or slipped grasp is a real failure.
"""

from __future__ import annotations

import math
from threading import Event
from typing import List, Optional, Sequence, Tuple

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_bringup.geometry import held_envelope, place_tcp, tool_down, yaw_of
from mission_interfaces.action import PickAndPlace

JOINTS = [
    'arm/shoulder_pan_joint',
    'arm/shoulder_lift_joint',
    'arm/elbow_joint',
    'arm/wrist_1_joint',
    'arm/wrist_2_joint',
    'arm/wrist_3_joint',
]
FINGERS = ['arm/left_finger_joint', 'arm/right_finger_joint']
TCP = 'arm/grasp_tcp'
GRIPPER_LINKS = ['arm/gripper_palm', 'arm/left_finger', 'arm/right_finger']

# Elbow-up seeds keep the IK in one arm configuration on both sides.
HOME = [-math.pi / 2, -1.75, 1.90, -1.72, -math.pi / 2, 0.0]
SEED_DOCK = [-math.pi, -1.50, 2.00, -2.07, -math.pi / 2, 0.0]
SEED_SHELF = [0.0, -1.40, 1.70, -1.87, -math.pi / 2, 0.0]

TRAY_Z = 0.30
SHELF_TOP_Z = 0.60
OPEN = 0.05
HELD_RADIUS = 0.09  # generic: covers any part up to 18 cm across
SWING_MARGIN = 0.015  # extra room under the part while it swings over the shelf edge
SQUEEZE = 0.005  # how far the right finger is commanded into the part to build grip force
LOST_GAP = 0.0005  # fingers this close to their commanded position hold nothing


class StepFailed(Exception):
    def __init__(self, code: str) -> None:
        super().__init__(code)
        self.code = code


class PickPlaceServer(Node):
    def __init__(self) -> None:
        super().__init__('pick_place_server')
        self.declare_parameter('velocity_scaling', 0.8)
        self.declare_parameter('cartesian_speed', 0.30)
        # A held part slides and tilts between the fingers when the arm swings it at 0.8.
        self.declare_parameter('carry_acceleration', 0.4)
        self.declare_parameter('approach_height', 0.19)  # lifts the part clear of the shelf edge
        self.declare_parameter('min_grasp_opening', 0.012)
        self.declare_parameter('step_timeout_sec', 180.0)
        self._speed = float(self.get_parameter('velocity_scaling').value)
        self._carry_accel = float(self.get_parameter('carry_acceleration').value)
        self._lin_speed = float(self.get_parameter('cartesian_speed').value)
        self._approach = float(self.get_parameter('approach_height').value)
        self._min_opening = float(self.get_parameter('min_grasp_opening').value)
        self._timeout = float(self.get_parameter('step_timeout_sec').value)
        self._joints = {}
        self._scene_ready = False
        self._attached = False
        self._target = 0.0  # commanded opening while holding a part

        group = ReentrantCallbackGroup()
        self.create_subscription(
            JointState, 'joint_states', self._on_joints, 10, callback_group=group
        )
        self._move = ActionClient(self, MoveGroup, 'move_action', callback_group=group)
        self._exec = ActionClient(self, ExecuteTrajectory, 'execute_trajectory', callback_group=group)
        self._grip = ActionClient(
            self,
            FollowJointTrajectory,
            'gripper_controller/follow_joint_trajectory',
            callback_group=group,
        )
        self._ik = self.create_client(GetPositionIK, 'compute_ik', callback_group=group)
        self._cart = self.create_client(
            GetCartesianPath, 'compute_cartesian_path', callback_group=group
        )
        self._scene = self.create_client(
            ApplyPlanningScene, 'apply_planning_scene', callback_group=group
        )
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._server = ActionServer(
            self,
            PickAndPlace,
            '_internal/pick_and_place',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.get_logger().info('Internal pick-and-place ready (MoveIt 2)')

    # ---- plumbing -------------------------------------------------------
    def _on_joints(self, msg: JointState) -> None:
        self._joints.update(zip(msg.name, msg.position))

    def _wait(self, future):
        done = Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(self._timeout):
            raise StepFailed('motion_timeout')
        return future.result()

    def _call(self, client, request):
        if not client.wait_for_service(timeout_sec=30.0):
            raise StepFailed('moveit_unavailable')
        return self._wait(client.call_async(request))

    def _act(self, client, goal):
        if not client.wait_for_server(timeout_sec=30.0):
            raise StepFailed('moveit_unavailable')
        handle = self._wait(client.send_goal_async(goal))
        if not handle.accepted:
            raise StepFailed('planning_failure')
        return self._wait(handle.get_result_async()).result

    # ---- planning scene -------------------------------------------------
    @staticmethod
    def _box(name, size, x, y, z, frame='world') -> CollisionObject:
        obj = CollisionObject(id=name, operation=CollisionObject.ADD)
        obj.header.frame_id = frame
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
        pose.orientation.w = 1.0
        obj.primitive_poses = [pose]
        return obj

    def _apply(self, scene: PlanningScene) -> None:
        scene.is_diff = True
        scene.robot_state.is_diff = True
        if not self._call(self._scene, ApplyPlanningScene.Request(scene=scene)).success:
            raise StepFailed('moveit_empty_scene')

    def _setup_scene(self) -> None:
        if self._scene_ready:
            return
        scene = PlanningScene()
        scene.world.collision_objects = [
            self._box('shelf_board', (0.28, 0.80, 0.04), 3.14, 0.0, 0.58),
            self._box('shelf_upright', (0.08, 0.80, 1.00), 3.30, 0.0, 0.50),
            # Space a docked robot may fill, up to just below its tray surface.
            self._box('docked_robot', (0.80, 0.70, 0.28), 1.96, 0.0, 0.14),
        ]
        self._apply(scene)
        self._scene_ready = True

    def _attach(self, below: float, margin: float) -> None:
        """Tell MoveIt about the held part: a generic envelope, its true shape is not known."""
        height, centre = held_envelope(below, margin)
        aco = AttachedCollisionObject(link_name=TCP, touch_links=GRIPPER_LINKS)
        aco.object = self._box('held_part', (0.0, 0.0, 0.0), 0.0, 0.0, centre, TCP)
        aco.object.primitives = [
            SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[height, HELD_RADIUS])
        ]
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        self._apply(scene)
        self._attached = True

    def _detach(self) -> None:
        if not self._attached:  # MoveIt reports an error for removing what is not there
            return
        aco = AttachedCollisionObject(link_name=TCP)
        aco.object = CollisionObject(id='held_part', operation=CollisionObject.REMOVE)
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        self._apply(scene)
        drop = PlanningScene()
        drop.world.collision_objects = [
            CollisionObject(id='held_part', operation=CollisionObject.REMOVE)
        ]
        drop.world.collision_objects[0].header.frame_id = 'world'
        self._apply(drop)
        self._attached = False

    # ---- motion ---------------------------------------------------------
    @staticmethod
    def _pose(x, y, z, yaw) -> Pose:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ) = tool_down(yaw)
        return pose

    def _solve_ik(self, pose: Pose, seed: Sequence[float]) -> Optional[List[float]]:
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name = 'manipulator'
        ik.ik_link_name = TCP
        ik.avoid_collisions = True
        ik.robot_state.is_diff = True
        ik.robot_state.joint_state.name = list(JOINTS)
        ik.robot_state.joint_state.position = [float(v) for v in seed]
        ik.pose_stamped.header.frame_id = 'world'
        ik.pose_stamped.pose = pose
        ik.timeout.nanosec = 200_000_000
        res = self._call(self._ik, req)
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [sol[j] for j in JOINTS]

    def _best_ik(self, x, y, z, yaw, seed) -> Tuple[Optional[List[float]], float]:
        """Joint pose closest to the seed, and its largest joint difference."""
        pose = self._pose(x, y, z, yaw)
        best, best_cost = None, math.inf
        for wrist in (-math.pi / 2, 0.0, math.pi / 2):
            q = self._solve_ik(pose, list(seed[:5]) + [wrist])
            if q is None:
                continue
            cost = max(abs(a - b) for a, b in zip(q, seed))
            if cost < best_cost:
                best, best_cost = q, cost
        return best, best_cost

    def _plan_ends(self, pick, place):
        """Joint poses above the grasp and above the slot.

        The gripper is symmetric, so the grasp also works turned by 180 degrees. Both ends
        must use the same turn, otherwise the part arrives on the shelf the wrong way round.
        """
        best, best_cost = None, 2.8
        for turn in (0.0, math.pi):
            q_pick, c_pick = self._best_ik(*pick[:3], pick[3] + turn, SEED_DOCK)
            q_place, c_place = self._best_ik(*place[:3], place[3] + turn, SEED_SHELF)
            if max(c_pick, c_place) < best_cost:
                best, best_cost = (q_pick, q_place), max(c_pick, c_place)
        return best

    def _joint_move(self, q: Sequence[float], accel: Optional[float] = None) -> None:
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'manipulator'
        req.num_planning_attempts = 4
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = self._speed
        req.max_acceleration_scaling_factor = self._speed if accel is None else accel
        req.goal_constraints = [
            Constraints(
                joint_constraints=[
                    JointConstraint(
                        joint_name=name,
                        position=float(value),
                        tolerance_above=0.001,
                        tolerance_below=0.001,
                        weight=1.0,
                    )
                    for name, value in zip(JOINTS, q)
                ]
            )
        ]
        for _ in range(3):
            code = self._act(self._move, goal).error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                return
            self.get_logger().warn(f'MoveIt error {code}, replanning')
        raise StepFailed('planning_failure')

    def _straight(self, pose: Pose) -> None:
        req = GetCartesianPath.Request()
        req.header.frame_id = 'world'
        req.start_state.is_diff = True
        req.group_name = 'manipulator'
        req.link_name = TCP
        req.waypoints = [pose]
        req.max_step = 0.005
        req.avoid_collisions = True
        res = self._call(self._cart, req)
        if res.fraction < 0.99:
            self.get_logger().warn(f'straight path only {res.fraction:.0%} feasible')
            raise StepFailed('planning_failure')
        self._retime(res.solution.joint_trajectory.points)
        code = self._act(self._exec, ExecuteTrajectory.Goal(trajectory=res.solution)).error_code
        if code.val != MoveItErrorCodes.SUCCESS:
            raise StepFailed('planning_failure')

    def _retime(self, points) -> None:
        """Humble's Cartesian service ignores speed scaling, so set a smooth profile here."""
        n = len(points)
        if n < 2:
            return
        total = max(0.6, 1.9 * self._approach / self._lin_speed)
        for i, p in enumerate(points):
            # Invert the smoothstep s(t) = 3t^2 - 2t^3 for equally spaced points.
            s = i / (n - 1)
            t = 0.5 - math.sin(math.asin(1.0 - 2.0 * s) / 3.0)
            p.time_from_start = rclpy.duration.Duration(seconds=t * total).to_msg()
            p.velocities, p.accelerations = [], []

    # ---- gripper --------------------------------------------------------
    def _gripper_goal(self, left: float, right: float, seconds: float):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = FINGERS
        point = JointTrajectoryPoint(positions=[left, right])
        point.time_from_start = rclpy.duration.Duration(seconds=seconds).to_msg()
        goal.trajectory.points = [point]
        return goal

    def _set_gripper(self, left: float, right: float, seconds: float) -> None:
        self._act(self._grip, self._gripper_goal(left, right, seconds))

    def _opening(self) -> float:
        return sum(self._joints.get(f, 0.0) for f in FINGERS)

    def _close_until_blocked(self) -> float:
        """Close both fingers and return the opening at which they stop moving."""
        if not self._grip.wait_for_server(timeout_sec=30.0):
            raise StepFailed('controller_inactive')
        self._wait(self._grip.send_goal_async(self._gripper_goal(0.0, 0.0, 0.8)))
        recent = []
        for _ in range(100):
            self.get_clock().sleep_for(rclpy.duration.Duration(seconds=0.02))
            recent = recent[-4:] + [self._opening()]
            started = recent[-1] < 2.0 * OPEN - 0.005
            if started and len(recent) == 5 and recent[0] - recent[-1] < 0.0005:
                break
        return recent[-1]

    def _grasp(self) -> None:
        """Close until blocked, then hold the part where it is.

        Two fingers that push with equal force let the part wander between them. In a
        real parallel gripper the fingers are coupled, so the centre cannot move. Here
        the left finger, which is stronger, keeps its position and the right one squeezes.
        """
        opening = self._close_until_blocked()
        for _ in range(5):
            if opening < self._min_opening:
                self.get_logger().warn(f'closed on nothing (opening {opening * 1000:.1f} mm)')
                raise StepFailed('grasp_slip')
            self._target = opening - SQUEEZE
            self._set_gripper(opening / 2.0, opening / 2.0 - SQUEEZE, 0.2)
            settled = self._opening()
            if opening - settled < 0.001:
                break
            # A part that lay at an angle turned flush between the fingers: follow it.
            opening = settled
        self._check_held()

    def _check_held(self) -> None:
        """A held part keeps the right finger from reaching its commanded position.

        The gap is 4 to 6 mm with a part and 0 without. A part that slides a little between
        the fingers can bring it down to 1 mm while it is still held, so only a gap that
        stays close to 0 counts as a lost part.
        """
        for _ in range(6):
            gap = self._opening() - self._target
            if gap >= LOST_GAP:
                return
            self.get_clock().sleep_for(rclpy.duration.Duration(seconds=0.05))
        self.get_logger().warn(f'part lost: fingers reached their target (gap {gap * 1000:.1f} mm)')
        raise StepFailed('grasp_slip')

    # ---- action ---------------------------------------------------------
    def _in_world(self, stamped):
        """(x, y, z, yaw) of a PoseStamped in the world frame."""
        frame = stamped.header.frame_id or 'world'
        p, yaw = stamped.pose.position, yaw_of(stamped.pose.orientation)
        if frame == 'world':
            return p.x, p.y, p.z, yaw
        t = self._tf.lookup_transform('world', frame, rclpy.time.Time()).transform
        base = yaw_of(t.rotation)
        c, s = math.cos(base), math.sin(base)
        return (
            t.translation.x + c * p.x - s * p.y,
            t.translation.y + s * p.x + c * p.y,
            t.translation.z + p.z,
            base + yaw,
        )

    def _phase(self, goal_handle, name: str) -> None:
        if goal_handle.is_cancel_requested:
            raise StepFailed('canceled')
        self.get_logger().info(name)
        goal_handle.publish_feedback(PickAndPlace.Feedback(phase=name))

    def _run(self, goal_handle) -> None:
        req = goal_handle.request
        part = self._in_world(req.part_pose)
        grasp = self._in_world(req.grasp_pose)
        slot = self._tf.lookup_transform('world', f'shelf/{req.shelf_slot}', rclpy.time.Time())
        slot_xyyaw = (
            slot.transform.translation.x,
            slot.transform.translation.y,
            yaw_of(slot.transform.rotation),
        )
        px, py, pyaw = place_tcp(
            (part[0], part[1], part[3]), (grasp[0], grasp[1], grasp[3]), slot_xyyaw
        )
        gx, gy, gz, gyaw = grasp
        # The part rests on the tray now and on the board later: keep the same height above both.
        pz = slot.transform.translation.z + (gz - TRAY_Z) + 0.004
        up = self._approach

        self._setup_scene()
        ends = self._plan_ends((gx, gy, gz + up, gyaw), (px, py, pz + up, pyaw))
        if ends is None:
            self.get_logger().warn(
                f'no arm pose for grasp ({gx:.2f}, {gy:.2f}) or place ({px:.2f}, {py:.2f})'
            )
            raise StepFailed('unreachable')
        q_pick, q_place = ends

        self._phase(goal_handle, 'pregrasp')
        self._set_gripper(OPEN, OPEN, 0.4)
        self._joint_move(q_pick)
        self._phase(goal_handle, 'grasp')
        fk_yaw = self._tool_yaw()
        self._straight(self._pose(gx, gy, gz, fk_yaw))
        self._grasp()
        below = gz - TRAY_Z
        self._attach(below, SWING_MARGIN)
        self._phase(goal_handle, 'lift')
        self._straight(self._pose(gx, gy, gz + up, fk_yaw))
        self._check_held()
        self._phase(goal_handle, 'place')
        self._joint_move(q_place, self._carry_accel)
        self._check_held()
        self._attach(below, 0.0)  # the part has to come close to the board now
        fk_yaw = self._tool_yaw()
        self._straight(self._pose(px, py, pz, fk_yaw))
        self._check_held()
        self._phase(goal_handle, 'release')
        self._detach()
        self._set_gripper(OPEN, OPEN, 0.6)
        self._straight(self._pose(px, py, pz + up, fk_yaw))
        self._joint_move(HOME)

    def _tool_yaw(self) -> float:
        """Yaw actually reached (the IK may have used the 180-degree twin)."""
        self.get_clock().sleep_for(rclpy.duration.Duration(seconds=0.15))
        q = self._tf.lookup_transform('world', TCP, rclpy.time.Time()).transform.rotation
        # tool_down(yaw) = (cos(yaw/2), sin(yaw/2), 0, 0)
        return 2.0 * math.atan2(q.y, q.x)

    def _recover(self) -> None:
        """Leave the arm open, lifted and out of the camera view, ready for a retry."""
        try:
            self._set_gripper(OPEN, OPEN, 0.5)
            self._detach()
            t = self._tf.lookup_transform('world', TCP, rclpy.time.Time()).transform
            if t.translation.z < 0.75:
                self._straight(
                    self._pose(
                        t.translation.x,
                        t.translation.y,
                        t.translation.z + self._approach,
                        2.0 * math.atan2(t.rotation.y, t.rotation.x),
                    )
                )
            self._joint_move(HOME)
        except Exception as exc:  # the original failure is what gets reported
            self.get_logger().error(f'recovery motion failed: {exc}')

    def _execute(self, goal_handle):
        result = PickAndPlace.Result()
        req = goal_handle.request
        try:
            self._run(goal_handle)
        except StepFailed as exc:
            result.failure_code = exc.code
        except Exception as exc:
            result.failure_code = f'pick_error:{exc}'
        if result.failure_code:
            self.get_logger().warn(f'pick-and-place failed: {result.failure_code}')
            self._recover()
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return result
        result.success = True
        result.placement_error = self._placement_error(req.part_id, req.shelf_slot)
        goal_handle.succeed()
        return result

    def _placement_error(self, part_id: str, slot: str) -> float:
        """Simulator truth, for the log only. It never influences the robot's decisions."""
        name = part_id if part_id.startswith('part_') else f'part_{part_id}'
        try:
            t = self._tf.lookup_transform(f'shelf/{slot}', f'{name}_actual', rclpy.time.Time())
            return math.hypot(t.transform.translation.x, t.transform.translation.y)
        except Exception:
            return -1.0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickPlaceServer()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
