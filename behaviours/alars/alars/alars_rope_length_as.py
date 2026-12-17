#!/usr/bin/python
"""
alars_rope_length: measure the rope length by lifting the drone until the load
cell reports enough load, then slowly lowering until the load drops again.
This lift/lower cycle is repeated several times (rosparam 'num_cycles').

Each cycle records the drone's z in the odom frame at the moment the load
jumps up. That distance from the odom frame is the reported "rope length":
per cycle, and as mean/median over all cycles.
"""

import enum

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, QoSDurabilityPolicy

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32

from dji_msgs.msg import Topics as DJITopics
from dji_msgs.msg import Links as DJILinks
from smarc_msgs.msg import Topics as SmarcTopics

from smarc_action_base.gentler_action_server import GentlerActionServer


LOOP_FREQUENCY = 10  # Hz


class _Phase(enum.Enum):
    WAIT_FOR_DATA = enum.auto()
    LIFT = enum.auto()
    LOWER = enum.auto()


class RopeLengthAction():
    def __init__(self,
                 node: Node):
        self._node: Node = node

        self._node.declare_parameter('robot_name', 'M350')
        self._robot_name: str = self._node.get_parameter('robot_name').get_parameter_value().string_value
        self.BASE_FLAT_FRAME: str = self._robot_name + '/' + DJILinks.BASE_FLAT
        self.ODOM_FRAME: str = self._robot_name + '/' + DJILinks.ODOM

        # mission parameters; the goal may override the first few per-run
        self._node.declare_parameter('num_cycles', 3)
        self.NUM_CYCLES: int = int(self._node.get_parameter('num_cycles').get_parameter_value().integer_value)

        self._node.declare_parameter('high_load_kg', 1.0)
        self.HIGH_LOAD_KG: float = self._node.get_parameter('high_load_kg').get_parameter_value().double_value

        self._node.declare_parameter('low_load_kg', 0.15)
        self.LOW_LOAD_KG: float = self._node.get_parameter('low_load_kg').get_parameter_value().double_value

        self._node.declare_parameter('lift_speed_mps', 0.5)
        self.LIFT_SPEED: float = self._node.get_parameter('lift_speed_mps').get_parameter_value().double_value

        self._node.declare_parameter('lower_speed_mps', 0.1)
        self.LOWER_SPEED: float = self._node.get_parameter('lower_speed_mps').get_parameter_value().double_value

        self._node.declare_parameter('max_lift_distance_m', 5.0)
        self.MAX_LIFT_DISTANCE: float = self._node.get_parameter('max_lift_distance_m').get_parameter_value().double_value

        self._node.declare_parameter('max_lower_distance_m', 6.0)
        self.MAX_LOWER_DISTANCE: float = self._node.get_parameter('max_lower_distance_m').get_parameter_value().double_value

        self._node.declare_parameter('high_confirm_time_s', 0.5)
        self.HIGH_CONFIRM_TIME: float = self._node.get_parameter('high_confirm_time_s').get_parameter_value().double_value

        self._node.declare_parameter('low_confirm_time_s', 1.0)
        self.LOW_CONFIRM_TIME: float = self._node.get_parameter('low_confirm_time_s').get_parameter_value().double_value

        self._node.declare_parameter('smoothing_window', 5)
        self.SMOOTHING_WINDOW: int = int(self._node.get_parameter('smoothing_window').get_parameter_value().integer_value)

        self._node.declare_parameter('max_odom_age_s', 1.0)
        self.MAX_ODOM_AGE: float = self._node.get_parameter('max_odom_age_s').get_parameter_value().double_value

        self._node.declare_parameter('max_load_cell_age_s', 1.0)
        self.MAX_LOAD_CELL_AGE: float = self._node.get_parameter('max_load_cell_age_s').get_parameter_value().double_value

        # live sensor state
        self._load_cell_weight: float | None = None
        self._load_cell_stamp: float | None = None
        self._odom_z: float | None = None
        self._odom_stamp: float | None = None

        qos_best_effort10 = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                       durability=QoSDurabilityPolicy.VOLATILE)

        def _load_cell_cb(msg: Float32):
            self._load_cell_weight = float(msg.data)
            self._load_cell_stamp = self.now_time

        self._node.create_subscription(Float32,
                                       DJITopics.LOAD_CELL_WEIGHT_TOPIC,
                                       _load_cell_cb,
                                       qos_profile=qos_best_effort10)

        def _odom_cb(msg: Odometry):
            if msg.header.frame_id != self.ODOM_FRAME:
                self._loginfo(f"Received odom in frame {msg.header.frame_id}, expected {self.ODOM_FRAME}. Ignoring.")
                return
            self._odom_z = float(msg.pose.pose.position.z)
            self._odom_stamp = self.now_time

        self._node.create_subscription(Odometry,
                                       SmarcTopics.ODOM_TOPIC,
                                       _odom_cb,
                                       qos_profile=10)

        self._vel_pub = self._node.create_publisher(
            msg_type=TwistStamped,
            topic=DJITopics.VELOCITY_SETPOINT_TOPIC,
            qos_profile=qos_best_effort10)

        self._as = GentlerActionServer(
            node,
            "alars_rope_length",
            self._on_goal_received,
            self._on_cancel_received,
            self._prepare_loop,
            self._loop_inner,
            self._give_feedback,
            loop_frequency=LOOP_FREQUENCY
        )

    @property
    def now_time(self) -> float:
        t = self._node.get_clock().now().to_msg()
        return t.sec + t.nanosec * 1e-9

    def _loginfo(self, msg: str):
        self._node.get_logger().info(msg)

    def _publish_velocity(self, vz: float):
        """Vertical velocity setpoint, m/s, +z up in the base_flat frame."""
        msg = TwistStamped()
        msg.header.frame_id = self.BASE_FLAT_FRAME
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.twist.linear.x = 0.0
        msg.twist.linear.y = 0.0
        msg.twist.linear.z = float(vz)
        self._vel_pub.publish(msg)

    # ---- goal handling ----

    def _on_goal_received(self, goal_request: dict) -> tuple[bool, str]:
        # the goal may override the rosparams, e.g.
        # {"num_cycles": 5, "high_load_kg": 1.2, "low_load_kg": 0.2}
        # an empty goal {} just uses the rosparams as-is.
        try:
            self._num_cycles = int(goal_request.get('num_cycles', self.NUM_CYCLES))
            self._high_load = float(goal_request.get('high_load_kg', self.HIGH_LOAD_KG))
            self._low_load = float(goal_request.get('low_load_kg', self.LOW_LOAD_KG))
            self._lift_speed = float(goal_request.get('lift_speed_mps', self.LIFT_SPEED))
            self._lower_speed = float(goal_request.get('lower_speed_mps', self.LOWER_SPEED))
            self._max_lift = float(goal_request.get('max_lift_distance_m', self.MAX_LIFT_DISTANCE))
            self._max_lower = float(goal_request.get('max_lower_distance_m', self.MAX_LOWER_DISTANCE))
            self._high_confirm = float(goal_request.get('high_confirm_time_s', self.HIGH_CONFIRM_TIME))
            self._low_confirm = float(goal_request.get('low_confirm_time_s', self.LOW_CONFIRM_TIME))
        except (TypeError, ValueError):
            self._loginfo(f"Goal request has an invalid field, received: {goal_request}")
            return False, 'Goal request has an invalid field.'

        if self._num_cycles < 1:
            return False, 'num_cycles must be >= 1.'
        if self._low_load >= self._high_load:
            return False, f'low_load_kg ({self._low_load}) must be below high_load_kg ({self._high_load}).'
        if self._lift_speed <= 0.0 or self._lower_speed <= 0.0:
            return False, 'lift and lower speeds must be > 0.'
        if self._max_lift <= 0.0 or self._max_lower <= 0.0:
            return False, 'max lift/lower distances must be > 0.'
        if self._high_confirm < 0.0 or self._low_confirm < 0.0:
            return False, 'confirm times must be >= 0.'

        self._loginfo(f"Accepted rope length goal: {self._num_cycles} cycles, "
                      f"high {self._high_load:.2f} kg, low {self._low_load:.2f} kg, "
                      f"up {self._lift_speed:.2f} m/s, down {self._lower_speed:.2f} m/s")
        return True, ''

    def _on_cancel_received(self) -> bool:
        self._loginfo("Cancelled, holding in place.")
        self._publish_velocity(0.0)
        return True

    def _prepare_loop(self) -> None:
        self._phase = _Phase.WAIT_FOR_DATA
        self._wait_start = self.now_time
        self._cycle = 1
        self._measurements: list[float] = []
        self._cycle_start_z: float | None = None
        self._samples: list[tuple[float, float, float]] = []  # (t, z in odom, load kg)
        self._lift_candidate: tuple[float, float, float] | None = None
        self._lift_candidate_since: float | None = None
        self._low_since: float | None = None
        self._final_feedback: str | None = None

    # ---- the loop ----

    def _loop_inner(self) -> tuple[bool | None, str]:
        """
        Return (True, '') for success, (False, why) for failure, or (None, '') to continue
        """
        now = self.now_time

        if self._phase == _Phase.WAIT_FOR_DATA:
            if self._odom_z is None or self._load_cell_weight is None:
                if now - self._wait_start < 10.0:
                    return None, ''
                return False, 'No odom or load cell data received.'

            if self._load_cell_weight >= self._high_load:
                return False, (f'Load cell already reads {self._load_cell_weight:.2f} kg '
                               f'>= high threshold {self._high_load:.2f} kg. '
                               f'Start the action with the rope slack.')

            self._phase = _Phase.LIFT
            self._cycle_start_z = self._odom_z
            self._loginfo(f"Starting rope length measurement, cycle 1/{self._num_cycles}, "
                          f"starting z={self._odom_z:.3f} m in {self.ODOM_FRAME}, "
                          f"load {self._load_cell_weight:.2f} kg")
            return None, ''

        # LIFT and LOWER both need fresh data
        if self._odom_z is None or self._odom_stamp is None:
            return False, 'No odom received.'
        if self._load_cell_weight is None or self._load_cell_stamp is None:
            return False, 'No load cell data received.'
        if now - self._odom_stamp > self.MAX_ODOM_AGE:
            return False, f'Odom data is too old ({now - self._odom_stamp:.2f} s).'
        if now - self._load_cell_stamp > self.MAX_LOAD_CELL_AGE:
            return False, f'Load cell data is too old ({now - self._load_cell_stamp:.2f} s).'

        z = self._odom_z
        load = self._load_cell_weight

        if self._phase == _Phase.LIFT:
            self._publish_velocity(self._lift_speed)
            self._samples.append((now, z, load))
            if len(self._samples) > 60:
                self._samples.pop(0)

            if z - self._cycle_start_z >= self._max_lift:
                self._publish_velocity(0.0)
                return False, (f'Load never reached {self._high_load:.2f} kg '
                               f'within {self._max_lift:.1f} m of climbing.')

            window = self._samples[-self.SMOOTHING_WINDOW:]
            avg_load = sum(l for _, _, l in window) / len(window)

            if avg_load >= self._high_load:
                if self._lift_candidate is None:
                    # first sample of the window at or above the high load,
                    # its odom z is where the load jumped
                    cand = next((s for s in window if s[2] >= self._high_load), None)
                    if cand is not None:
                        self._lift_candidate = cand
                        self._lift_candidate_since = now
            elif self._lift_candidate is not None:
                # a blip, not a real take-up of the rope
                self._lift_candidate = None
                self._lift_candidate_since = None

            if self._lift_candidate is not None and now - self._lift_candidate_since >= self._high_confirm:
                jump_t, jump_z, jump_load = self._lift_candidate
                self._measurements.append(jump_z)
                self._loginfo(f"Cycle {self._cycle}/{self._num_cycles}: load jumped "
                              f"({jump_load:.2f} kg >= {self._high_load:.2f} kg) at z={jump_z:.3f} m in {self.ODOM_FRAME}. "
                              f"Lowering slowly...")
                self._phase = _Phase.LOWER
                self._low_since = None
            return None, ''

        # LOWER
        self._publish_velocity(-self._lower_speed)
        self._samples.append((now, z, load))
        if len(self._samples) > 60:
            self._samples.pop(0)

        if self._cycle_start_z - z >= self._max_lower:
            self._publish_velocity(0.0)
            return False, (f'Load never dropped below {self._low_load:.2f} kg '
                           f'within {self._max_lower:.1f} m of descending.')

        window = self._samples[-self.SMOOTHING_WINDOW:]
        avg_load = sum(l for _, _, l in window) / len(window)

        if avg_load <= self._low_load:
            self._low_since = self._low_since if self._low_since is not None else now
            if now - self._low_since >= self._low_confirm:
                if self._cycle >= self._num_cycles:
                    self._publish_velocity(0.0)
                    return self._finalize()
                self._loginfo(f"Cycle {self._cycle}/{self._num_cycles}: load dropped "
                              f"({avg_load:.2f} kg <= {self._low_load:.2f} kg) at z={z:.3f} m in {self.ODOM_FRAME}. "
                              f"Starting cycle {self._cycle + 1}.")
                self._cycle += 1
                self._cycle_start_z = z
                self._samples = []
                self._lift_candidate = None
                self._lift_candidate_since = None
                self._low_since = None
                self._phase = _Phase.LIFT
        else:
            self._low_since = None
        return None, ''

    def _finalize(self) -> tuple[bool, str]:
        mean = float(np.mean(self._measurements))
        median = float(np.median(self._measurements))
        lines = '\n'.join(f'  cycle {i + 1}: {m:.3f} m' for i, m in enumerate(self._measurements))
        summary = (f'Rope length (drone z in {self.ODOM_FRAME} at the load jump):\n{lines}\n'
                   f'ROPE LENGTH: mean {mean:.3f} m, median {median:.3f} m')
        self._loginfo(summary)
        self._final_feedback = summary
        return True, ''

    def _give_feedback(self) -> str:
        if self._final_feedback is not None:
            return self._final_feedback
        load = f'{self._load_cell_weight:.2f}' if self._load_cell_weight is not None else '??'
        z = f'{self._odom_z:.2f}' if self._odom_z is not None else '??'
        measured = ', '.join(f'{m:.2f}' for m in self._measurements) if self._measurements else 'none'
        return (f'Cycle {self._cycle}/{self._num_cycles}, phase {self._phase.name}: '
                f'load {load} kg (high {self._high_load:.2f} / low {self._low_load:.2f}), '
                f'z {z} m in odom. Rope length so far [{measured}] m')


def main(args=None):
    rclpy.init(args=args)

    node = Node("alars_rope_length_action_server")

    rope_length_action = RopeLengthAction(node)

    executor = MultiThreadedExecutor()
    rclpy.spin(node, executor=executor)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
