#!/usr/bin/python
"""
alars_z_probe: measure the probed_z by lifting the drone until the load
cell reports enough load, then slowly lowering until the load drops again.
This lift/lower cycle is repeated several times (rosparam 'num_cycles').

Each cycle records the drone's z in the map frame (from DroneState's
drone_in_map) at the moment the load jumps up. That distance from the map
frame is the reported "probed_z": per cycle, and as mean/median over all
cycles.

All distance limits are relative to the z the drone started at, and after a
failed measurement the drone returns to that start z and holds there. After a
successful measurement it does the same, unless 'finish_at_probed_z' is set:
then it holds at the probed z (median over cycles) instead, where the rope is
just touching the floor. The only exception is a stale/missing POSITION: then
we do not know where we are and cannot fly home safely, so we abort in place.
Any other failure (stale load cell, guard trip) still returns home first.
"""

import enum

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, QoSDurabilityPolicy

from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float32

from dji_msgs.msg import Topics as DJITopics

from smarc_action_base.gentler_action_server import GentlerActionServer
from alars.alars_common import DroneState


LOOP_FREQUENCY = 10            # Hz
SAMPLE_BUFFER_MAX = 60         # samples to keep, 6 s at LOOP_FREQUENCY
WAIT_FOR_DATA_TIMEOUT_S = 10.0  # grace to wait for the first position + load cell


class _Phase(enum.Enum):
    WAIT_FOR_DATA = enum.auto()
    LIFT = enum.auto()
    LOWER = enum.auto()
    RETURN = enum.auto()


class ZProbeAction():
    def __init__(self,
                 node: Node):
        self._node: Node = node

        self._node.declare_parameter('robot_name', 'M350')
        self._robot_name: str = self._node.get_parameter('robot_name').get_parameter_value().string_value

        self._drone_state = DroneState(node, self._robot_name)
        self.BASE_FLAT_FRAME: str = self._drone_state.BASE_FLAT_FRAME
        self.MAP_FRAME: str = self._drone_state.MAP_FRAME

        # mission parameters; the goal may override the first few per-run
        self.NUM_CYCLES: int = self._drone_state.param('num_cycles', 3)
        self.HIGH_LOAD_KG: float = self._drone_state.param('high_load_kg', 1.0)
        self.LOW_LOAD_KG: float = self._drone_state.param('low_load_kg', 0.15)
        self.LIFT_SPEED: float = self._drone_state.param('lift_speed_mps', 0.5)
        self.LOWER_SPEED: float = self._drone_state.param('lower_speed_mps', 0.1)
        self.MAX_LIFT_DISTANCE: float = self._drone_state.param('max_lift_distance_m', 5.0)
        self.MAX_LOWER_DISTANCE: float = self._drone_state.param('max_lower_distance_m', 6.0)
        self.HIGH_CONFIRM_TIME: float = self._drone_state.param('high_confirm_time_s', 0.5)
        self.LOW_CONFIRM_TIME: float = self._drone_state.param('low_confirm_time_s', 1.0)
        self.RETURN_SPEED: float = self._drone_state.param('return_speed_mps', 0.1)
        self.RETURN_TOLERANCE: float = self._drone_state.param('return_tolerance_m', 0.1)
        self.FINISH_AT_PROBED_Z: bool = self._drone_state.param('finish_at_probed_z', False)
        self.SMOOTHING_WINDOW: int = self._drone_state.param('smoothing_window', 5)
        self.MAX_POS_AGE: float = self._drone_state.param('max_pos_age_s', 1.0)
        self.MAX_LOAD_CELL_AGE: float = self._drone_state.param('max_load_cell_age_s', 1.0)

        # live sensor state (the map pose comes from DroneState, not a local sub)
        self._load_cell_weight: float | None = None
        self._load_cell_stamp: float | None = None

        qos_best_effort10 = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                       durability=QoSDurabilityPolicy.VOLATILE)

        def _load_cell_cb(msg: Float32):
            self._load_cell_weight = float(msg.data)
            self._load_cell_stamp = self._drone_state.now_float

        self._node.create_subscription(Float32,
                                       DJITopics.LOAD_CELL_WEIGHT_TOPIC,
                                       _load_cell_cb,
                                       qos_profile=qos_best_effort10)

        self._vel_pub = self._node.create_publisher(
            msg_type=TwistStamped,
            topic=DJITopics.VELOCITY_SETPOINT_TOPIC,
            qos_profile=qos_best_effort10)

        self._as = GentlerActionServer(
            node,
            "alars_z_probe",
            self._on_goal_received,
            self._on_cancel_received,
            self._prepare_loop,
            self._loop_inner,
            self._give_feedback,
            loop_frequency=LOOP_FREQUENCY
        )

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
        # {"num-cycles": 5, "high-load-kg": 1.2, "low-load-kg": 0.2}
        # an empty goal {} just uses the rosparams as-is.
        try:
            self._num_cycles = int(goal_request.get('num-cycles', self.NUM_CYCLES))
            self._high_load = float(goal_request.get('high-load-kg', self.HIGH_LOAD_KG))
            self._low_load = float(goal_request.get('low-load-kg', self.LOW_LOAD_KG))
            self._lift_speed = float(goal_request.get('lift-speed-mps', self.LIFT_SPEED))
            self._lower_speed = float(goal_request.get('lower-speed-mps', self.LOWER_SPEED))
            self._max_lift = float(goal_request.get('max-lift-distance-m', self.MAX_LIFT_DISTANCE))
            self._max_lower = float(goal_request.get('max-lower-distance-m', self.MAX_LOWER_DISTANCE))
            self._high_confirm = float(goal_request.get('high-confirm-time-s', self.HIGH_CONFIRM_TIME))
            self._low_confirm = float(goal_request.get('low-confirm-time-s', self.LOW_CONFIRM_TIME))
        except (TypeError, ValueError):
            self._loginfo(f"Goal request has an invalid field, received: {goal_request}")
            return False, 'Goal request has an invalid field.'

        # bool() would turn the json string 'false' into True, so require a real bool
        self._finish_at_probed_z = goal_request.get('finish-at-probed-z', self.FINISH_AT_PROBED_Z)
        if not isinstance(self._finish_at_probed_z, bool):
            return False, (f"'finish-at-probed-z' must be a json true/false, "
                           f"got {self._finish_at_probed_z!r}.")

        if self._num_cycles < 1:
            return False, 'num-cycles must be >= 1.'
        if self._low_load >= self._high_load:
            return False, f'low-load-kg ({self._low_load}) must be below high-load-kg ({self._high_load}).'
        if self._lift_speed <= 0.0 or self._lower_speed <= 0.0:
            return False, 'lift and lower speeds must be > 0.'
        if self._max_lift <= 0.0 or self._max_lower <= 0.0:
            return False, 'max lift/lower distances must be > 0.'
        if self._high_confirm < 0.0 or self._low_confirm < 0.0:
            return False, 'confirm times must be >= 0.'

        self._loginfo(f"Accepted probed_z goal: {self._num_cycles} cycles, "
                      f"high {self._high_load:.2f} kg, low {self._low_load:.2f} kg, "
                      f"up {self._lift_speed:.2f} m/s, down {self._lower_speed:.2f} m/s, "
                      f"finish at probed_z: {self._finish_at_probed_z}")
        return True, ''

    def _on_cancel_received(self) -> bool:
        self._loginfo("Cancelled, holding in place.")
        self._publish_velocity(0.0)
        return True

    def _prepare_loop(self) -> None:
        self._phase = _Phase.WAIT_FOR_DATA
        self._wait_start = self._drone_state.now_float
        self._cycle = 1
        self._measurements: list[float] = []
        self._start_z: float | None = None
        self._probed_z_median: float | None = None
        self._return_z: float | None = None    # where RETURN flies to: start z, or the probed z
        # sample history (t, z in map, load kg); not reset between cycles, so the
        # load while moving down uses the same running samples as the lift, but
        # only the last SAMPLE_BUFFER_MAX of them (6 s at LOOP_FREQUENCY) are kept
        self._samples: list[tuple[float, float, float]] = []
        self._lift_candidate: tuple[float, float, float] | None = None
        self._lift_candidate_since: float | None = None
        self._drop_candidate: tuple[float, float, float] | None = None
        self._drop_candidate_since: float | None = None
        self._failure_reason: str | None = None
        self._final_feedback: str | None = None

    # ---- helpers ----

    def _append_sample(self, t: float, z: float, load: float):
        self._samples.append((t, z, load))
        if len(self._samples) > SAMPLE_BUFFER_MAX:
            self._samples.pop(0)

    def _windowed_load(self) -> float | None:
        """Mean load over the last SMOOTHING_WINDOW samples; None if there are none."""
        window = self._samples[-self.SMOOTHING_WINDOW:]
        if not window:
            return None
        return sum(load for _, _, load in window) / len(window)

    def _position_is_stale(self) -> str | None:
        """Reason if the position (drone_in_map) is missing or too old, else None.
        Stale position means we do not know where we are, so we abort in place."""
        pose = self._drone_state.drone_in_map
        if pose is None:
            return 'No position (base_link_in_map) received.'
        if self._drone_state.msg_is_older_than(pose, self.MAX_POS_AGE, ""):
            return f'Position (base_link_in_map) is too old. Holding in place.'
        return None

    def _load_cell_is_stale(self, now: float) -> str | None:
        """Reason if the load cell is missing or too old, else None.
        The load cell drives the measurement but not the navigation, so a stale
        one fails the goal, but we can still fly home, so we RETURN instead."""
        if self._load_cell_weight is None:
            return 'No load cell data received.'
        if now - self._load_cell_stamp > self.MAX_LOAD_CELL_AGE:
            return f'Load cell data is too old ({now - self._load_cell_stamp:.2f} s).'
        return None

    def _begin_return(self, reason: str):
        """Stop moving, remember the failure, go back to the start z and finish there."""
        self._failure_reason = reason
        self._return_z = self._start_z
        self._loginfo(f"Measurement failed: {reason} Returning to start z={self._start_z:.3f} m in {self.MAP_FRAME}.")
        self._publish_velocity(0.0)
        self._phase = _Phase.RETURN

    def _print_summary(self):
        mean = float(np.mean(self._measurements))
        median = float(np.median(self._measurements))
        self._probed_z_median = median
        lines = '\n'.join(f'  cycle {i + 1}: {m:.3f} m' for i, m in enumerate(self._measurements))
        self._final_feedback = (f'Probed_z (drone z in {self.MAP_FRAME} at the load jump):\n{lines}\n'
                                f'PROBED_Z: mean {mean:.3f} m, median {median:.3f} m')
        self._loginfo(self._final_feedback)

    # ---- the loop ----

    def _loop_inner(self) -> tuple[bool | None, str]:
        """
        Return (True, '') for success, (False, why) for failure, or (None, '') to continue
        """
        now = self._drone_state.now_float

        if self._phase == _Phase.WAIT_FOR_DATA:
            if self._drone_state.drone_in_map is None or self._load_cell_weight is None:
                if now - self._wait_start < WAIT_FOR_DATA_TIMEOUT_S:
                    return None, ''
                return False, 'No position or load cell data received.'

            self._start_z = self._drone_state.drone_in_map.pose.position.z
            self._phase = _Phase.LIFT
            self._loginfo(f"Starting probed_z measurement, cycle 1/{self._num_cycles}, "
                          f"start z={self._start_z:.3f} m in {self.MAP_FRAME}, "
                          f"load {self._load_cell_weight:.2f} kg")
            return None, ''

        # Position is required in every phase, including RETURN. A stale position
        # means we do not know where we are, so abort in place rather than guess.
        pos_reason = self._position_is_stale()
        if pos_reason is not None:
            # zero the setpoint before aborting: the last one was a motion
            # velocity, and every other stop path publishes 0.0 first
            self._publish_velocity(0.0)
            return False, pos_reason
        z = self._drone_state.drone_in_map.pose.position.z

        # The load cell is only needed to measure, not to fly. If it goes stale
        # we cannot measure, so we fail — but we can still navigate home, so we
        # RETURN rather than abort in place. (Not needed during RETURN itself.)
        if self._phase in (_Phase.LIFT, _Phase.LOWER):
            load_reason = self._load_cell_is_stale(now)
            if load_reason is not None:
                self._begin_return(load_reason)
                return None, ''
            load = self._load_cell_weight

        if self._phase == _Phase.LIFT:
            self._publish_velocity(self._lift_speed)
            self._append_sample(now, z, load)

            if z - self._start_z >= self._max_lift:
                self._begin_return(f'Load never reached {self._high_load:.2f} kg '
                                   f'{self._max_lift:.1f} m above the start z={self._start_z:.3f} m.')
                return None, ''

            avg_load = self._windowed_load()
            if avg_load is not None and avg_load >= self._high_load:
                if self._lift_candidate is None:
                    # first sample of the window at or above the high load,
                    # its map z is where the load jumped
                    window = self._samples[-self.SMOOTHING_WINDOW:]
                    cand = next((s for s in window if s[2] >= self._high_load), None)
                    if cand is not None:
                        self._lift_candidate = cand
                        self._lift_candidate_since = now
            elif self._lift_candidate is not None:
                # a blip, not a real take-up of the rope
                self._lift_candidate = None
                self._lift_candidate_since = None

            if (self._lift_candidate is not None
                    and now - self._lift_candidate_since >= self._high_confirm):
                jump_t, jump_z, jump_load = self._lift_candidate
                self._measurements.append(jump_z)
                self._loginfo(f"Cycle {self._cycle}/{self._num_cycles}: load jumped "
                              f"({jump_load:.2f} kg >= {self._high_load:.2f} kg) at z={jump_z:.3f} m in {self.MAP_FRAME}. "
                              f"Lowering slowly...")
                self._phase = _Phase.LOWER
                self._drop_candidate = None
                self._drop_candidate_since = None
            return None, ''

        if self._phase == _Phase.LOWER:
            self._publish_velocity(-self._lower_speed)
            self._append_sample(now, z, load)

            if self._start_z - z >= self._max_lower:
                self._begin_return(f'Load never dropped below {self._low_load:.2f} kg '
                                   f'{self._max_lower:.1f} m below the start z={self._start_z:.3f} m.')
                return None, ''

            avg_load = self._windowed_load()
            if avg_load is not None and avg_load <= self._low_load:
                if self._drop_candidate is None:
                    # first sample of the window at or below the low load,
                    # its map z is where the load dropped
                    window = self._samples[-self.SMOOTHING_WINDOW:]
                    cand = next((s for s in window if s[2] <= self._low_load), None)
                    if cand is not None:
                        self._drop_candidate = cand
                        self._drop_candidate_since = now
            elif self._drop_candidate is not None:
                self._drop_candidate = None
                self._drop_candidate_since = None

            if (self._drop_candidate is not None
                    and now - self._drop_candidate_since >= self._low_confirm):
                drop_t, drop_z, drop_load = self._drop_candidate
                self._loginfo(f"Cycle {self._cycle}/{self._num_cycles}: load dropped "
                              f"({drop_load:.2f} kg <= {self._low_load:.2f} kg) at z={drop_z:.3f} m in {self.MAP_FRAME}.")
                if self._cycle >= self._num_cycles:
                    self._print_summary()
                    # on success: hold at the probed z (rope just touching the floor),
                    # or back at the start z if the option is off
                    self._return_z = self._probed_z_median if self._finish_at_probed_z else self._start_z
                    self._phase = _Phase.RETURN
                else:
                    self._cycle += 1
                    self._loginfo(f"Starting cycle {self._cycle}/{self._num_cycles} "
                                  f"from z={z:.3f} m (start z was {self._start_z:.3f} m).")
                    self._phase = _Phase.LIFT
                self._lift_candidate = None
                self._lift_candidate_since = None
                self._drop_candidate = None
                self._drop_candidate_since = None
            return None, ''

        # RETURN: go back to the return z, then finish (success or the stored failure)
        dz = z - self._return_z
        if abs(dz) <= self.RETURN_TOLERANCE:
            self._publish_velocity(0.0)
            if self._failure_reason is not None:
                return False, self._failure_reason
            self._loginfo(f"Back at return z={self._return_z:.3f} m. Holding in place.")
            return True, ''
        self._publish_velocity(self.RETURN_SPEED if dz < 0 else -self.RETURN_SPEED)
        return None, ''

    def _give_feedback(self) -> str:
        if self._final_feedback is not None:
            return self._final_feedback
        load = f'{self._load_cell_weight:.2f}' if self._load_cell_weight is not None else '??'
        pose = self._drone_state.drone_in_map
        z = f'{pose.pose.position.z:.2f}' if pose is not None else '??'
        measured = ', '.join(f'{m:.2f}' for m in self._measurements) if self._measurements else 'none'
        state = f'phase {self._phase.name}'
        if self._phase == _Phase.RETURN:
            state = f'returning to z={self._return_z:.3f} m'
            if self._failure_reason is not None:
                state += f' after failure: {self._failure_reason}'
        return (f'Cycle {self._cycle}/{self._num_cycles}, {state}: '
                f'load {load} kg (high {self._high_load:.2f} / low {self._low_load:.2f}), '
                f'z {z} m in map. Probed_z so far [{measured}] m')


def main(args=None):
    rclpy.init(args=args)

    node = Node("alars_z_probe_action_server")

    z_probe_action = ZProbeAction(node)

    executor = MultiThreadedExecutor()
    rclpy.spin(node, executor=executor)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
