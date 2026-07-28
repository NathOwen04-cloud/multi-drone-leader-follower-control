"""
offboard_square_v9_1A_position_land.py
=======================================
Variant A: LAND menggunakan POSITION setpoint dengan xy lock di origin.

PERBEDAAN DARI v9.1B:
---------------------
LAND state pakai position setpoint (origin_x, origin_y, target_z descending).
Drone tetap di Offboard mode sepanjang flight termasuk saat descent.
Script manual handle disarm.

PERBAIKAN DARI v9:
------------------
1. Subscribe VehicleAttitude, record origin_yaw saat BOOT
2. Semua position setpoint pakai origin_yaw (drone tidak rotasi 180°)
3. LAND lock xy di origin (drift drone saat descent diminimalisir)
4. Logging tambahan: dxy_from_origin saat LAND untuk eksperimen A/B
"""

import signal
import math
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition,
                           VehicleStatus, VehicleCommandAck,
                           VehicleAttitude)
from std_msgs.msg import Bool


# =============================================================================
# KONFIGURASI
# =============================================================================

TARGET_SYSTEM_ID = 2

HOVER_ALTITUDE_M = 5.0
SQUARE_SIDE_LENGTH_M = 5.0

HOVER_STABILIZE_S = 5.0
WAYPOINT_HOLD_S = 3.0
PRE_LAND_HOLD_S = 2.0

POS_XY_THRESHOLD = 0.30
POS_Z_THRESHOLD = 0.30
VEL_THRESHOLD = 0.15

MAX_ALTITUDE_M = HOVER_ALTITUDE_M + 1.5
MAX_HORIZONTAL_M = SQUARE_SIDE_LENGTH_M * 2.0
TAKEOFF_TIMEOUT_S = 20.0
WAYPOINT_TIMEOUT_S = 20.0
STABILIZE_TIMEOUT_S = 90.0   # diperpanjang: menunggu slave_ready (handshake)

LAND_VZ = 0.20
ON_GROUND_Z_TOL = 0.20

DT = 0.1


class FlightState(Enum):
    INIT = auto()
    BOOT = auto()
    ARM_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER_STABILIZE = auto()
    MOVING_TO_WP = auto()
    HOVERING_AT_WP = auto()
    LAND = auto()
    DISARM = auto()
    DONE = auto()
    ABORTED = auto()


class OffboardSquareV9_1A(Node):
    def __init__(self):
        super().__init__('offboard_square_v9_1a')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Publishers
        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/px4_2/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/px4_2/fmu/in/trajectory_setpoint', qos)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/px4_2/fmu/in/vehicle_command', qos)

        # Subscribers
        self.create_subscription(
            VehicleLocalPosition, '/px4_2/fmu/out/vehicle_local_position',
            self.cb_position, qos)
        self.create_subscription(
            VehicleStatus, '/px4_2/fmu/out/vehicle_status_v1',
            self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, '/px4_2/fmu/out/vehicle_command_ack',
            self.cb_command_ack, qos)
        self.create_subscription(
            VehicleAttitude, '/px4_2/fmu/out/vehicle_attitude',
            self.cb_attitude, qos)
        self.create_subscription(
            Bool, '/swarm/slave_ready', self.cb_slave_ready, qos)

        # Position state
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.vel_x = 0.0
        self.vel_y = 0.0
        self.vel_z = 0.0
        self.pos_received = False

        # Attitude state (yaw dari quaternion)
        self.current_yaw = 0.0
        self.attitude_received = False

        self.slave_ready = False   # handshake dari follower node

        self.arming_state = 0
        self.nav_state = 0

        self._offboard_acked = False
        self._arm_acked = False

        # Origin (di BOOT)
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.origin_z = 0.0
        self.origin_yaw = 0.0  # NEW: record initial yaw

        self.waypoints = []
        self.wp_index = 0

        self.peak_altitude = 0.0
        self.tracking_errors = []
        self.land_drift_max = 0.0  # NEW: track max drift saat land

        self.state = FlightState.INIT
        self.tick = 0
        self.phase_start_tick = 0

        self.emergency_triggered = False
        signal.signal(signal.SIGINT, self.emergency_handler)

        self.timer = self.create_timer(DT, self.cmdloop)

        print('=' * 70)
        print('Offboard Square Trajectory v9.1A — POSITION-based LAND')
        print('=' * 70)
        print(f'  LAND METHOD            : Position setpoint, xy lock di origin')
        print(f'  Target system ID       : {TARGET_SYSTEM_ID}')
        print(f'  Hover altitude         : {HOVER_ALTITUDE_M} m')
        print(f'  Square side length     : {SQUARE_SIDE_LENGTH_M} m')
        print(f'  Hover stabilize        : {HOVER_STABILIZE_S} s')
        print(f'  Waypoint hold          : {WAYPOINT_HOLD_S} s')
        print(f'  Land descent rate      : {LAND_VZ} m/s')
        print('=' * 70)
        print('\nTekan Ctrl+C kapan saja untuk EMERGENCY.\n')

    # -------------------------------------------------------------------------
    # Callbacks
    # -------------------------------------------------------------------------

    def cb_position(self, msg):
        self.pos_x = msg.x
        self.pos_y = msg.y
        self.pos_z = msg.z
        self.vel_x = msg.vx
        self.vel_y = msg.vy
        self.vel_z = msg.vz
        self.pos_received = True

    def cb_status(self, msg):
        self.arming_state = msg.arming_state
        self.nav_state = msg.nav_state

    def cb_command_ack(self, msg):
        if msg.result == 0 and self.state == FlightState.ARM_OFFBOARD:
            if msg.command == 176:
                self._offboard_acked = True
            elif msg.command == 400:
                self._arm_acked = True

        result_str = {
            0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED',
            3: 'UNSUPPORTED', 4: 'FAILED', 5: 'IN_PROGRESS',
        }.get(msg.result, f'UNKNOWN({msg.result})')
        cmd_str = {
            176: 'DO_SET_MODE', 400: 'ARM_DISARM', 21: 'NAV_LAND',
        }.get(msg.command, f'CMD_{msg.command}')
        self.get_logger().info(f'[ACK] {cmd_str} -> {result_str}')

    def cb_slave_ready(self, msg):
        self.slave_ready = msg.data

    def cb_attitude(self, msg):
        """Extract yaw dari quaternion."""
        q0, q1, q2, q3 = msg.q
        self.current_yaw = math.atan2(
            2.0 * (q0 * q3 + q1 * q2),
            1.0 - 2.0 * (q2 * q2 + q3 * q3)
        )
        self.attitude_received = True

    # -------------------------------------------------------------------------
    # Vehicle commands
    # -------------------------------------------------------------------------

    def send_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = TARGET_SYSTEM_ID
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_command.publish(msg)

    def arm(self):
        self.send_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('>>> ARM command sent')

    def disarm(self):
        self.send_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
        self.get_logger().info('>>> DISARM command sent')

    def engage_offboard(self):
        self.send_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('>>> OFFBOARD mode command sent')

    # -------------------------------------------------------------------------
    # Setpoint publishers
    # -------------------------------------------------------------------------

    def pub_offboard_heartbeat(self, mode='position'):
        msg = OffboardControlMode()
        msg.position = (mode == 'position')
        msg.velocity = (mode == 'velocity')
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_offboard.publish(msg)

    def pub_position_setpoint(self, x, y, z, yaw=None):
        if yaw is None:
            yaw = self.origin_yaw  # Default ke origin_yaw, bukan 0
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw = yaw
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_setpoint.publish(msg)

    # -------------------------------------------------------------------------
    # Helpers
    # -------------------------------------------------------------------------

    def time_in_phase(self):
        return (self.tick - self.phase_start_tick) * DT

    def transition(self, new_state):
        self.get_logger().info(
            f'=== {self.state.name} -> {new_state.name} ===')
        self.state = new_state
        self.phase_start_tick = self.tick

    def _dist_xy(self, tx, ty):
        return math.sqrt((self.pos_x - tx) ** 2 + (self.pos_y - ty) ** 2)

    def _dist_z(self, tz):
        return abs(self.pos_z - tz)

    def _vel_xy(self):
        return math.sqrt(self.vel_x ** 2 + self.vel_y ** 2)

    def _reached_waypoint(self, tx, ty, tz):
        return (self._dist_xy(tx, ty) < POS_XY_THRESHOLD and
                self._dist_z(tz) < POS_Z_THRESHOLD and
                self._vel_xy() < VEL_THRESHOLD)

    def _compute_square_waypoints(self):
        side = SQUARE_SIDE_LENGTH_M
        z_target = self.origin_z - HOVER_ALTITUDE_M
        self.waypoints = [
            (self.origin_x,        self.origin_y,        z_target),
            (self.origin_x + side, self.origin_y,        z_target),
            (self.origin_x + side, self.origin_y + side, z_target),
            (self.origin_x,        self.origin_y + side, z_target),
            (self.origin_x,        self.origin_y,        z_target),
        ]
        self.get_logger().info('Waypoints (NED frame):')
        for i, (x, y, z) in enumerate(self.waypoints):
            self.get_logger().info(f'  WP{i}: ({x:.2f}, {y:.2f}, {z:.2f})')

    def check_safety(self):
        alt = self.origin_z - self.pos_z
        if alt > self.peak_altitude:
            self.peak_altitude = alt
        if alt > MAX_ALTITUDE_M:
            self.get_logger().error(f'!! MAX ALT BREACH: {alt:.2f}m')
            return True
        dist = math.sqrt((self.pos_x - self.origin_x) ** 2 +
                         (self.pos_y - self.origin_y) ** 2)
        if dist > MAX_HORIZONTAL_M:
            self.get_logger().error(f'!! MAX HORIZONTAL BREACH: {dist:.2f}m')
            return True
        return False

    def emergency_handler(self, signum, frame):
        if not self.emergency_triggered:
            self.emergency_triggered = True
            print('\n!! EMERGENCY ABORT — TRIGGERING LAND !!')

    def record_tracking_error(self, tx, ty, tz):
        self.tracking_errors.append(
            (self.pos_x - tx, self.pos_y - ty, self.pos_z - tz))

    # -------------------------------------------------------------------------
    # Main control loop
    # -------------------------------------------------------------------------

    def cmdloop(self):
        self.tick += 1

        flying = [FlightState.TAKEOFF, FlightState.HOVER_STABILIZE,
                  FlightState.MOVING_TO_WP, FlightState.HOVERING_AT_WP]

        if self.emergency_triggered and self.state in flying:
            self.transition(FlightState.LAND)

        if self.state in flying and self.check_safety():
            self.transition(FlightState.LAND)

        # === INIT ===
        if self.state == FlightState.INIT:
            if self.pos_received and self.attitude_received:
                yaw_deg = math.degrees(self.current_yaw)
                self.get_logger().info(
                    f'Pixhawk online. Pos: ({self.pos_x:.2f}, {self.pos_y:.2f}, '
                    f'{self.pos_z:.2f}), yaw={yaw_deg:.1f}°')
                self.transition(FlightState.BOOT)
            elif self.tick % 50 == 0:
                self.get_logger().info(
                    f'Waiting data... pos={self.pos_received} '
                    f'attitude={self.attitude_received}')

        # === BOOT ===
        elif self.state == FlightState.BOOT:
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.pos_x, self.pos_y, self.pos_z, yaw=self.current_yaw)

            if self.time_in_phase() >= 2.0:
                self.origin_x = self.pos_x
                self.origin_y = self.pos_y
                self.origin_z = self.pos_z
                self.origin_yaw = self.current_yaw  # RECORD initial yaw
                self.peak_altitude = 0.0

                yaw_deg = math.degrees(self.origin_yaw)
                self.get_logger().info(
                    f'Origin recorded: ({self.origin_x:.2f}, '
                    f'{self.origin_y:.2f}, {self.origin_z:.2f}), '
                    f'yaw={yaw_deg:.1f}° (drone akan TIDAK rotasi)')
                self._compute_square_waypoints()
                self.transition(FlightState.ARM_OFFBOARD)

        # === ARM_OFFBOARD ===
        elif self.state == FlightState.ARM_OFFBOARD:
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, self.origin_z)

            t = self.time_in_phase()
            if t < 0.5:
                pass
            elif t < 1.0:
                if self.tick % 5 == 0:
                    self.engage_offboard()
            elif t < 1.5:
                if self.tick % 5 == 0:
                    self.arm()
            elif self._offboard_acked and self._arm_acked:
                self.get_logger().info('✓ Offboard & ARM ACCEPTED.')
                self.transition(FlightState.TAKEOFF)
            elif t >= 5.0:
                self.get_logger().error('!! Arm timeout. Aborting.')
                self.transition(FlightState.ABORTED)

        # === TAKEOFF ===
        elif self.state == FlightState.TAKEOFF:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(self.origin_x, self.origin_y, target_z)

            alt = self.origin_z - self.pos_z

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[TAKEOFF] alt={alt:.2f}m vz={-self.vel_z:.2f}m/s')

            if self._dist_z(target_z) < POS_Z_THRESHOLD:
                self.get_logger().info(f'✓ Target altitude reached: {alt:.2f}m')
                self.transition(FlightState.HOVER_STABILIZE)

            if self.time_in_phase() > TAKEOFF_TIMEOUT_S:
                self.get_logger().error('!! Takeoff timeout.')
                self.transition(FlightState.LAND)

        # === HOVER_STABILIZE ===
        elif self.state == FlightState.HOVER_STABILIZE:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(self.origin_x, self.origin_y, target_z)

            alt = self.origin_z - self.pos_z
            dxy = self._dist_xy(self.origin_x, self.origin_y)
            vxy = self._vel_xy()

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[STABILIZE] alt={alt:.2f}m dxy={dxy:.2f}m '
                    f'vxy={vxy:.3f}m/s t={self.time_in_phase():.1f}s')

            stable = (dxy < POS_XY_THRESHOLD and
                      self._dist_z(target_z) < POS_Z_THRESHOLD and
                      vxy < VEL_THRESHOLD)

            if stable and self.time_in_phase() >= HOVER_STABILIZE_S and self.slave_ready:
                self.get_logger().info('✓ STABLE. Mulai trajectory.')
                self.wp_index = 1
                self.transition(FlightState.MOVING_TO_WP)

            if self.time_in_phase() > STABILIZE_TIMEOUT_S:
                self.get_logger().error('!! Stabilize timeout.')
                self.transition(FlightState.LAND)

        # === MOVING_TO_WP ===
        elif self.state == FlightState.MOVING_TO_WP:
            tx, ty, tz = self.waypoints[self.wp_index]
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(tx, ty, tz)
            self.record_tracking_error(tx, ty, tz)

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[MOVING -> WP{self.wp_index}] '
                    f'dxy={self._dist_xy(tx, ty):.2f}m '
                    f'vxy={self._vel_xy():.2f}m/s')

            if self._reached_waypoint(tx, ty, tz):
                self.get_logger().info(
                    f'>>> WP{self.wp_index} TERCAPAI '
                    f'(dxy={self._dist_xy(tx, ty):.3f}m)')
                self.transition(FlightState.HOVERING_AT_WP)

            if self.time_in_phase() > WAYPOINT_TIMEOUT_S:
                self.get_logger().error(
                    f'!! WP{self.wp_index} timeout.')
                self.transition(FlightState.LAND)

        # === HOVERING_AT_WP ===
        elif self.state == FlightState.HOVERING_AT_WP:
            tx, ty, tz = self.waypoints[self.wp_index]
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(tx, ty, tz)
            self.record_tracking_error(tx, ty, tz)

            t = self.time_in_phase()
            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[HOVERING @ WP{self.wp_index}] '
                    f't_left={WAYPOINT_HOLD_S - t:.1f}s')

            if t >= WAYPOINT_HOLD_S:
                self.wp_index += 1
                if self.wp_index < len(self.waypoints):
                    self.get_logger().info(f'=== Lanjut WP{self.wp_index} ===')
                    self.transition(FlightState.MOVING_TO_WP)
                else:
                    self.get_logger().info('✓ Semua waypoint selesai.')
                    self.transition(FlightState.LAND)

        # =====================================================================
        # LAND — METODE A: POSITION setpoint dengan xy lock di origin
        # =====================================================================
        elif self.state == FlightState.LAND:
            self.pub_offboard_heartbeat('position')

            # Compute target z: descent gradual dari hover altitude
            elapsed = self.time_in_phase()
            target_z_offset = -HOVER_ALTITUDE_M + (elapsed * LAND_VZ)
            target_z = self.origin_z + min(target_z_offset, 0.5)

            # LOCK xy di origin (yang HARUSNYA presisi)
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, target_z)

            alt = self.origin_z - self.pos_z

            # Track drift dari origin untuk metric eksperimen
            dxy_origin = self._dist_xy(self.origin_x, self.origin_y)
            if dxy_origin > self.land_drift_max:
                self.land_drift_max = dxy_origin

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[LAND-A] alt={alt:.2f}m dxy_origin={dxy_origin:.3f}m '
                    f'vz={self.vel_z:.2f}m/s')

            if alt < ON_GROUND_Z_TOL:
                self.get_logger().info(
                    f'✓ Touched ground (alt={alt:.2f}m). '
                    f'Final drift dxy={dxy_origin:.3f}m')
                self.transition(FlightState.DISARM)

            if self.time_in_phase() > 30.0:
                self.get_logger().warning('!! Land timeout. Force disarm.')
                self.transition(FlightState.DISARM)

        # === DISARM ===
        elif self.state == FlightState.DISARM:
            self.disarm()
            if self.time_in_phase() > 1.5:
                self._print_summary()
                self.transition(FlightState.DONE)

        # === ABORTED ===
        elif self.state == FlightState.ABORTED:
            self.disarm()
            if self.time_in_phase() > 1.5:
                self.transition(FlightState.DONE)

        # === DONE ===
        elif self.state == FlightState.DONE:
            rclpy.shutdown()

    def _print_summary(self):
        """Print mission summary dengan metric untuk eksperimen A/B."""
        dxy_final = self._dist_xy(self.origin_x, self.origin_y)

        self.get_logger().info('=' * 60)
        self.get_logger().info('MISSION SUMMARY — VARIANT A (Position-based LAND)')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Peak altitude         : {self.peak_altitude:.2f}m')
        self.get_logger().info(f'  Final dxy from origin : {dxy_final:.3f}m  <-- KEY METRIC')
        self.get_logger().info(f'  Max dxy during LAND   : {self.land_drift_max:.3f}m')
        self.get_logger().info('=' * 60)


def main(args=None):
    print('\n' + '=' * 70)
    print('SQUARE v9.1A — POSITION-based LAND')
    print('=' * 70)
    print(f'  Trajectory: persegi sisi {SQUARE_SIDE_LENGTH_M}m '
          f'di altitude {HOVER_ALTITUDE_M}m')
    print(f'  LAND method: position setpoint dengan xy lock di origin')
    print('=' * 70)
    response = input('Ketik "yes A" untuk lanjut, Enter untuk batal: ')
    if response.strip().lower() != 'yes a':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = OffboardSquareV9_1A()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
