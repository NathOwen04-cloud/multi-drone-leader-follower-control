"""
offboard_lemniscate_v9_1A_position_land.py
===========================================
Trajectory LEMNISCATE (figure-8) dengan kecepatan adjustable.

TRAJECTORY:
-----------
Drone fly figure-8 dengan:
- Diameter horizontal (sumbu X) : 5m
- Diameter vertikal (sumbu Y)   : 3m
- 1 loop = 2 oval (kanan + kiri)

Pakai Lemniscate of Gerono: x = a·sin(t), y = b·sin(t)·cos(t)
- a = diameter_x / 2
- b = diameter_y / 2

Dengan parameterisasi ini, t=0 di center (origin), t=π/2 di puncak kanan,
t=π balik ke center, t=3π/2 di puncak kiri, t=2π balik ke center.

WORKFLOW:
---------
INIT → BOOT → ARM_OFFBOARD → TAKEOFF → HOVER_STABILIZE
     → EXECUTE_LOBE_RIGHT (continuous oval kanan)
     → HOVER_CENTER (berhenti sejenak di center)        [stop-and-go]
     → EXECUTE_LOBE_LEFT (continuous oval kiri)
     → HOVER_CENTER_2 (berhenti lagi di center)         [stop-and-go]
     → LAND (Position-based) → DISARM → DONE

LAND METHOD: Position setpoint dengan xy lock di origin (Variant A).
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

# === LEMNISCATE TRAJECTORY ===
LEMNISCATE_DIAMETER_X = 5.0      # diameter horizontal (sumbu X total)
LEMNISCATE_DIAMETER_Y = 3.0      # diameter vertikal (sumbu Y total)
TRAJECTORY_SPEED_MS = 1.5        # m/s — kecepatan saat lemniscate

# === TIMING ===
HOVER_STABILIZE_S = 5.0
HOVER_CENTER_S = 3.0              # hover di center antara dua oval (stop-and-go)
HOVER_ORIGIN_AFTER_S = 3.0        # hover di origin setelah lemniscate selesai

# === TOLERANCE ===
POS_XY_THRESHOLD = 0.30
POS_Z_THRESHOLD = 0.30
VEL_THRESHOLD = 0.15

# === SAFETY ===
MAX_ALTITUDE_M = HOVER_ALTITUDE_M + 1.5
MAX_HORIZONTAL_M = LEMNISCATE_DIAMETER_X * 1.5
TAKEOFF_TIMEOUT_S = 20.0
STABILIZE_TIMEOUT_S = 90.0   # diperpanjang: menunggu slave_ready (handshake)
LOBE_TIMEOUT_S = 60.0

# === LANDING ===
LAND_VZ = 0.20
ON_GROUND_Z_TOL = 0.20

DT = 0.1


class FlightState(Enum):
    INIT = auto()
    BOOT = auto()
    ARM_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER_STABILIZE = auto()
    EXECUTE_LOBE_RIGHT = auto()
    HOVER_CENTER = auto()
    EXECUTE_LOBE_LEFT = auto()
    HOVER_CENTER_2 = auto()
    LAND = auto()
    DISARM = auto()
    DONE = auto()
    ABORTED = auto()


class OffboardLemniscateV9_1A(Node):
    def __init__(self):
        super().__init__('offboard_lemniscate_v9_1a')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/px4_2/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/px4_2/fmu/in/trajectory_setpoint', qos)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/px4_2/fmu/in/vehicle_command', qos)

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

        self.pos_x = self.pos_y = self.pos_z = 0.0
        self.vel_x = self.vel_y = self.vel_z = 0.0
        self.pos_received = False

        self.current_yaw = 0.0
        self.attitude_received = False

        self.slave_ready = False   # handshake dari follower node

        self.arming_state = 0
        self.nav_state = 0

        self._offboard_acked = False
        self._arm_acked = False

        self.origin_x = self.origin_y = self.origin_z = 0.0
        self.origin_yaw = 0.0

        # Lemniscate parameters
        self.lemn_a = LEMNISCATE_DIAMETER_X / 2.0  # amplitude X
        self.lemn_b = LEMNISCATE_DIAMETER_Y / 2.0  # amplitude Y
        self.lobe_total_time_s = 0.0  # waktu untuk 1 oval (half lemniscate)

        self.peak_altitude = 0.0
        self.tracking_errors = []
        self.land_drift_max = 0.0
        self.lobe_start_tick = 0

        self.state = FlightState.INIT
        self.tick = 0
        self.phase_start_tick = 0

        self.emergency_triggered = False
        signal.signal(signal.SIGINT, self.emergency_handler)

        self.timer = self.create_timer(DT, self.cmdloop)

        # Estimate lobe time (approximation: half perimeter)
        # Perimeter Lemniscate of Gerono untuk 1 lobe ~ π·a (approximate)
        approx_perimeter = math.pi * self.lemn_a
        self.lobe_total_time_s = approx_perimeter / TRAJECTORY_SPEED_MS

        print('=' * 70)
        print('Offboard Lemniscate (Figure-8) v9.1A — POSITION-based LAND')
        print('=' * 70)
        print(f'  LAND METHOD            : Position setpoint, xy lock di origin')
        print(f'  Target system ID       : {TARGET_SYSTEM_ID}')
        print(f'  Hover altitude         : {HOVER_ALTITUDE_M} m')
        print(f'  Lemniscate diameter X  : {LEMNISCATE_DIAMETER_X} m')
        print(f'  Lemniscate diameter Y  : {LEMNISCATE_DIAMETER_Y} m')
        print(f'  Trajectory speed       : {TRAJECTORY_SPEED_MS} m/s')
        print(f'  Estimated lobe time    : {self.lobe_total_time_s:.1f} s (per lobe)')
        print(f'  Stop at center         : {HOVER_CENTER_S} s (after each lobe)')
        print(f'  Max altitude (hard)    : {MAX_ALTITUDE_M} m')
        print(f'  Max horizontal (hard)  : {MAX_HORIZONTAL_M} m')
        print('=' * 70)
        print('\nTekan Ctrl+C kapan saja untuk EMERGENCY.\n')

    # -------------------------------------------------------------------------
    # Callbacks (sama dengan circle)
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

        result_str = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED',
                      3: 'UNSUPPORTED', 4: 'FAILED'}.get(msg.result, '?')
        cmd_str = {176: 'DO_SET_MODE', 400: 'ARM_DISARM',
                   21: 'NAV_LAND'}.get(msg.command, f'CMD_{msg.command}')
        self.get_logger().info(f'[ACK] {cmd_str} -> {result_str}')

    def cb_slave_ready(self, msg):
        self.slave_ready = msg.data

    def cb_attitude(self, msg):
        q0, q1, q2, q3 = msg.q
        self.current_yaw = math.atan2(
            2.0 * (q0 * q3 + q1 * q2),
            1.0 - 2.0 * (q2 * q2 + q3 * q3)
        )
        self.attitude_received = True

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

    def pub_offboard_heartbeat(self, mode='position'):
        msg = OffboardControlMode()
        msg.position = (mode == 'position')
        msg.velocity = (mode == 'velocity')
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_offboard.publish(msg)

    def pub_position_setpoint(self, x, y, z, yaw=None):
        if yaw is None:
            yaw = self.origin_yaw
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw = yaw
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_setpoint.publish(msg)

    def pub_position_velocity_setpoint(self, x, y, z, vx, vy, vz, yaw=None):
        if yaw is None:
            yaw = self.origin_yaw
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.velocity = [vx, vy, vz]
        msg.yaw = yaw
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_setpoint.publish(msg)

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

    def _compute_lemniscate_setpoint(self, t, lobe='right'):
        """
        Compute position + velocity untuk lobe lemniscate.
        Pakai parameterisasi:
            x(s) = a·sin(s)
            y(s) = b·sin(s)·cos(s)
        s = 0 di center, s = π/2 di puncak lobe, s = π balik ke center.

        Lobe 'right' (positive X): s dari 0 → π
        Lobe 'left' (negative X): s dari π → 2π (mirror)
        """
        # Map t (0 to lobe_total_time_s) ke s (0 to π)
        s = (t / self.lobe_total_time_s) * math.pi

        if lobe == 'right':
            x_local = self.lemn_a * math.sin(s)
            y_local = self.lemn_b * math.sin(s) * math.cos(s)
            # Derivatives untuk velocity feedforward
            ds_dt = math.pi / self.lobe_total_time_s
            vx_local = self.lemn_a * math.cos(s) * ds_dt
            vy_local = self.lemn_b * (math.cos(s)**2 - math.sin(s)**2) * ds_dt
        else:  # left lobe — mirror di X
            x_local = -self.lemn_a * math.sin(s)
            y_local = self.lemn_b * math.sin(s) * math.cos(s)
            ds_dt = math.pi / self.lobe_total_time_s
            vx_local = -self.lemn_a * math.cos(s) * ds_dt
            vy_local = self.lemn_b * (math.cos(s)**2 - math.sin(s)**2) * ds_dt

        # Translate ke world frame (origin = center lemniscate)
        x = self.origin_x + x_local
        y = self.origin_y + y_local
        z = self.origin_z - HOVER_ALTITUDE_M

        return x, y, z, vx_local, vy_local, 0.0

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
                  FlightState.EXECUTE_LOBE_RIGHT, FlightState.HOVER_CENTER,
                  FlightState.EXECUTE_LOBE_LEFT, FlightState.HOVER_CENTER_2]

        if self.emergency_triggered and self.state in flying:
            self.transition(FlightState.LAND)

        if self.state in flying and self.check_safety():
            self.transition(FlightState.LAND)

        # === INIT ===
        if self.state == FlightState.INIT:
            if self.pos_received and self.attitude_received:
                yaw_deg = math.degrees(self.current_yaw)
                self.get_logger().info(
                    f'Pixhawk online. Pos=({self.pos_x:.2f},'
                    f'{self.pos_y:.2f},{self.pos_z:.2f}) yaw={yaw_deg:.1f}°')
                self.transition(FlightState.BOOT)
            elif self.tick % 50 == 0:
                self.get_logger().info('Waiting Pixhawk data...')

        # === BOOT ===
        elif self.state == FlightState.BOOT:
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.pos_x, self.pos_y, self.pos_z, yaw=self.current_yaw)

            if self.time_in_phase() >= 2.0:
                self.origin_x = self.pos_x
                self.origin_y = self.pos_y
                self.origin_z = self.pos_z
                self.origin_yaw = self.current_yaw
                self.peak_altitude = 0.0

                yaw_deg = math.degrees(self.origin_yaw)
                self.get_logger().info(
                    f'Origin: ({self.origin_x:.2f},{self.origin_y:.2f},'
                    f'{self.origin_z:.2f}), yaw={yaw_deg:.1f}°')
                self.get_logger().info(
                    f'Lemniscate center = origin. Lobe right: +X, '
                    f'Lobe left: -X')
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
                self.get_logger().error('!! Arm timeout.')
                self.transition(FlightState.ABORTED)

        # === TAKEOFF ===
        elif self.state == FlightState.TAKEOFF:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, target_z)

            alt = self.origin_z - self.pos_z
            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[TAKEOFF] alt={alt:.2f}m vz={-self.vel_z:.2f}m/s')

            if self._dist_z(target_z) < POS_Z_THRESHOLD:
                self.get_logger().info(f'✓ Altitude reached: {alt:.2f}m')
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
                    f'vxy={vxy:.3f}m/s')

            stable = (dxy < POS_XY_THRESHOLD and
                      self._dist_z(target_z) < POS_Z_THRESHOLD and
                      vxy < VEL_THRESHOLD)

            if stable and self.time_in_phase() >= HOVER_STABILIZE_S and self.slave_ready:
                self.get_logger().info('✓ STABLE. Mulai lobe KANAN.')
                self.lobe_start_tick = self.tick
                self.transition(FlightState.EXECUTE_LOBE_RIGHT)

            if self.time_in_phase() > STABILIZE_TIMEOUT_S:
                self.get_logger().error('!! Stabilize timeout.')
                self.transition(FlightState.LAND)

        # =====================================================================
        # EXECUTE_LOBE_RIGHT — oval kanan (positive X)
        # =====================================================================
        elif self.state == FlightState.EXECUTE_LOBE_RIGHT:
            t = (self.tick - self.lobe_start_tick) * DT
            tx, ty, tz, vx, vy, vz = self._compute_lemniscate_setpoint(t, 'right')

            self.pub_offboard_heartbeat('position')
            self.pub_position_velocity_setpoint(tx, ty, tz, vx, vy, vz)
            self.record_tracking_error(tx, ty, tz)

            if self.tick % 10 == 0:
                progress = (t / self.lobe_total_time_s) * 100
                self.get_logger().info(
                    f'[LOBE-RIGHT] t={t:.1f}/{self.lobe_total_time_s:.1f}s '
                    f'progress={progress:.0f}% pos=({self.pos_x:.2f},{self.pos_y:.2f})')

            if t >= self.lobe_total_time_s:
                self.get_logger().info(
                    f'✓ Lobe KANAN selesai dalam {t:.1f}s.')
                self.transition(FlightState.HOVER_CENTER)

            if self.time_in_phase() > LOBE_TIMEOUT_S:
                self.get_logger().error('!! Lobe timeout.')
                self.transition(FlightState.LAND)

        # =====================================================================
        # HOVER_CENTER — berhenti sejenak di center (stop-and-go)
        # =====================================================================
        elif self.state == FlightState.HOVER_CENTER:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(self.origin_x, self.origin_y, target_z)
            self.record_tracking_error(self.origin_x, self.origin_y, target_z)

            t = self.time_in_phase()
            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[HOVER_CENTER] t_left={HOVER_CENTER_S - t:.1f}s '
                    f'dxy={self._dist_xy(self.origin_x, self.origin_y):.2f}m')

            if t >= HOVER_CENTER_S:
                self.get_logger().info('✓ Hover center selesai. Mulai lobe KIRI.')
                self.lobe_start_tick = self.tick
                self.transition(FlightState.EXECUTE_LOBE_LEFT)

        # =====================================================================
        # EXECUTE_LOBE_LEFT — oval kiri (negative X)
        # =====================================================================
        elif self.state == FlightState.EXECUTE_LOBE_LEFT:
            t = (self.tick - self.lobe_start_tick) * DT
            tx, ty, tz, vx, vy, vz = self._compute_lemniscate_setpoint(t, 'left')

            self.pub_offboard_heartbeat('position')
            self.pub_position_velocity_setpoint(tx, ty, tz, vx, vy, vz)
            self.record_tracking_error(tx, ty, tz)

            if self.tick % 10 == 0:
                progress = (t / self.lobe_total_time_s) * 100
                self.get_logger().info(
                    f'[LOBE-LEFT] t={t:.1f}/{self.lobe_total_time_s:.1f}s '
                    f'progress={progress:.0f}% pos=({self.pos_x:.2f},{self.pos_y:.2f})')

            if t >= self.lobe_total_time_s:
                self.get_logger().info(
                    f'✓ Lobe KIRI selesai dalam {t:.1f}s.')
                self.transition(FlightState.HOVER_CENTER_2)

            if self.time_in_phase() > LOBE_TIMEOUT_S:
                self.get_logger().error('!! Lobe timeout.')
                self.transition(FlightState.LAND)

        # === HOVER_CENTER_2 — stop-and-go akhir di center ===
        elif self.state == FlightState.HOVER_CENTER_2:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(self.origin_x, self.origin_y, target_z)
            self.record_tracking_error(self.origin_x, self.origin_y, target_z)

            t = self.time_in_phase()
            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[HOVER_CENTER_2] t_left={HOVER_ORIGIN_AFTER_S - t:.1f}s')

            if t >= HOVER_ORIGIN_AFTER_S:
                self.get_logger().info('✓ Lemniscate selesai. Land.')
                self.transition(FlightState.LAND)

        # =====================================================================
        # LAND — METODE A: Position setpoint dengan xy lock di origin
        # =====================================================================
        elif self.state == FlightState.LAND:
            self.pub_offboard_heartbeat('position')

            elapsed = self.time_in_phase()
            target_z_offset = -HOVER_ALTITUDE_M + (elapsed * LAND_VZ)
            target_z = self.origin_z + min(target_z_offset, 0.5)

            self.pub_position_setpoint(
                self.origin_x, self.origin_y, target_z)

            alt = self.origin_z - self.pos_z
            dxy_origin = self._dist_xy(self.origin_x, self.origin_y)
            if dxy_origin > self.land_drift_max:
                self.land_drift_max = dxy_origin

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[LAND-A] alt={alt:.2f}m dxy_origin={dxy_origin:.3f}m')

            if alt < ON_GROUND_Z_TOL:
                self.get_logger().info(
                    f'✓ Touched ground. Final dxy={dxy_origin:.3f}m')
                self.transition(FlightState.DISARM)

            if self.time_in_phase() > 30.0:
                self.get_logger().warning('!! Land timeout.')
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
        dxy_final = self._dist_xy(self.origin_x, self.origin_y)
        self.get_logger().info('=' * 60)
        self.get_logger().info('MISSION SUMMARY — LEMNISCATE Variant A')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Trajectory speed       : {TRAJECTORY_SPEED_MS} m/s')
        self.get_logger().info(f'  Lemniscate dim         : {LEMNISCATE_DIAMETER_X}m × {LEMNISCATE_DIAMETER_Y}m')
        self.get_logger().info(f'  Lobe time (estimate)   : {self.lobe_total_time_s:.1f} s per lobe')
        self.get_logger().info(f'  Peak altitude          : {self.peak_altitude:.2f}m')
        self.get_logger().info(f'  Final dxy from origin  : {dxy_final:.3f}m')
        self.get_logger().info(f'  Max dxy during LAND    : {self.land_drift_max:.3f}m')

        if self.tracking_errors:
            n = len(self.tracking_errors)
            rmse_x = math.sqrt(sum(e[0]**2 for e in self.tracking_errors) / n)
            rmse_y = math.sqrt(sum(e[1]**2 for e in self.tracking_errors) / n)
            rmse_z = math.sqrt(sum(e[2]**2 for e in self.tracking_errors) / n)
            self.get_logger().info(f'  Tracking RMSE X        : {rmse_x:.3f}m')
            self.get_logger().info(f'  Tracking RMSE Y        : {rmse_y:.3f}m')
            self.get_logger().info(f'  Tracking RMSE Z        : {rmse_z:.3f}m')
        self.get_logger().info('=' * 60)


def main(args=None):
    print('\n' + '=' * 70)
    print('LEMNISCATE v9.1A — POSITION-based LAND')
    print('=' * 70)
    print(f'  Dim: {LEMNISCATE_DIAMETER_X}m × {LEMNISCATE_DIAMETER_Y}m, '
          f'Altitude: {HOVER_ALTITUDE_M}m, Speed: {TRAJECTORY_SPEED_MS}m/s')
    print(f'  Pattern: figure-8, 1 loop (lobe kanan → stop center → lobe kiri)')
    print('=' * 70)
    response = input('Ketik "yes lemniscate A" untuk lanjut, Enter batal: ')
    if response.strip().lower() != 'yes lemniscate a':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = OffboardLemniscateV9_1A()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
