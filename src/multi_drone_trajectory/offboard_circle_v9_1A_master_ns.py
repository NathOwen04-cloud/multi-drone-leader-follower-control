"""
offboard_circle_v9_1A_position_land.py
=======================================
Trajectory CIRCLE continuous dengan kecepatan adjustable.

TRAJECTORY:
-----------
Drone fly continuous circle dengan diameter 5m (radius 2.5m) di
HOVER_ALTITUDE_M = 5.0m. Speed dikontrol via TRAJECTORY_SPEED_MS.

WORKFLOW:
---------
INIT → BOOT → ARM_OFFBOARD → TAKEOFF → HOVER_STABILIZE
     → EXECUTE_CIRCLE (continuous) → RETURN_TO_ORIGIN → HOVER_ORIGIN
     → LAND (Position-based) → DISARM → DONE

LAND METHOD: Position setpoint dengan xy lock di origin (Variant A).

VERSI NAMESPACE: topic di /px4_2 (master). Menunggu handshake /swarm/slave_ready
dari swarm_follower_ns.py sebelum mengeksekusi circle (biar slave sudah di formasi).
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

# Altitude
HOVER_ALTITUDE_M = 5.0

# === CIRCLE TRAJECTORY ===
CIRCLE_DIAMETER_M = 5.0          # diameter circle
CIRCLE_RADIUS_M = CIRCLE_DIAMETER_M / 2.0  # = 2.5m
TRAJECTORY_SPEED_MS = 1.5        # m/s — kecepatan drone saat circle
                                 # adjustable untuk eksperimen waktu tempuh

# === TIMING ===
HOVER_STABILIZE_S = 5.0
HOVER_ORIGIN_AFTER_S = 3.0       # hover di origin setelah circle selesai
PRE_LAND_HOLD_S = 2.0

# === TOLERANCE ===
POS_XY_THRESHOLD = 0.30
POS_Z_THRESHOLD = 0.30
VEL_THRESHOLD = 0.15

# === SAFETY ===
MAX_ALTITUDE_M = HOVER_ALTITUDE_M + 1.5
MAX_HORIZONTAL_M = CIRCLE_RADIUS_M * 2.5  # sedikit lebih besar dari diameter
TAKEOFF_TIMEOUT_S = 20.0
STABILIZE_TIMEOUT_S = 90.0   # diperpanjang: menunggu slave_ready (handshake)
RETURN_TIMEOUT_S = 20.0

# === LANDING ===
LAND_VZ = 0.20
ON_GROUND_Z_TOL = 0.20

DT = 0.1

# --- Arming GIGIH (tahan link tersendat / DDS gap) ---
NAV_STATE_OFFBOARD = 14
ARMING_STATE_ARMED = 2
OFFBOARD_WARMUP_S = 2.0      # stream offboard dulu sebelum kirim command
ARM_RETRY_S       = 0.5      # ulangi perintah offboard/arm tiap interval ini
ARM_MAX_S         = 60.0     # batas total sebelum menyerah (dulu 5s)


class FlightState(Enum):
    INIT = auto()
    BOOT = auto()
    ARM_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER_STABILIZE = auto()
    EXECUTE_CIRCLE = auto()        # NEW: continuous circle
    RETURN_TO_ORIGIN = auto()      # NEW: kembali ke titik awal
    HOVER_ORIGIN = auto()          # NEW: hover di origin sebelum land
    LAND = auto()
    DISARM = auto()
    DONE = auto()
    ABORTED = auto()


class OffboardCircleV9_1A(Node):
    def __init__(self):
        super().__init__('offboard_circle_v9_1a')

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
        self._last_arm_tick = 0

        # Origin
        self.origin_x = self.origin_y = self.origin_z = 0.0
        self.origin_yaw = 0.0

        # Circle parameters (computed setelah origin)
        self.circle_center_x = 0.0
        self.circle_center_y = 0.0
        self.circle_total_time_s = 0.0  # waktu untuk 1 loop circle

        self.peak_altitude = 0.0
        self.tracking_errors = []
        self.land_drift_max = 0.0
        self.circle_start_tick = 0

        self.state = FlightState.INIT
        self.tick = 0
        self.phase_start_tick = 0

        self.emergency_triggered = False
        signal.signal(signal.SIGINT, self.emergency_handler)

        self.timer = self.create_timer(DT, self.cmdloop)

        # Print config
        circumference = 2 * math.pi * CIRCLE_RADIUS_M
        estimated_time = circumference / TRAJECTORY_SPEED_MS

        print('=' * 70)
        print('Offboard Circle Trajectory v9.1A — POSITION-based LAND')
        print('=' * 70)
        print(f'  LAND METHOD            : Position setpoint, xy lock di origin')
        print(f'  Target system ID       : {TARGET_SYSTEM_ID}')
        print(f'  Hover altitude         : {HOVER_ALTITUDE_M} m')
        print(f'  Circle diameter        : {CIRCLE_DIAMETER_M} m')
        print(f'  Circle radius          : {CIRCLE_RADIUS_M} m')
        print(f'  Trajectory speed       : {TRAJECTORY_SPEED_MS} m/s')
        print(f'  Estimated circle time  : {estimated_time:.1f} s')
        print(f'  Hover stabilize        : {HOVER_STABILIZE_S} s')
        print(f'  Max altitude (hard)    : {MAX_ALTITUDE_M} m')
        print(f'  Max horizontal (hard)  : {MAX_HORIZONTAL_M} m')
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
            yaw = self.origin_yaw
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw = yaw
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_setpoint.publish(msg)

    def pub_position_velocity_setpoint(self, x, y, z, vx, vy, vz, yaw=None):
        """Position + velocity feedforward untuk smooth trajectory tracking."""
        if yaw is None:
            yaw = self.origin_yaw
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.velocity = [vx, vy, vz]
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

    def _reached_point(self, tx, ty, tz):
        return (self._dist_xy(tx, ty) < POS_XY_THRESHOLD and
                self._dist_z(tz) < POS_Z_THRESHOLD and
                self._vel_xy() < VEL_THRESHOLD)

    def _setup_circle(self):
        """Compute parameter circle setelah origin recorded."""
        # Center circle = origin + offset radius ke +Y (East)
        # Drone start di edge circle (di origin), terbang counter-clockwise
        self.circle_center_x = self.origin_x
        self.circle_center_y = self.origin_y + CIRCLE_RADIUS_M

        # Total time untuk 1 loop
        circumference = 2 * math.pi * CIRCLE_RADIUS_M
        self.circle_total_time_s = circumference / TRAJECTORY_SPEED_MS

        self.get_logger().info(
            f'Circle setup: center=({self.circle_center_x:.2f}, '
            f'{self.circle_center_y:.2f}), radius={CIRCLE_RADIUS_M}m')
        self.get_logger().info(
            f'Circumference={circumference:.2f}m, '
            f'time={self.circle_total_time_s:.1f}s')

    def _compute_circle_setpoint(self, t):
        """
        Compute position + velocity di waktu t (0 to circle_total_time_s).
        Drone start di origin (= edge circle), CCW direction.
        """
        # Progress 0 to 2*pi
        omega = TRAJECTORY_SPEED_MS / CIRCLE_RADIUS_M  # angular velocity (rad/s)
        # theta start dari -pi/2 (drone di South edge dari center)
        # supaya drone start di origin (y = center_y - radius = origin_y)
        theta = -math.pi / 2 + omega * t

        # Position
        x = self.circle_center_x + CIRCLE_RADIUS_M * math.cos(theta)
        y = self.circle_center_y + CIRCLE_RADIUS_M * math.sin(theta)
        z = self.origin_z - HOVER_ALTITUDE_M

        # Velocity (tangent ke circle, CCW)
        vx = -CIRCLE_RADIUS_M * omega * math.sin(theta)
        vy = CIRCLE_RADIUS_M * omega * math.cos(theta)
        vz = 0.0

        return x, y, z, vx, vy, vz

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
                  FlightState.EXECUTE_CIRCLE, FlightState.RETURN_TO_ORIGIN,
                  FlightState.HOVER_ORIGIN]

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
                self._setup_circle()
                self.transition(FlightState.ARM_OFFBOARD)

        # === ARM_OFFBOARD ===
        elif self.state == FlightState.ARM_OFFBOARD:
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, self.origin_z)

            t = self.time_in_phase()
            is_offboard = (self.nav_state == NAV_STATE_OFFBOARD)
            is_armed = (self.arming_state == ARMING_STATE_ARMED)

            # Arming GIGIH: warmup stream dulu, lalu ulangi offboard+arm terus
            # (berbasis STATE, bukan ACK) sampai benar-benar armed+offboard.
            # Tahan terhadap DDS gap: percobaan berulang akan mengenai jendela
            # bebas-gap dan berhasil.
            if is_armed and is_offboard:
                self.get_logger().info('✓ Offboard & ARMED (state).')
                self.transition(FlightState.TAKEOFF)
            elif t >= OFFBOARD_WARMUP_S and (self.tick - self._last_arm_tick) * DT >= ARM_RETRY_S:
                self._last_arm_tick = self.tick
                if not is_offboard:
                    self.get_logger().info('  retry: DO_SET_MODE Offboard...')
                    self.engage_offboard()
                elif not is_armed:
                    self.get_logger().info('  retry: ARM...')
                    self.arm()

            if t > ARM_MAX_S:
                self.get_logger().error('!! Arm timeout %.0fs (kemungkinan link). Abort.' % ARM_MAX_S)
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
                    f'vxy={vxy:.3f}m/s t={self.time_in_phase():.1f}s')

            stable = (dxy < POS_XY_THRESHOLD and
                      self._dist_z(target_z) < POS_Z_THRESHOLD and
                      vxy < VEL_THRESHOLD)

            if stable and self.time_in_phase() >= HOVER_STABILIZE_S and self.slave_ready:
                self.get_logger().info('✓ STABLE + SLAVE READY. Mulai circle.')
                self.circle_start_tick = self.tick
                self.transition(FlightState.EXECUTE_CIRCLE)
            elif stable and self.time_in_phase() >= HOVER_STABILIZE_S:
                if self.tick % 20 == 0:
                    self.get_logger().info('  Master stabil, menunggu slave_ready (handshake follower)...')

            if self.time_in_phase() > STABILIZE_TIMEOUT_S:
                self.get_logger().error('!! Stabilize timeout.')
                self.transition(FlightState.LAND)

        # =====================================================================
        # EXECUTE_CIRCLE — continuous circle trajectory
        # =====================================================================
        elif self.state == FlightState.EXECUTE_CIRCLE:
            t = (self.tick - self.circle_start_tick) * DT

            # Compute target position + velocity di waktu t
            tx, ty, tz, vx, vy, vz = self._compute_circle_setpoint(t)

            self.pub_offboard_heartbeat('position')
            self.pub_position_velocity_setpoint(tx, ty, tz, vx, vy, vz)
            self.record_tracking_error(tx, ty, tz)

            if self.tick % 10 == 0:
                progress = (t / self.circle_total_time_s) * 100
                self.get_logger().info(
                    f'[CIRCLE] t={t:.1f}/{self.circle_total_time_s:.1f}s '
                    f'progress={progress:.0f}% '
                    f'pos=({self.pos_x:.2f},{self.pos_y:.2f}) '
                    f'tgt=({tx:.2f},{ty:.2f})')

            # Circle selesai (1 loop)
            if t >= self.circle_total_time_s:
                self.get_logger().info(
                    f'✓ Circle selesai dalam {t:.1f}s. Return to origin.')
                self.transition(FlightState.RETURN_TO_ORIGIN)

        # === RETURN_TO_ORIGIN ===
        elif self.state == FlightState.RETURN_TO_ORIGIN:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, target_z)
            self.record_tracking_error(self.origin_x, self.origin_y, target_z)

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[RETURN] dxy={self._dist_xy(self.origin_x, self.origin_y):.2f}m '
                    f'vxy={self._vel_xy():.2f}m/s')

            if self._reached_point(self.origin_x, self.origin_y, target_z):
                self.get_logger().info('✓ Origin tercapai.')
                self.transition(FlightState.HOVER_ORIGIN)

            if self.time_in_phase() > RETURN_TIMEOUT_S:
                self.get_logger().error('!! Return timeout.')
                self.transition(FlightState.LAND)

        # === HOVER_ORIGIN ===
        elif self.state == FlightState.HOVER_ORIGIN:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(self.origin_x, self.origin_y, target_z)

            t = self.time_in_phase()
            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[HOVER_ORIGIN] t_left={HOVER_ORIGIN_AFTER_S - t:.1f}s')

            if t >= HOVER_ORIGIN_AFTER_S:
                self.get_logger().info('✓ Hover origin selesai. Land.')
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
                    f'[LAND-A] alt={alt:.2f}m dxy_origin={dxy_origin:.3f}m '
                    f'vz={self.vel_z:.2f}m/s')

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
        self.get_logger().info('MISSION SUMMARY — CIRCLE Variant A')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Trajectory speed       : {TRAJECTORY_SPEED_MS} m/s')
        self.get_logger().info(f'  Circle diameter        : {CIRCLE_DIAMETER_M} m')
        self.get_logger().info(f'  Theoretical loop time  : {self.circle_total_time_s:.1f} s')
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
    print('CIRCLE v9.1A — POSITION-based LAND')
    print('=' * 70)
    print(f'  Diameter: {CIRCLE_DIAMETER_M}m, Altitude: {HOVER_ALTITUDE_M}m, '
          f'Speed: {TRAJECTORY_SPEED_MS}m/s')
    print('=' * 70)
    response = input('Ketik "yes circle A" untuk lanjut, Enter batal: ')
    if response.strip().lower() != 'yes circle a':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = OffboardCircleV9_1A()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
