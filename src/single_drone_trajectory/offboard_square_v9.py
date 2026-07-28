"""
offboard_square_v9.py
=====================
Script Offboard mode untuk trajectory PERSEGI di hardware atau simulasi.

DESAIN v9:
----------
- Position-based takeoff (mirip Auto.Takeoff QGC, lebih reliable dari velocity ramp v8)
- HOVER_STABILIZE phase: drone harus benar-benar steady sebelum trajectory
- Stop-and-go: drone hover di tiap corner persegi sebelum lanjut
- ACK-based arming (dari v8)
- Adjustable parameter di top file
- Compatible simulasi (set TARGET_SYSTEM_ID=1) dan hardware (TARGET_SYSTEM_ID=2)

WORKFLOW:
---------
INIT → BOOT → ARM_OFFBOARD → TAKEOFF → HOVER_STABILIZE
     → MOVING_TO_WP(1..N) ↔ HOVERING_AT_WP(1..N)
     → LAND → DISARM → DONE

TRAJECTORY PERSEGI:
-------------------
Persegi 4 sisi dengan panjang SQUARE_SIDE_LENGTH_M.
Waypoints relatif terhadap titik takeoff (origin):

    WP3 ──────── WP2
     │            │
     │  square    │
     │            │
    WP0 ──────── WP1
     ↑
   takeoff (origin)

Order: takeoff → WP1 → WP2 → WP3 → WP4 (= WP0, kembali) → land

PARAMETER YANG BISA DI-ADJUST:
------------------------------
- HOVER_ALTITUDE_M : ketinggian hover
- SQUARE_SIDE_LENGTH_M : panjang sisi persegi
- HOVER_STABILIZE_S : durasi stabilize sebelum trajectory
- WAYPOINT_HOLD_S : durasi hover di tiap corner
- POS_XY_THRESHOLD : threshold "reached" untuk waypoint XY
- VEL_THRESHOLD : threshold drone "diam"

CARA PAKAI:
-----------
Hardware Owen:
    python3 offboard_square_v9.py

Simulasi PX4 SITL:
    1. Edit TARGET_SYSTEM_ID = 1 (default simulasi)
    2. Jalankan PX4 SITL + ROS2 + uXRCE-DDS Agent
    3. python3 offboard_square_v9.py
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
                           VehicleStatus, VehicleCommandAck)


# =============================================================================
# KONFIGURASI — adjust di sini sebelum jalankan
# =============================================================================

# Environment (1=simulasi PX4 SITL default, 2=hardware Owen)
TARGET_SYSTEM_ID = 2

# Altitude target hover
HOVER_ALTITUDE_M = 4.7

# === TRAJECTORY PERSEGI ===
SQUARE_SIDE_LENGTH_M = 3.0   # panjang sisi persegi

# === TIMING ===
HOVER_STABILIZE_S = 5.0       # stabilize di takeoff alt sebelum trajectory
WAYPOINT_HOLD_S   = 3.0       # hover di tiap corner persegi
PRE_LAND_HOLD_S   = 2.0       # hover di origin sebelum land

# === TOLERANCE (untuk waypoint dianggap "tercapai") ===
POS_XY_THRESHOLD = 0.30       # m, threshold XY hardware (longgar)
POS_Z_THRESHOLD  = 0.30       # m, threshold Z
VEL_THRESHOLD    = 0.15       # m/s, drone harus pelan/diam
                              # Note: untuk simulasi bisa ketat 0.08/0.15/0.05

# === SAFETY HARD LIMITS ===
MAX_ALTITUDE_M       = HOVER_ALTITUDE_M + 1.5   # 1.5m buffer di atas target
MAX_HORIZONTAL_M     = SQUARE_SIDE_LENGTH_M * 2.0  # 2x panjang sisi sebagai limit
TAKEOFF_TIMEOUT_S    = 20.0
WAYPOINT_TIMEOUT_S   = 20.0   # max waktu antar waypoint
STABILIZE_TIMEOUT_S  = 15.0   # max waktu hover stabilize

# === LANDING ===
LAND_VZ           = 0.20       # m/s descent rate
ON_GROUND_Z_TOL   = 0.20       # m, dianggap di tanah

# === CONTROL LOOP ===
DT = 0.1  # 10 Hz


# =============================================================================
# State Machine
# =============================================================================

class FlightState(Enum):
    INIT              = auto()
    BOOT              = auto()
    ARM_OFFBOARD      = auto()
    TAKEOFF           = auto()
    HOVER_STABILIZE   = auto()
    MOVING_TO_WP      = auto()
    HOVERING_AT_WP    = auto()
    LAND              = auto()
    DISARM            = auto()
    DONE              = auto()
    ABORTED           = auto()


# =============================================================================
# Node
# =============================================================================

class OffboardSquareV9(Node):
    def __init__(self):
        super().__init__('offboard_square_v9')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Publishers
        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        # Subscribers
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self.cb_position, qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack',
            self.cb_command_ack, qos)

        # Position state
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.vel_x = 0.0
        self.vel_y = 0.0
        self.vel_z = 0.0
        self.pos_received = False

        # Status state
        self.arming_state = 0
        self.nav_state = 0

        # ACK tracking
        self._offboard_acked = False
        self._arm_acked = False

        # Origin (di BOOT phase)
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.origin_z = 0.0

        # Waypoints (computed setelah origin recorded)
        self.waypoints = []
        self.wp_index = 0

        # Stats
        self.peak_altitude = 0.0
        self.tracking_errors = []  # untuk hitung RMSE post-flight

        # State machine
        self.state = FlightState.INIT
        self.tick = 0
        self.phase_start_tick = 0

        # Emergency
        self.emergency_triggered = False
        signal.signal(signal.SIGINT, self.emergency_handler)

        # Timer
        self.timer = self.create_timer(DT, self.cmdloop)

        # Print config
        print('=' * 70)
        print('Offboard Square Trajectory v9')
        print('=' * 70)
        print(f'  Target system ID       : {TARGET_SYSTEM_ID}')
        print(f'  Hover altitude         : {HOVER_ALTITUDE_M} m')
        print(f'  Square side length     : {SQUARE_SIDE_LENGTH_M} m')
        print(f'  Hover stabilize        : {HOVER_STABILIZE_S} s')
        print(f'  Waypoint hold          : {WAYPOINT_HOLD_S} s')
        print(f'  XY threshold           : {POS_XY_THRESHOLD} m')
        print(f'  Z threshold            : {POS_Z_THRESHOLD} m')
        print(f'  Velocity threshold     : {VEL_THRESHOLD} m/s')
        print(f'  Max altitude (hard)    : {MAX_ALTITUDE_M} m')
        print(f'  Max horizontal (hard)  : {MAX_HORIZONTAL_M} m')
        print('=' * 70)
        print('\nTekan Ctrl+C kapan saja untuk EMERGENCY LAND.\n')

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
            if msg.command == 176:    # DO_SET_MODE
                self._offboard_acked = True
            elif msg.command == 400:  # ARM_DISARM
                self._arm_acked = True

        result_str = {
            0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED',
            3: 'UNSUPPORTED', 4: 'FAILED', 5: 'IN_PROGRESS',
        }.get(msg.result, f'UNKNOWN({msg.result})')
        cmd_str = {
            176: 'DO_SET_MODE', 400: 'ARM_DISARM', 21: 'NAV_LAND',
        }.get(msg.command, f'CMD_{msg.command}')
        self.get_logger().info(f'[ACK] {cmd_str} -> {result_str}')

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
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_offboard.publish(msg)

    def pub_position_setpoint(self, x, y, z, yaw=0.0):
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw = yaw
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_setpoint.publish(msg)

    def pub_velocity_setpoint(self, vx, vy, vz):
        msg = TrajectorySetpoint()
        msg.position = [float('nan'), float('nan'), float('nan')]
        msg.velocity = [vx, vy, vz]
        msg.yaw = 0.0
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
        """Cek apakah drone sudah tercapai waypoint dan diam."""
        dxy = self._dist_xy(tx, ty)
        dz = self._dist_z(tz)
        vxy = self._vel_xy()
        return (dxy < POS_XY_THRESHOLD and
                dz < POS_Z_THRESHOLD and
                vxy < VEL_THRESHOLD)

    def _compute_square_waypoints(self):
        """Hitung waypoints persegi relatif terhadap origin."""
        side = SQUARE_SIDE_LENGTH_M
        # z_target dalam NED frame (negatif = di atas origin)
        z_target = self.origin_z - HOVER_ALTITUDE_M

        # Persegi: takeoff(origin) → utara → utara+timur → timur → kembali
        self.waypoints = [
            (self.origin_x,        self.origin_y,        z_target),   # WP0: origin (takeoff)
            (self.origin_x + side, self.origin_y,        z_target),   # WP1: utara
            (self.origin_x + side, self.origin_y + side, z_target),   # WP2: utara-timur
            (self.origin_x,        self.origin_y + side, z_target),   # WP3: timur
            (self.origin_x,        self.origin_y,        z_target),   # WP4: kembali origin
        ]
        self.get_logger().info(f'Waypoints computed (relatif ke origin):')
        for i, (x, y, z) in enumerate(self.waypoints):
            self.get_logger().info(
                f'  WP{i}: ({x:.2f}, {y:.2f}, {z:.2f})  '
                f'[alt={self.origin_z - z:.2f}m above origin]'
            )

    def check_safety(self):
        """Cek pelanggaran limit. Return True kalau ada masalah."""
        altitude_above_origin = self.origin_z - self.pos_z

        if altitude_above_origin > self.peak_altitude:
            self.peak_altitude = altitude_above_origin

        if altitude_above_origin > MAX_ALTITUDE_M:
            self.get_logger().error(
                f'!! MAX ALTITUDE BREACH! alt={altitude_above_origin:.2f}m')
            return True

        dx = self.pos_x - self.origin_x
        dy = self.pos_y - self.origin_y
        dist = math.sqrt(dx ** 2 + dy ** 2)
        if dist > MAX_HORIZONTAL_M:
            self.get_logger().error(
                f'!! MAX HORIZONTAL BREACH! dist={dist:.2f}m')
            return True

        return False

    def emergency_handler(self, signum, frame):
        if not self.emergency_triggered:
            self.emergency_triggered = True
            print('\n!! EMERGENCY ABORT — TRIGGERING LAND !!')

    def record_tracking_error(self, target_x, target_y, target_z):
        """Record error untuk RMSE calculation post-flight."""
        ex = self.pos_x - target_x
        ey = self.pos_y - target_y
        ez = self.pos_z - target_z
        self.tracking_errors.append((ex, ey, ez))

    # -------------------------------------------------------------------------
    # Main control loop
    # -------------------------------------------------------------------------

    def cmdloop(self):
        self.tick += 1

        # Emergency abort handling
        flying_states = [
            FlightState.TAKEOFF, FlightState.HOVER_STABILIZE,
            FlightState.MOVING_TO_WP, FlightState.HOVERING_AT_WP,
        ]
        if self.emergency_triggered and self.state in flying_states:
            self.transition(FlightState.LAND)

        if self.state in flying_states:
            if self.check_safety():
                self.transition(FlightState.LAND)

        # =====================================================================
        # INIT — tunggu data position dari Pixhawk
        # =====================================================================
        if self.state == FlightState.INIT:
            if self.pos_received:
                self.get_logger().info(
                    f'Pixhawk online. Initial position: '
                    f'x={self.pos_x:.2f}, y={self.pos_y:.2f}, z={self.pos_z:.2f}'
                )
                self.transition(FlightState.BOOT)
            elif self.tick % 50 == 0:
                self.get_logger().info('Waiting Pixhawk position data...')

        # =====================================================================
        # BOOT — record origin, kirim heartbeat setpoint (hold)
        # =====================================================================
        elif self.state == FlightState.BOOT:
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(self.pos_x, self.pos_y, self.pos_z)

            if self.time_in_phase() >= 2.0:
                self.origin_x = self.pos_x
                self.origin_y = self.pos_y
                self.origin_z = self.pos_z
                self.peak_altitude = 0.0
                self.get_logger().info(
                    f'Origin recorded: ({self.origin_x:.2f}, '
                    f'{self.origin_y:.2f}, {self.origin_z:.2f})'
                )
                self._compute_square_waypoints()
                self.transition(FlightState.ARM_OFFBOARD)

        # =====================================================================
        # ARM_OFFBOARD — switch mode + arm, verify ACK
        # =====================================================================
        elif self.state == FlightState.ARM_OFFBOARD:
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, self.origin_z)

            t = self.time_in_phase()

            if t < 0.5:
                pass  # heartbeat warmup
            elif t < 1.0:
                if self.tick % 5 == 0:
                    self.engage_offboard()
            elif t < 1.5:
                if self.tick % 5 == 0:
                    self.arm()
            elif self._offboard_acked and self._arm_acked:
                self.get_logger().info(
                    '✓ Offboard & ARM ACCEPTED. Starting TAKEOFF.')
                self.transition(FlightState.TAKEOFF)
            elif t >= 5.0:
                self.get_logger().error(
                    f'!! Arm timeout. offboard={self._offboard_acked} '
                    f'arm={self._arm_acked}. Aborting.')
                self.transition(FlightState.ABORTED)
            elif self.tick % 10 == 0:
                self.get_logger().info(
                    f'[ARM] waiting... t={t:.1f}s '
                    f'offboard={self._offboard_acked} arm={self._arm_acked}')

        # =====================================================================
        # TAKEOFF — position setpoint LANGSUNG ke target altitude
        # Mirip Auto.Takeoff QGC. PX4 controller compute thrust agresif.
        # Velocity di-clip otomatis ke MPC_TKO_SPEED.
        # =====================================================================
        elif self.state == FlightState.TAKEOFF:
            self.pub_offboard_heartbeat('position')
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, target_z)

            alt = self.origin_z - self.pos_z

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[TAKEOFF] alt={alt:.2f}m vz={-self.vel_z:.2f}m/s '
                    f'target={HOVER_ALTITUDE_M}m')

            # Cek target altitude tercapai
            if self._dist_z(target_z) < POS_Z_THRESHOLD:
                self.get_logger().info(
                    f'✓ Target altitude reached: {alt:.2f}m')
                self.transition(FlightState.HOVER_STABILIZE)

            # Timeout
            if self.time_in_phase() > TAKEOFF_TIMEOUT_S:
                self.get_logger().error(
                    f'!! Takeoff timeout. Current alt={alt:.2f}m. Landing.')
                self.transition(FlightState.LAND)

        # =====================================================================
        # HOVER_STABILIZE — hover di altitude target sampai BENAR-BENAR steady
        # Ini KRITIS: drone harus stable sebelum trajectory dimulai.
        # Mencegah "drone maju saat belum settle" issue.
        # =====================================================================
        elif self.state == FlightState.HOVER_STABILIZE:
            self.pub_offboard_heartbeat('position')
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, target_z)

            alt = self.origin_z - self.pos_z
            vxy = self._vel_xy()
            dxy = self._dist_xy(self.origin_x, self.origin_y)

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[STABILIZE] alt={alt:.2f}m dxy={dxy:.2f}m '
                    f'vxy={vxy:.3f}m/s t={self.time_in_phase():.1f}s')

            # Kalau drone stabil (mendekati origin xy + altitude + velocity rendah)
            # DAN sudah hover minimum HOVER_STABILIZE_S detik
            stable_now = (dxy < POS_XY_THRESHOLD and
                          self._dist_z(target_z) < POS_Z_THRESHOLD and
                          vxy < VEL_THRESHOLD)

            if stable_now and self.time_in_phase() >= HOVER_STABILIZE_S:
                self.get_logger().info(
                    '✓ Drone STABLE di hover. Mulai trajectory persegi.')
                self.wp_index = 1  # mulai dari WP1 (WP0 adalah origin)
                self.transition(FlightState.MOVING_TO_WP)

            # Timeout — drone tidak bisa stabilize
            if self.time_in_phase() > STABILIZE_TIMEOUT_S:
                self.get_logger().error(
                    f'!! Stabilize timeout. alt={alt:.2f}m vxy={vxy:.3f}m/s. '
                    'Landing tanpa trajectory.')
                self.transition(FlightState.LAND)

        # =====================================================================
        # MOVING_TO_WP — terbang ke waypoint berikutnya
        # =====================================================================
        elif self.state == FlightState.MOVING_TO_WP:
            tx, ty, tz = self.waypoints[self.wp_index]
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(tx, ty, tz)

            # Record error untuk RMSE
            self.record_tracking_error(tx, ty, tz)

            dxy = self._dist_xy(tx, ty)
            vxy = self._vel_xy()

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[MOVING -> WP{self.wp_index}] '
                    f'dxy={dxy:.2f}m vxy={vxy:.2f}m/s')

            # Waypoint tercapai
            if self._reached_waypoint(tx, ty, tz):
                self.get_logger().info(
                    f'>>> WP{self.wp_index} TERCAPAI (dxy={dxy:.3f}m)')
                self.transition(FlightState.HOVERING_AT_WP)

            # Timeout per waypoint
            if self.time_in_phase() > WAYPOINT_TIMEOUT_S:
                self.get_logger().error(
                    f'!! Waypoint timeout. WP{self.wp_index} '
                    f'dxy={dxy:.2f}m. Landing.')
                self.transition(FlightState.LAND)

        # =====================================================================
        # HOVERING_AT_WP — hover di waypoint sebelum lanjut (stop-and-go)
        # =====================================================================
        elif self.state == FlightState.HOVERING_AT_WP:
            tx, ty, tz = self.waypoints[self.wp_index]
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(tx, ty, tz)

            self.record_tracking_error(tx, ty, tz)

            t = self.time_in_phase()
            if self.tick % 10 == 0:
                t_left = WAYPOINT_HOLD_S - t
                self.get_logger().info(
                    f'[HOVERING @ WP{self.wp_index}] t_left={t_left:.1f}s')

            # Selesai hover
            if t >= WAYPOINT_HOLD_S:
                self.wp_index += 1

                if self.wp_index < len(self.waypoints):
                    self.get_logger().info(
                        f'=== Lanjut ke WP{self.wp_index} ===')
                    self.transition(FlightState.MOVING_TO_WP)
                else:
                    # Semua waypoint selesai, masuk LAND
                    self.get_logger().info(
                        '✓ Semua waypoint selesai. Pre-land hover.')
                    # Tambahan pre-land hold di origin sebelum descent
                    if PRE_LAND_HOLD_S > 0:
                        self.phase_start_tick = self.tick
                        # State tetap di HOVERING_AT_WP, tapi wp_index sudah past
                        # Jadi kita transition langsung ke LAND
                    self.transition(FlightState.LAND)

        # =====================================================================
        # LAND — descent gradual
        # =====================================================================
        elif self.state == FlightState.LAND:
            self.pub_offboard_heartbeat('velocity')
            self.pub_velocity_setpoint(0.0, 0.0, +LAND_VZ)

            alt = self.origin_z - self.pos_z

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[LAND] alt={alt:.2f}m vz={self.vel_z:.2f}m/s')

            if alt < ON_GROUND_Z_TOL:
                self.get_logger().info(
                    f'✓ Touched ground (alt={alt:.2f}m). Disarming.')
                self.transition(FlightState.DISARM)

            if self.time_in_phase() > 30.0:
                self.get_logger().warning('!! Land timeout. Force disarm.')
                self.transition(FlightState.DISARM)

        # =====================================================================
        # DISARM
        # =====================================================================
        elif self.state == FlightState.DISARM:
            self.disarm()
            if self.time_in_phase() > 1.5:
                self._print_summary()
                self.transition(FlightState.DONE)

        # =====================================================================
        # ABORTED — gagal pre-flight
        # =====================================================================
        elif self.state == FlightState.ABORTED:
            self.disarm()
            if self.time_in_phase() > 1.5:
                self.get_logger().error('!! Mission aborted before takeoff.')
                self.transition(FlightState.DONE)

        # =====================================================================
        # DONE
        # =====================================================================
        elif self.state == FlightState.DONE:
            rclpy.shutdown()

    def _print_summary(self):
        """Print mission summary."""
        self.get_logger().info('=' * 60)
        self.get_logger().info('MISSION SUMMARY')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Peak altitude  : {self.peak_altitude:.2f}m')

        if self.tracking_errors:
            errors = self.tracking_errors
            rmse_x = math.sqrt(sum(e[0] ** 2 for e in errors) / len(errors))
            rmse_y = math.sqrt(sum(e[1] ** 2 for e in errors) / len(errors))
            rmse_z = math.sqrt(sum(e[2] ** 2 for e in errors) / len(errors))
            self.get_logger().info(f'  Tracking RMSE X: {rmse_x:.3f}m')
            self.get_logger().info(f'  Tracking RMSE Y: {rmse_y:.3f}m')
            self.get_logger().info(f'  Tracking RMSE Z: {rmse_z:.3f}m')
            self.get_logger().info(f'  Samples        : {len(errors)}')

        self.get_logger().info('=' * 60)
        self.get_logger().info(
            'Untuk analisis detail, download ULog via QGC → Analyze')


# =============================================================================
# Main
# =============================================================================

def main(args=None):
    print('\n' + '=' * 70)
    print('SQUARE TRAJECTORY v9 — PRE-FLIGHT CHECKLIST')
    print('=' * 70)
    print('  □ Drone di lapang terbuka, area aman radius 20m')
    print('  □ Propeller terpasang kencang, posisi CW/CCW benar')
    print('  □ Cuaca tidak berangin (ideal pagi/sore)')
    print('  □ Baterai 3S FULL CHARGE (≥12.4V)')
    print('  □ GPS lock ≥14 satelit, eph<1.5m')
    print('  □ Pixhawk sudah kalibrasi gyro + horizon level')
    print('  □ uXRCE-DDS connected, timesync OK, payload rx>0')
    print('  □ Geofence active sebagai backup')
    print('  □ Anda berdiri ≥15m dari drone')
    print('  □ Ctrl+C siap untuk emergency land')
    print()
    print(f'  Trajectory: PERSEGI sisi {SQUARE_SIDE_LENGTH_M}m '
          f'di altitude {HOVER_ALTITUDE_M}m')
    print('=' * 70)
    response = input('Ketik "yes square" untuk lanjut, Enter untuk batal: ')
    if response.strip().lower() != 'yes square':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = OffboardSquareV9()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
