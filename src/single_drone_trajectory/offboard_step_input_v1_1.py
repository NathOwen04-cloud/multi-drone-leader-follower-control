"""
offboard_step_input_v1_1.py
===========================
Step input trajectory untuk Ziegler-Nichols closed-loop identification
pada MPC_XY_P (position controller PX4).

PERUBAHAN DARI v1:
------------------
- Print rate STEP phase dinaikkan dari 1 Hz (setiap 10 tick) ke 2 Hz
  (setiap 5 tick). Memberikan resolusi data 2× lebih tinggi untuk
  identifikasi peak/trough timing yang lebih presisi saat analisis.

PROSEDUR:
---------
1. Takeoff ke (0, 0, -5) — origin lokal NED.
2. Hover stabilize 5 detik di origin.
3. STEP TRIGGER: setpoint berubah instan dari (0, 0, -5) ke (3, 0, -5).
4. Hold step setpoint selama 30 detik (observasi response penuh).
5. Return ke origin (0, 0, -5) selama 5 detik.
6. Land menggunakan PX4 AUTO_LAND command.

CARA PAKAI:
-----------
1. Set MPC_XY_P di QGC untuk stage yang akan diuji (e.g., 0.50, 0.95, 1.50, ...).
2. Pastikan MPC_XY_VEL_MAX = 4.5, MPC_POS_MODE = 0 (Simple), MPC_TILTMAX_AIR = 35.
3. Run script dari laptop GCS.
4. Catat trial ID + nilai Kp di spreadsheet tracking.
5. Setelah land, ulog file otomatis tersimpan di SD card Pixhawk.

OUTPUT LOG MARKER:
------------------
Step trigger ter-log eksplisit dengan timestamp di console untuk memudahkan
analisis post-flight (cari "STEP TRIGGER" di log timestamp).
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


# =============================================================================
# KONFIGURASI EKSPERIMEN
# =============================================================================

TARGET_SYSTEM_ID = 2  # MAV_SYS_ID Pixhawk Owen

# --- Altitude ---
HOVER_ALTITUDE_M = 5.0

# --- Step input parameters ---
STEP_DISTANCE_M = 3.0       # step amplitude di sumbu X (NED: +X = North)
STEP_HOLD_S = 10.0          # durasi hold step setpoint untuk observasi response
HOVER_STABILIZE_S = 5.0     # stabilize di origin sebelum step
RETURN_HOLD_S = 5.0         # hold di origin setelah return, sebelum land

# --- Tolerance untuk transisi state ---
POS_XY_THRESHOLD = 0.30
POS_Z_THRESHOLD = 0.30
VEL_THRESHOLD = 0.15

# --- Safety abort thresholds ---
# Lateral deviation: drone melenceng dari sumbu X expected
MAX_LATERAL_DEV_M = 2.5
# Overshoot: drone melewati setpoint terlalu jauh (sinyal Kp > Ku)
MAX_OVERSHOOT_M = 8.0
# Altitude breach
MAX_ALTITUDE_M = HOVER_ALTITUDE_M + 1.5

# --- Timeouts ---
TAKEOFF_TIMEOUT_S = 20.0
STABILIZE_TIMEOUT_S = 15.0
RETURN_TIMEOUT_S = 15.0

DT = 0.1


class FlightState(Enum):
    INIT = auto()
    BOOT = auto()
    ARM_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER_STABILIZE = auto()
    STEP_INPUT = auto()           # HOLD step setpoint at (origin_x + 3, origin_y, takeoff_z)
    RETURN_TO_ORIGIN = auto()     # HOLD setpoint at origin
    LAND = auto()
    DONE = auto()
    ABORTED = auto()


class OffboardStepInputV1_1(Node):
    def __init__(self):
        super().__init__('offboard_step_input_v1_1')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self.cb_position, qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack',
            self.cb_command_ack, qos)
        self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude',
            self.cb_attitude, qos)

        self.pos_x = self.pos_y = self.pos_z = 0.0
        self.vel_x = self.vel_y = self.vel_z = 0.0
        self.pos_received = False

        self.current_yaw = 0.0
        self.attitude_received = False

        self.arming_state = 0
        self.nav_state = 0

        self._offboard_acked = False
        self._arm_acked = False

        self.origin_x = self.origin_y = self.origin_z = 0.0
        self.origin_yaw = 0.0

        # Tracking metrics
        self.peak_altitude = 0.0
        self.land_drift_max = 0.0
        self.step_trigger_tick = 0
        self.step_target_x = 0.0  # akan di-set saat STEP_INPUT mulai

        # Untuk analisis cepat di console: track max overshoot dan min undershoot
        self.step_max_x = -float('inf')
        self.step_min_x = float('inf')
        self.step_max_lateral = 0.0

        self.abort_reason = ''

        self.state = FlightState.INIT
        self.tick = 0
        self.phase_start_tick = 0

        self.emergency_triggered = False
        signal.signal(signal.SIGINT, self.emergency_handler)

        self.timer = self.create_timer(DT, self.cmdloop)

        print('=' * 70)
        print('Offboard Step Input v1.1 — ZN Identification untuk MPC_XY_P')
        print('=' * 70)
        print(f'  LAND METHOD            : PX4 AUTO_LAND (MAV_CMD_NAV_LAND)')
        print(f'  Target system ID       : {TARGET_SYSTEM_ID}')
        print(f'  Hover altitude         : {HOVER_ALTITUDE_M} m')
        print(f'  Step distance (X axis) : {STEP_DISTANCE_M} m')
        print(f'  Step hold duration     : {STEP_HOLD_S} s')
        print(f'  Max lateral dev (Y)    : {MAX_LATERAL_DEV_M} m')
        print(f'  Max overshoot (X)      : {MAX_OVERSHOOT_M} m')
        print(f'  Max altitude (hard)    : {MAX_ALTITUDE_M} m')
        print('=' * 70)
        print('\nPASTIKAN sudah set MPC_XY_P di QGC sebelum run script ini.')
        print('Tekan Ctrl+C kapan saja untuk EMERGENCY land.\n')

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

    def cb_attitude(self, msg):
        q0, q1, q2, q3 = msg.q
        self.current_yaw = math.atan2(
            2.0 * (q0 * q3 + q1 * q2),
            1.0 - 2.0 * (q2 * q2 + q3 * q3)
        )
        self.attitude_received = True

    # -------------------------------------------------------------------------
    # Helpers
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

    def check_safety(self):
        """Return (abort_flag, reason_string). Dipanggil setiap tick saat flying."""
        alt = self.origin_z - self.pos_z
        if alt > self.peak_altitude:
            self.peak_altitude = alt

        # Altitude breach
        if alt > MAX_ALTITUDE_M:
            return True, f'MAX ALT BREACH: {alt:.2f}m'

        # Lateral deviation (Y axis) — drone harusnya hanya bergerak di X
        # Hitung deviasi Y relatif terhadap origin (bukan dari setpoint Y current)
        lateral_dev = abs(self.pos_y - self.origin_y)
        if lateral_dev > self.step_max_lateral:
            self.step_max_lateral = lateral_dev
        if lateral_dev > MAX_LATERAL_DEV_M:
            return True, f'LATERAL DEV BREACH: |dy|={lateral_dev:.2f}m'

        # Overshoot — X position di luar [origin_x - 1, origin_x + STEP + MAX_OVERSHOOT]
        x_rel = self.pos_x - self.origin_x
        if x_rel > MAX_OVERSHOOT_M or x_rel < -1.5:
            return True, f'X RANGE BREACH: x_rel={x_rel:.2f}m'

        return False, ''

    def emergency_handler(self, signum, frame):
        if not self.emergency_triggered:
            self.emergency_triggered = True
            print('\n!! EMERGENCY ABORT — TRIGGERING LAND !!')
            self.abort_reason = 'USER_INTERRUPT (Ctrl+C)'

    # -------------------------------------------------------------------------
    # Main control loop
    # -------------------------------------------------------------------------

    def cmdloop(self):
        self.tick += 1

        flying = [FlightState.TAKEOFF, FlightState.HOVER_STABILIZE,
                  FlightState.STEP_INPUT, FlightState.RETURN_TO_ORIGIN]

        # Emergency from Ctrl+C
        if self.emergency_triggered and self.state in flying:
            self.transition(FlightState.LAND)

        # Safety check while flying
        if self.state in flying:
            abort, reason = self.check_safety()
            if abort:
                self.get_logger().error(f'!! SAFETY ABORT: {reason}')
                self.abort_reason = reason
                self.transition(FlightState.LAND)

        # === INIT ===
        if self.state == FlightState.INIT:
            if self.pos_received and self.attitude_received:
                self.get_logger().info(
                    f'Position+Attitude received. pos=({self.pos_x:.2f},'
                    f'{self.pos_y:.2f},{self.pos_z:.2f}), '
                    f'yaw={math.degrees(self.current_yaw):.1f}°')
                self.transition(FlightState.BOOT)
            elif self.tick % 50 == 0:
                self.get_logger().info('Waiting Pixhawk data...')

        # === BOOT — record origin ===
        elif self.state == FlightState.BOOT:
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.pos_x, self.pos_y, self.pos_z, yaw=self.current_yaw)

            if self.time_in_phase() >= 2.0:
                self.origin_x = self.pos_x
                self.origin_y = self.pos_y
                self.origin_z = self.pos_z
                self.origin_yaw = self.current_yaw

                yaw_deg = math.degrees(self.origin_yaw)
                self.get_logger().info(
                    f'Origin: ({self.origin_x:.2f},{self.origin_y:.2f},'
                    f'{self.origin_z:.2f}), yaw={yaw_deg:.1f}°')
                self.get_logger().info(
                    f'Step target: ({self.origin_x + STEP_DISTANCE_M:.2f},'
                    f'{self.origin_y:.2f},{self.origin_z - HOVER_ALTITUDE_M:.2f})')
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
                self.abort_reason = 'ARM_TIMEOUT'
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
                self.abort_reason = 'TAKEOFF_TIMEOUT'
                self.transition(FlightState.LAND)

        # === HOVER_STABILIZE — diam di origin sebelum step ===
        elif self.state == FlightState.HOVER_STABILIZE:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(self.origin_x, self.origin_y, target_z)

            alt = self.origin_z - self.pos_z
            dxy = self._dist_xy(self.origin_x, self.origin_y)
            vxy = self._vel_xy()

            if self.tick % 10 == 0:
                t_left = HOVER_STABILIZE_S - self.time_in_phase()
                self.get_logger().info(
                    f'[STABILIZE] t_left={t_left:.1f}s alt={alt:.2f}m '
                    f'dxy={dxy:.2f}m vxy={vxy:.3f}m/s')

            stable = (dxy < POS_XY_THRESHOLD and
                      self._dist_z(target_z) < POS_Z_THRESHOLD and
                      vxy < VEL_THRESHOLD)

            if stable and self.time_in_phase() >= HOVER_STABILIZE_S:
                # === LOG MARKER UNTUK ANALISIS POST-FLIGHT ===
                self.get_logger().info('=' * 60)
                self.get_logger().info(
                    f'>>> STEP TRIGGER <<< tick={self.tick} '
                    f'time_marker={self.tick * DT:.2f}s')
                self.get_logger().info(
                    f'  From: ({self.origin_x:.2f}, {self.origin_y:.2f}, {target_z:.2f})')
                self.get_logger().info(
                    f'  To  : ({self.origin_x + STEP_DISTANCE_M:.2f}, '
                    f'{self.origin_y:.2f}, {target_z:.2f})')
                self.get_logger().info('=' * 60)
                self.step_trigger_tick = self.tick
                self.step_target_x = self.origin_x + STEP_DISTANCE_M
                self.step_max_x = self.pos_x  # reset tracking
                self.step_min_x = self.pos_x
                self.step_max_lateral = 0.0
                self.transition(FlightState.STEP_INPUT)

            if self.time_in_phase() > STABILIZE_TIMEOUT_S:
                self.get_logger().error('!! Stabilize timeout.')
                self.abort_reason = 'STABILIZE_TIMEOUT'
                self.transition(FlightState.LAND)

        # === STEP_INPUT — hold step setpoint untuk observasi response ===
        elif self.state == FlightState.STEP_INPUT:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            target_x = self.step_target_x
            target_y = self.origin_y

            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(target_x, target_y, target_z)

            # Track extrema untuk console summary
            if self.pos_x > self.step_max_x:
                self.step_max_x = self.pos_x
            if self.pos_x < self.step_min_x:
                self.step_min_x = self.pos_x

            t = self.time_in_phase()
            t_since_step = (self.tick - self.step_trigger_tick) * DT

            if self.tick % 5 == 0:
                x_rel = self.pos_x - self.origin_x
                y_rel = self.pos_y - self.origin_y
                self.get_logger().info(
                    f'[STEP] t={t_since_step:.1f}/{STEP_HOLD_S:.0f}s '
                    f'x_rel={x_rel:+.3f}m (target={STEP_DISTANCE_M:.1f}) '
                    f'y_rel={y_rel:+.3f}m vx={self.vel_x:+.3f}m/s')

            if t >= STEP_HOLD_S:
                self.get_logger().info(
                    f'✓ Step phase selesai. Max x_rel={self.step_max_x - self.origin_x:.2f}m, '
                    f'Min x_rel={self.step_min_x - self.origin_x:.2f}m')
                self.transition(FlightState.RETURN_TO_ORIGIN)

        # === RETURN_TO_ORIGIN — kembali ke origin ===
        elif self.state == FlightState.RETURN_TO_ORIGIN:
            target_z = self.origin_z - HOVER_ALTITUDE_M
            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, target_z)

            t = self.time_in_phase()
            dxy = self._dist_xy(self.origin_x, self.origin_y)

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[RETURN] t={t:.1f}s dxy_origin={dxy:.2f}m '
                    f'vxy={self._vel_xy():.3f}m/s')

            stable_at_origin = (dxy < POS_XY_THRESHOLD and
                                self._vel_xy() < VEL_THRESHOLD)

            if stable_at_origin and t >= RETURN_HOLD_S:
                self.get_logger().info('✓ Kembali ke origin. Land.')
                self.transition(FlightState.LAND)

            if t > RETURN_TIMEOUT_S:
                self.get_logger().warning(
                    '!! Return timeout — land langsung dari posisi current.')
                self.abort_reason = self.abort_reason or 'RETURN_TIMEOUT'
                self.transition(FlightState.LAND)

        # === LAND — PX4 AUTO_LAND ===
        elif self.state == FlightState.LAND:
            if self.time_in_phase() < 0.5:
                self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                if self.tick % 5 == 0:
                    self.get_logger().info('>>> NAV_LAND command sent to PX4')

            self.pub_offboard_heartbeat('position')
            self.pub_position_setpoint(
                self.origin_x, self.origin_y, self.pos_z)

            alt = self.origin_z - self.pos_z
            dxy_origin = self._dist_xy(self.origin_x, self.origin_y)
            if dxy_origin > self.land_drift_max:
                self.land_drift_max = dxy_origin

            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[LAND] alt={alt:.2f}m dxy_origin={dxy_origin:.3f}m '
                    f'arm_state={self.arming_state}')

            if self.arming_state == 1:
                self.get_logger().info(
                    f'✓ Auto-disarmed by PX4. Final dxy={dxy_origin:.3f}m')
                self._print_summary()
                self.transition(FlightState.DONE)

            if self.time_in_phase() > 60.0:
                self.get_logger().warning('!! AUTO_LAND timeout.')
                self._print_summary()
                self.transition(FlightState.DONE)

        # === ABORTED ===
        elif self.state == FlightState.ABORTED:
            # Tidak terbang, langsung disarm
            self.send_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            if self.time_in_phase() > 1.5:
                self._print_summary()
                self.transition(FlightState.DONE)

        # === DONE ===
        elif self.state == FlightState.DONE:
            rclpy.shutdown()

    def _print_summary(self):
        max_overshoot = self.step_max_x - self.step_target_x
        max_undershoot = self.step_target_x - self.step_min_x
        final_dxy = self._dist_xy(self.origin_x, self.origin_y)

        self.get_logger().info('=' * 60)
        self.get_logger().info('STEP INPUT TRIAL — SUMMARY')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Step distance          : {STEP_DISTANCE_M} m (sumbu X)')
        self.get_logger().info(f'  Step hold duration     : {STEP_HOLD_S} s')
        self.get_logger().info(f'  Step trigger time      : {self.step_trigger_tick * DT:.2f}s')
        self.get_logger().info(f'  Peak altitude          : {self.peak_altitude:.2f}m')
        self.get_logger().info(f'  Max X reached (rel)    : {self.step_max_x - self.origin_x:+.3f}m')
        self.get_logger().info(f'  Min X reached (rel)    : {self.step_min_x - self.origin_x:+.3f}m')
        self.get_logger().info(f'  Max overshoot          : {max_overshoot:+.3f}m')
        self.get_logger().info(f'  Max undershoot         : {max_undershoot:+.3f}m')
        self.get_logger().info(f'  Max lateral dev (|y|)  : {self.step_max_lateral:.3f}m')
        self.get_logger().info(f'  Final dxy from origin  : {final_dxy:.3f}m')
        self.get_logger().info(f'  Max dxy during LAND    : {self.land_drift_max:.3f}m')
        if self.abort_reason:
            self.get_logger().info(f'  ABORT REASON           : {self.abort_reason}')
        self.get_logger().info('=' * 60)
        self.get_logger().info('REMINDER: Catat trial ID + nilai Kp di spreadsheet')
        self.get_logger().info('  Log .ulg tersimpan otomatis di SD card Pixhawk.')
        self.get_logger().info('=' * 60)


def main(args=None):
    print('\n' + '=' * 70)
    print('STEP INPUT v1.1 — ZN Identification untuk MPC_XY_P')
    print('=' * 70)
    print(f'  Step: {STEP_DISTANCE_M}m sumbu X dari hover di {HOVER_ALTITUDE_M}m altitude')
    print(f'  Hold step: {STEP_HOLD_S}s, Return: {RETURN_HOLD_S}s')
    print(f'  AUTO_LAND di akhir')
    print('=' * 70)
    print('CHECKLIST sebelum run:')
    print('  [ ] MPC_XY_P di QGC sudah diset untuk stage ini?')
    print('  [ ] MPC_XY_VEL_MAX = 4.5 m/s?')
    print('  [ ] MPC_POS_MODE = 0 (Simple)?')
    print('  [ ] MPC_TILTMAX_AIR = 35°?')
    print('  [ ] Geofence MAX_HOR_DIST >= 10m?')
    print('  [ ] Area lapangan clear radius >= 12m?')
    print('  [ ] Battery > 80%?')
    print('  [ ] Trial ID disiapkan untuk catatan?')
    print('=' * 70)
    response = input('Ketik "yes step input" untuk lanjut, Enter batal: ')
    if response.strip().lower() != 'yes step input':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = OffboardStepInputV1_1()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
