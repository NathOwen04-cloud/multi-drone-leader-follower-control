"""
offboard_forward_back_v1.py
===========================
Move forward → land → disarm → user confirm → return back → land → disarm.

Input via terminal:
  - Jarak (m)
  - Kecepatan (m/s)
  - Altitude (m, default 5.0)
  - Konfirmasi untuk start

PROSEDUR LENGKAP:
-----------------
LEG 1 (Forward, +X arah North):
  1. Takeoff dari posisi awal ke altitude target
  2. Hover stabilize 5s
  3. Move forward sejauh `distance` @ `speed` m/s
  4. Hover singkat 2s di endpoint
  5. PX4 AUTO_LAND
  6. Tunggu auto-disarm

KONFIRMASI USER (mid-mission, via terminal background thread):
  - Tekan ENTER untuk takeoff + RETURN, Ctrl+C untuk batal

LEG 2 (Backward, -X kembali ke origin):
  7. Takeoff lagi dari posisi sekarang
  8. Hover stabilize 5s
  9. Move backward kembali ke origin @ speed m/s (dengan altitude & speed yang sama)
  10. Hover singkat 2s di origin
  11. PX4 AUTO_LAND
  12. Tunggu auto-disarm → DONE

FRAME & YAW:
  - NED (North-East-Down)
  - Yaw LOCK ke 0.0 rad (menghadap North) sepanjang misi
  - Leg 2: drone fly backward secara body-frame (tilt back, no yaw rotation)

PARAMETER PX4 PRE-RUN (set sesuai kecepatan yang dipakai):
  param set MPC_XY_VEL_MAX 4.5    # naik kalau speed > 3 m/s
  param set MPC_POS_MODE 0
  param set MPC_TILTMAX_AIR 45
  param save
"""

import signal
import math
import threading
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
# KONFIGURASI
# ============================================================================= 

TARGET_SYSTEM_ID = 1
DRONE_NAMESPACE = ''
VEHICLE_STATUS_TOPIC_NAME = 'vehicle_status_v2'
VEHICLE_LOCAL_POSITION_TOPIC_NAME = 'vehicle_local_position_v1'

# Yaw lock
FIXED_YAW = 0.0   # rad — menghadap North

# Tolerance
POS_XY_THRESHOLD = 0.5
POS_Z_THRESHOLD = 0.30
VEL_THRESHOLD = 0.20

# Phase durations
HOVER_STABILIZE_S = 5.0
ENDPOINT_HOLD_S = 2.0

# Timeouts
TAKEOFF_TIMEOUT_S = 25.0
STABILIZE_TIMEOUT_S = 15.0
MOVE_TIMEOUT_BUFFER = 8.0
DISARM_TIMEOUT_S = 40.0
LAND_TIMEOUT_S = 30.0

# Safety abort
MAX_LATERAL_DEV_M = 5.0
MAX_ALT_DEV_M = 3.0
MAX_OVERSHOOT_M = 8.0

DT = 0.1


def topic(suffix):
    return f'{DRONE_NAMESPACE}{suffix}'


class FlightState(Enum):
    INIT = auto()
    BOOT = auto()
    ARM_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER_STABILIZE = auto()
    MOVE = auto()
    HOVER_AT_TARGET = auto()
    LAND = auto()
    WAIT_DISARM = auto()
    WAIT_USER_CONFIRM = auto()
    DONE = auto()
    ABORTED = auto()


class ForwardBackNode(Node):
    def __init__(self, distance, speed, altitude):
        super().__init__('forward_back_node')

        # User inputs
        self.user_distance = distance
        self.user_speed = speed
        self.user_altitude = altitude

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST, depth=10)

        # Publishers
        self.pub_offboard = self.create_publisher(
            OffboardControlMode, topic('/fmu/in/offboard_control_mode'), qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, topic('/fmu/in/trajectory_setpoint'), qos)
        self.pub_command = self.create_publisher(
            VehicleCommand, topic('/fmu/in/vehicle_command'), qos)

        # Subscribers
        self.create_subscription(
            VehicleLocalPosition,
            topic(f'/fmu/out/{VEHICLE_LOCAL_POSITION_TOPIC_NAME}'),
            self.cb_position, qos)
        self.create_subscription(
            VehicleStatus, topic(f'/fmu/out/{VEHICLE_STATUS_TOPIC_NAME}'),
            self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, topic('/fmu/out/vehicle_command_ack'),
            self.cb_command_ack, qos)
        self.create_subscription(
            VehicleAttitude, topic('/fmu/out/vehicle_attitude'),
            self.cb_attitude, qos)

        # State variables
        self.pos_x = self.pos_y = self.pos_z = 0.0
        self.vel_x = self.vel_y = self.vel_z = 0.0
        self.pos_received = False
        self.attitude_received = False
        self.arming_state = 0
        self.nav_state = 0
        self._offboard_acked = False
        self._arm_acked = False

        # Origin (saved at BOOT - leg 1)
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.origin_z = 0.0   # ground level z reference

        # Leg state
        self.leg = 1                # 1 = forward, 2 = backward
        self.leg_start_x = 0.0
        self.leg_target_x = 0.0
        self.leg_direction = 1.0    # +1 forward, -1 backward

        # User confirm
        self.user_confirm = False
        self.confirm_thread = None

        # FSM
        self.state = FlightState.INIT
        self.tick = 0
        self.phase_start_tick = 0

        self.emergency_triggered = False
        signal.signal(signal.SIGINT, self.emergency_handler)

        self.timer = self.create_timer(DT, self.cmdloop)

        # Print summary
        expected_move_t = self.user_distance / self.user_speed
        print('=' * 72)
        print('Forward-Back Simulasi v1')
        print('=' * 72)
        print(f'  Distance        : {self.user_distance} m')
        print(f'  Speed           : {self.user_speed} m/s')
        print(f'  Altitude        : {self.user_altitude} m')
        print(f'  Yaw lock        : {FIXED_YAW} rad (NORTH)')
        print(f'  Expected MOVE   : {expected_move_t:.2f}s per leg')
        print(f'  Total estimasi  : ~{(expected_move_t + 30)*2:.0f}s')
        print('=' * 72)
        print('Ctrl+C kapan saja untuk emergency LAND.\n')

    # ---------- Callbacks ----------

    def cb_position(self, msg):
        self.pos_x = msg.x; self.pos_y = msg.y; self.pos_z = msg.z
        self.vel_x = msg.vx; self.vel_y = msg.vy; self.vel_z = msg.vz
        self.pos_received = True

    def cb_status(self, msg):
        self.arming_state = msg.arming_state
        self.nav_state = msg.nav_state

    def cb_command_ack(self, msg):
        if msg.result == 0 and self.state == FlightState.ARM_OFFBOARD:
            if msg.command == 176: self._offboard_acked = True
            elif msg.command == 400: self._arm_acked = True
        result_str = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED'}.get(msg.result, '?')
        cmd_str = {176: 'DO_SET_MODE', 400: 'ARM_DISARM', 21: 'NAV_LAND'}.get(msg.command, f'CMD_{msg.command}')
        self.get_logger().info(f'[ACK] {cmd_str} -> {result_str}')

    def cb_attitude(self, msg):
        self.attitude_received = True

    # ---------- Helpers ----------

    def send_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1; msg.param2 = param2
        msg.target_system = TARGET_SYSTEM_ID
        msg.target_component = 1
        msg.source_system = 1; msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_command.publish(msg)

    def arm(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

    def engage_offboard(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)

    def pub_offboard_heartbeat(self):
        m = OffboardControlMode()
        m.position = True
        m.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_offboard.publish(m)

    def pub_position_setpoint(self, x, y, z, vx=0.0):
        m = TrajectorySetpoint()
        m.position = [x, y, z]
        m.velocity = [vx, 0.0, 0.0]
        m.yaw = FIXED_YAW
        m.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_setpoint.publish(m)

    def time_in_phase(self):
        return (self.tick - self.phase_start_tick) * DT

    def transition(self, new_state):
        self.get_logger().info(f'=== {self.state.name} -> {new_state.name} (leg {self.leg}) ===')
        self.state = new_state
        self.phase_start_tick = self.tick

    def _dist_xy(self, tx, ty):
        return math.sqrt((self.pos_x - tx)**2 + (self.pos_y - ty)**2)

    def _start_confirm_thread(self):
        if self.confirm_thread is None or not self.confirm_thread.is_alive():
            self.confirm_thread = threading.Thread(target=self._get_confirm, daemon=True)
            self.confirm_thread.start()

    def _get_confirm(self):
        try:
            print('\n' + '=' * 60)
            print(f'>>> LEG 1 SELESAI. Drone landed di X={self.pos_x:.2f}m')
            print(f'>>> Tekan ENTER untuk TAKEOFF + RETURN ke origin')
            print(f'>>> Ctrl+C untuk batal/skip return')
            print('=' * 60)
            input()
            self.user_confirm = True
            print('[USER CONFIRM] Memulai LEG 2 (return)...\n')
        except (EOFError, KeyboardInterrupt):
            print('[USER CANCEL] Skip return.')

    def check_safety(self):
        alt = self.origin_z - self.pos_z
        if abs(alt - self.user_altitude) > MAX_ALT_DEV_M:
            return True, f'ALT DEV: {alt:.2f} vs target {self.user_altitude}'
        lat = abs(self.pos_y - self.origin_y)
        if lat > MAX_LATERAL_DEV_M:
            return True, f'LATERAL DEV: |dy|={lat:.2f}'
        # Forward overshoot check (different for each leg)
        if self.leg == 1:
            x_rel = self.pos_x - self.origin_x
            if x_rel > self.user_distance + MAX_OVERSHOOT_M:
                return True, f'X OVERSHOOT: x_rel={x_rel:.2f}'
        else:
            x_from_target = self.origin_x - self.pos_x  # should approach 0
            if x_from_target > MAX_OVERSHOOT_M:
                return True, f'X UNDERSHOOT past origin: extra={x_from_target:.2f}'
        return False, ''

    def emergency_handler(self, signum, frame):
        if not self.emergency_triggered:
            self.emergency_triggered = True
            print('\n!! EMERGENCY ABORT — LAND !!')

    # ---------- Main loop ----------

    def cmdloop(self):
        self.tick += 1
        flying = [FlightState.TAKEOFF, FlightState.HOVER_STABILIZE,
                  FlightState.MOVE, FlightState.HOVER_AT_TARGET]

        if self.emergency_triggered and self.state in flying:
            self.transition(FlightState.LAND)

        if self.state in flying:
            abort, reason = self.check_safety()
            if abort:
                self.get_logger().error(f'!! SAFETY ABORT: {reason}')
                self.transition(FlightState.LAND)

        # === INIT ===
        if self.state == FlightState.INIT:
            if self.pos_received and self.attitude_received:
                self.transition(FlightState.BOOT)
            elif self.tick % 50 == 0:
                self.get_logger().info('Waiting PX4 SITL data...')

        # === BOOT (only leg 1) ===
        elif self.state == FlightState.BOOT:
            self.pub_offboard_heartbeat()
            self.pub_position_setpoint(self.pos_x, self.pos_y, self.pos_z)
            if self.time_in_phase() >= 2.0:
                # Save origin (only at leg 1 BOOT)
                self.origin_x = self.pos_x
                self.origin_y = self.pos_y
                self.origin_z = self.pos_z
                # Setup leg 1
                self.leg_start_x = self.origin_x
                self.leg_target_x = self.origin_x + self.user_distance
                self.leg_direction = 1.0
                self.get_logger().info(
                    f'Origin: ({self.origin_x:.2f},{self.origin_y:.2f},{self.origin_z:.2f})')
                self.get_logger().info(
                    f'Leg 1 target: ({self.leg_target_x:.2f},{self.origin_y:.2f})')
                self.transition(FlightState.ARM_OFFBOARD)

        # === ARM_OFFBOARD (per leg) ===
        elif self.state == FlightState.ARM_OFFBOARD:
            # Hold at current position
            target_z = self.pos_z if self.leg == 1 else self.origin_z - 0.0
            self.pub_offboard_heartbeat()
            self.pub_position_setpoint(self.pos_x, self.pos_y, self.pos_z)
            t = self.time_in_phase()
            if t < 0.5: pass
            elif t < 1.0:
                if self.tick % 5 == 0: self.engage_offboard()
            elif t < 1.5:
                if self.tick % 5 == 0: self.arm()
            elif self._offboard_acked and self._arm_acked:
                self.transition(FlightState.TAKEOFF)
            elif t >= 5.0:
                self.get_logger().error('!! ARM timeout')
                self.transition(FlightState.ABORTED)

        # === TAKEOFF ===
        elif self.state == FlightState.TAKEOFF:
            # Reference altitude di sumbu Z = origin_z - user_altitude (NED: down positive)
            target_z = self.origin_z - self.user_altitude
            # Stay at current X,Y (origin for leg 1, current pos for leg 2)
            target_x = self.origin_x if self.leg == 1 else self.pos_x
            target_y = self.origin_y
            self.pub_offboard_heartbeat()
            self.pub_position_setpoint(target_x, target_y, target_z)
            alt = self.origin_z - self.pos_z
            if self.tick % 10 == 0:
                self.get_logger().info(f'[TAKEOFF] alt={alt:.2f}m vz={-self.vel_z:.2f}')
            if abs(self.pos_z - target_z) < POS_Z_THRESHOLD:
                self.get_logger().info(f'✓ Altitude reached: {alt:.2f}m')
                self.transition(FlightState.HOVER_STABILIZE)
            if self.time_in_phase() > TAKEOFF_TIMEOUT_S:
                self.get_logger().error('!! TAKEOFF timeout')
                self.transition(FlightState.LAND)

        # === HOVER_STABILIZE ===
        elif self.state == FlightState.HOVER_STABILIZE:
            target_z = self.origin_z - self.user_altitude
            target_x = self.origin_x if self.leg == 1 else self.pos_x
            # For leg 2, fix start_x once stabilized
            self.pub_offboard_heartbeat()
            self.pub_position_setpoint(target_x, self.origin_y, target_z)

            vxy = math.sqrt(self.vel_x**2 + self.vel_y**2)
            if self.tick % 10 == 0:
                t_left = HOVER_STABILIZE_S - self.time_in_phase()
                self.get_logger().info(
                    f'[STABILIZE leg{self.leg}] t_left={t_left:.1f}s vxy={vxy:.3f}')

            stable = (vxy < VEL_THRESHOLD and
                      abs(self.pos_z - target_z) < POS_Z_THRESHOLD)
            if stable and self.time_in_phase() >= HOVER_STABILIZE_S:
                # Lock leg start position (untuk leg 2, current x bisa beda dari leg_target leg 1)
                self.leg_start_x = self.pos_x
                if self.leg == 1:
                    self.leg_target_x = self.origin_x + self.user_distance
                    self.leg_direction = 1.0
                else:
                    self.leg_target_x = self.origin_x
                    self.leg_direction = -1.0
                self.get_logger().info('=' * 60)
                self.get_logger().info(
                    f'>>> MOVE START leg {self.leg} <<< '
                    f'from X={self.leg_start_x:.2f} → X={self.leg_target_x:.2f} '
                    f'(direction {self.leg_direction:+.0f})')
                self.get_logger().info('=' * 60)
                self.transition(FlightState.MOVE)
            if self.time_in_phase() > STABILIZE_TIMEOUT_S:
                self.get_logger().error('!! STABILIZE timeout')
                self.transition(FlightState.LAND)

        # === MOVE ===
        elif self.state == FlightState.MOVE:
            target_z = self.origin_z - self.user_altitude
            t = self.time_in_phase()
            expected_dur = self.user_distance / self.user_speed

            # Linear position ramp + velocity feedforward
            traveled = self.user_speed * t
            if traveled < self.user_distance:
                offset = self.leg_direction * traveled
                target_x = self.leg_start_x + offset
                ff_vx = self.leg_direction * self.user_speed
            else:
                target_x = self.leg_target_x
                ff_vx = 0.0

            self.pub_offboard_heartbeat()
            self.pub_position_setpoint(target_x, self.origin_y, target_z, vx=ff_vx)

            if self.tick % 5 == 0:
                self.get_logger().info(
                    f'[MOVE leg{self.leg}] t={t:.1f}/{expected_dur:.1f}s '
                    f'x={self.pos_x:.2f} sp={target_x:.2f} vx={self.vel_x:.2f}')

            # Arrived condition
            dxy = abs(self.pos_x - self.leg_target_x)
            arrived = (dxy < POS_XY_THRESHOLD and abs(self.vel_x) < 0.5)
            if arrived and t >= expected_dur * 0.9:
                self.get_logger().info(f'✓ Arrived at X={self.pos_x:.2f}')
                self.transition(FlightState.HOVER_AT_TARGET)
            elif t > expected_dur + MOVE_TIMEOUT_BUFFER:
                self.get_logger().warning(
                    f'!! MOVE timeout. x={self.pos_x:.2f}, proceeding to hover')
                self.transition(FlightState.HOVER_AT_TARGET)

        # === HOVER_AT_TARGET (brief settle before land) ===
        elif self.state == FlightState.HOVER_AT_TARGET:
            target_z = self.origin_z - self.user_altitude
            self.pub_offboard_heartbeat()
            self.pub_position_setpoint(self.leg_target_x, self.origin_y, target_z)
            if self.tick % 10 == 0:
                t_left = ENDPOINT_HOLD_S - self.time_in_phase()
                self.get_logger().info(f'[HOVER_TARGET] t_left={t_left:.1f}s')
            if self.time_in_phase() >= ENDPOINT_HOLD_S:
                self.transition(FlightState.LAND)

        # === LAND ===
        elif self.state == FlightState.LAND:
            if self.time_in_phase() < 0.5:
                self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                if self.tick % 5 == 0:
                    self.get_logger().info('>>> NAV_LAND command sent')
            self.pub_offboard_heartbeat()
            self.pub_position_setpoint(self.pos_x, self.pos_y, self.pos_z)
            alt = self.origin_z - self.pos_z
            if self.tick % 10 == 0:
                self.get_logger().info(
                    f'[LAND leg{self.leg}] alt={alt:.2f}m arm={self.arming_state}')
            if self.arming_state == 1:
                self.get_logger().info(f'✓ Auto-disarmed (leg {self.leg})')
                self.transition(FlightState.WAIT_DISARM)
            if self.time_in_phase() > LAND_TIMEOUT_S:
                self.get_logger().warning('!! LAND timeout')
                self.transition(FlightState.WAIT_DISARM)

        # === WAIT_DISARM ===
        elif self.state == FlightState.WAIT_DISARM:
            # Pause publishing heartbeat — drone disarmed
            if self.arming_state == 1:
                if self.leg == 1:
                    # Start user confirm thread
                    self._start_confirm_thread()
                    self.transition(FlightState.WAIT_USER_CONFIRM)
                else:
                    # Leg 2 done — mission complete
                    self.get_logger().info('=' * 60)
                    self.get_logger().info('✓ LEG 2 SELESAI — MISSION COMPLETE')
                    self.get_logger().info(
                        f'  Final position: X={self.pos_x:.2f} Y={self.pos_y:.2f}')
                    self.get_logger().info(
                        f'  Original origin: X={self.origin_x:.2f} Y={self.origin_y:.2f}')
                    self.get_logger().info(
                        f'  Final dxy from origin: '
                        f'{self._dist_xy(self.origin_x, self.origin_y):.3f}m')
                    self.get_logger().info('=' * 60)
                    self.transition(FlightState.DONE)
            elif self.time_in_phase() > DISARM_TIMEOUT_S:
                self.get_logger().error('!! Disarm timeout, force end')
                self.transition(FlightState.DONE)

        # === WAIT_USER_CONFIRM (leg 1 → leg 2 transition) ===
        elif self.state == FlightState.WAIT_USER_CONFIRM:
            # Drone disarmed, idle. No heartbeat needed.
            if self.tick % 30 == 0 and not self.user_confirm:
                self.get_logger().info(
                    '[WAITING USER] Tekan ENTER di terminal untuk RETURN, '
                    'atau Ctrl+C batal.')
            if self.user_confirm:
                self.get_logger().info('=' * 60)
                self.get_logger().info('>>> LEG 2 START — Return to origin')
                self.get_logger().info('=' * 60)
                # Setup leg 2
                self.leg = 2
                self.user_confirm = False
                self._offboard_acked = False
                self._arm_acked = False
                self.transition(FlightState.ARM_OFFBOARD)
            # Check if user pressed Ctrl+C in confirm thread (signal handler sets flag)
            if self.emergency_triggered:
                self.get_logger().info('User abort — mission ended without return.')
                self.transition(FlightState.DONE)

        # === ABORTED ===
        elif self.state == FlightState.ABORTED:
            self.send_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            if self.time_in_phase() > 1.5:
                self.transition(FlightState.DONE)

        # === DONE ===
        elif self.state == FlightState.DONE:
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 72)
    print('Forward-Back Simulasi v1 — Input via Terminal')
    print('=' * 72)
    print('Skenario: takeoff → maju (input) → land → disarm → konfirmasi → ')
    print('          takeoff → mundur kembali ke origin → land → disarm')
    print('=' * 72)
    print()

    try:
        distance_in = input('Jarak forward (m): ').strip()
        speed_in = input('Kecepatan (m/s): ').strip()
        alt_in = input('Altitude (m, default 5.0): ').strip()

        distance = float(distance_in)
        speed = float(speed_in)
        altitude = float(alt_in) if alt_in else 5.0
    except (ValueError, EOFError, KeyboardInterrupt):
        print('Input dibatalkan atau invalid.')
        return

    # Validation
    if not (0.5 <= distance <= 200):
        print(f'ERROR: distance ({distance}) harus 0.5 - 200 m')
        return
    if not (0.1 <= speed <= 10):
        print(f'ERROR: speed ({speed}) harus 0.1 - 10 m/s')
        return
    if not (1.0 <= altitude <= 50):
        print(f'ERROR: altitude ({altitude}) harus 1 - 50 m')
        return

    expected_move_t = distance / speed
    print('\n' + '=' * 72)
    print('KONFIRMASI PARAMETER')
    print('=' * 72)
    print(f'  Distance        : {distance} m  (NORTH direction, +X)')
    print(f'  Speed           : {speed} m/s')
    print(f'  Altitude        : {altitude} m')
    print(f'  Yaw             : 0.0 rad (NORTH, locked)')
    print(f'  Expected MOVE   : {expected_move_t:.2f}s per leg')
    print('  Sequence:')
    print('    [Leg 1] Takeoff → Move +X → Land → Disarm')
    print('    [PAUSE] Tunggu user confirm di terminal')
    print('    [Leg 2] Takeoff → Move -X → Land → Disarm → DONE')
    print('=' * 72)

    # Safety check kecepatan
    if speed > 3.0:
        print(f'\n⚠️  WARNING: Speed {speed} m/s mungkin butuh MPC_XY_VEL_MAX yang lebih tinggi.')
        print(f'    Pastikan: param set MPC_XY_VEL_MAX {speed + 1.0:.1f}')

    print()
    resp = input('Ketik "yes go" untuk lanjut, Enter batal: ')
    if resp.strip().lower() != 'yes go':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = ForwardBackNode(distance, speed, altitude)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
