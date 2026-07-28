"""
test_slave_connection.py
=========================
Test koneksi Pi slave ↔ Pixhawk slave via uXRCE-DDS.

FUNGSI:
-------
1. Verify subscribe: terima data position + status dari Pixhawk
2. Verify publish: kirim command ke Pixhawk
3. Verify ACK: Pixhawk respond ke command
4. Test arming + offboard mode
5. Hold armed 5 detik (motor idle)
6. Auto-disarm

SAFETY:
-------
⚠️  LEPAS PROPELLER sebelum test — motor akan spin saat armed
⚠️  Test ini TIDAK terbang, tapi motor akan menyala di idle
⚠️  Ctrl+C untuk emergency disarm

CARA PAKAI:
-----------
Bisa dijalankan dari Pi slave ATAU laptop:
    python3 test_slave_connection.py

Ubah NAMESPACE dan TARGET_SYSTEM_ID sesuai config Pixhawk slave Anda.
"""

import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleLocalPosition,
                          VehicleStatus, VehicleCommandAck)


# =============================================================================
# KONFIGURASI — sesuaikan dengan setup Pixhawk slave Anda
# =============================================================================

TARGET_SYSTEM_ID = 3   # MAV_SYS_ID di Pixhawk slave
NAMESPACE = '/px4_2'   # Namespace dari UXRCE_DDS_KEY=2

ARMED_HOLD_S = 5.0     # Berapa lama drone armed sebelum auto-disarm
DT = 0.1               # Control loop rate

# Timeout per phase (detik)
WAIT_DATA_TIMEOUT_S = 15.0
CMD_TIMEOUT_S = 3.0


class SlaveConnectionTest(Node):
    def __init__(self):
        super().__init__('test_slave_connection')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Publishers
        self.pub_offboard = self.create_publisher(
            OffboardControlMode,
            f'{NAMESPACE}/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint,
            f'{NAMESPACE}/fmu/in/trajectory_setpoint', qos)
        self.pub_command = self.create_publisher(
            VehicleCommand,
            f'{NAMESPACE}/fmu/in/vehicle_command', qos)

        # Subscribers
        self.create_subscription(
            VehicleLocalPosition,
            f'{NAMESPACE}/fmu/out/vehicle_local_position',
            self.cb_position, qos)
        self.create_subscription(
            VehicleStatus,
            f'{NAMESPACE}/fmu/out/vehicle_status_v1',
            self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck,
            f'{NAMESPACE}/fmu/out/vehicle_command_ack',
            self.cb_ack, qos)

        # State
        self.pos_x = self.pos_y = self.pos_z = 0.0
        self.pos_received = False
        self.status_received = False
        self.arming_state = 0
        self.nav_state = 0
        self.offboard_acked = False
        self.arm_acked = False

        # Message counters (untuk diagnostic)
        self.count_position = 0
        self.count_status = 0
        self.count_ack = 0

        # Phase machine
        self.phase = 'WAITING_DATA'
        self.tick = 0
        self.phase_start = 0

        # Emergency handler
        self.emergency = False
        signal.signal(signal.SIGINT, self._emergency)

        # Timer
        self.timer = self.create_timer(DT, self.cmdloop)

        print('=' * 70)
        print('SLAVE CONNECTION TEST')
        print('=' * 70)
        print(f'  Target system ID  : {TARGET_SYSTEM_ID}')
        print(f'  Namespace         : {NAMESPACE}')
        print(f'  Armed hold time   : {ARMED_HOLD_S}s')
        print('=' * 70)
        print('\nMemulai test...\n')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def cb_position(self, msg):
        self.pos_x = msg.x
        self.pos_y = msg.y
        self.pos_z = msg.z
        self.pos_received = True
        self.count_position += 1

    def cb_status(self, msg):
        self.arming_state = msg.arming_state
        self.nav_state = msg.nav_state
        self.status_received = True
        self.count_status += 1

    def cb_ack(self, msg):
        result_str = {
            0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED',
            3: 'UNSUPPORTED', 4: 'FAILED', 5: 'IN_PROGRESS',
        }.get(msg.result, f'UNKNOWN({msg.result})')
        cmd_str = {
            176: 'DO_SET_MODE', 400: 'ARM_DISARM',
        }.get(msg.command, f'CMD_{msg.command}')

        self.get_logger().info(f'[ACK] {cmd_str} -> {result_str}')
        self.count_ack += 1

        if msg.result == 0:
            if msg.command == 176:
                self.offboard_acked = True
            elif msg.command == 400:
                self.arm_acked = True

    def _emergency(self, signum, frame):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY - forcing disarm !!\n')

    # ------------------------------------------------------------------
    # Vehicle commands
    # ------------------------------------------------------------------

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

    def pub_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_offboard.publish(msg)

    def pub_setpoint_hold(self):
        """Setpoint di posisi current — drone TIDAK bergerak."""
        msg = TrajectorySetpoint()
        msg.position = [self.pos_x, self.pos_y, self.pos_z]
        msg.yaw = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_setpoint.publish(msg)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def time_in_phase(self):
        return (self.tick - self.phase_start) * DT

    def transition(self, new_phase):
        print(f'\n=== {self.phase} -> {new_phase} ===')
        self.phase = new_phase
        self.phase_start = self.tick

    # ------------------------------------------------------------------
    # Main control loop
    # ------------------------------------------------------------------

    def cmdloop(self):
        self.tick += 1

        # Emergency
        if self.emergency and self.phase not in ['DISARM', 'DONE']:
            self.transition('DISARM')

        # ==============================================================
        # WAITING_DATA — verify subscribe bekerja
        # ==============================================================
        if self.phase == 'WAITING_DATA':
            if self.tick % 20 == 0:
                print(f'  Waiting... pos_msg={self.count_position}, '
                      f'status_msg={self.count_status}, '
                      f't={self.time_in_phase():.1f}s')

            if self.pos_received and self.status_received:
                print(f'\n✓ SUBSCRIBE OK')
                print(f'  Position : ({self.pos_x:.2f}, '
                      f'{self.pos_y:.2f}, {self.pos_z:.2f})')
                print(f'  Arming state : {self.arming_state} '
                      f'(1=DISARMED, 2=ARMED)')
                print(f'  Nav state    : {self.nav_state}')
                print(f'  Messages     : pos={self.count_position}, '
                      f'status={self.count_status}')
                self.transition('SEND_HEARTBEAT')

            if self.time_in_phase() > WAIT_DATA_TIMEOUT_S:
                print('\n✗ TIMEOUT: Tidak menerima data dari Pixhawk')
                print('\nKemungkinan masalah:')
                print('  1. MicroXRCEAgent tidak running')
                print('     → Cek: systemctl status microxrceagent')
                print('  2. Pixhawk UXRCE_DDS_KEY tidak match')
                print(f'     → Expected: 2 (untuk namespace {NAMESPACE})')
                print('  3. Kabel UART Pixhawk-Pi tidak connect')
                print('  4. Pixhawk tidak boot atau tidak arming')
                print('  5. ROS_DOMAIN_ID di Pi berbeda dengan setup')
                self.transition('DONE')
                return

        # ==============================================================
        # SEND_HEARTBEAT — warmup offboard heartbeat (2 detik)
        # ==============================================================
        elif self.phase == 'SEND_HEARTBEAT':
            self.pub_offboard_heartbeat()
            self.pub_setpoint_hold()

            if self.time_in_phase() >= 2.0:
                print('✓ Heartbeat + setpoint sent')
                self.transition('ENGAGE_OFFBOARD')

        # ==============================================================
        # ENGAGE_OFFBOARD — switch ke Offboard mode
        # ==============================================================
        elif self.phase == 'ENGAGE_OFFBOARD':
            self.pub_offboard_heartbeat()
            self.pub_setpoint_hold()

            if self.tick % 5 == 0:
                self.send_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    param1=1.0, param2=6.0)
                print('  >>> DO_SET_MODE Offboard sent')

            if self.offboard_acked:
                print('✓ Offboard mode ACCEPTED')
                self.transition('ARM')

            if self.time_in_phase() > CMD_TIMEOUT_S:
                print('\n✗ TIMEOUT: Offboard mode command tidak di-ACK')
                print(f'  Kemungkinan TARGET_SYSTEM_ID salah '
                      f'(current: {TARGET_SYSTEM_ID})')
                print('  Cek MAV_SYS_ID di Pixhawk via QGC')
                self.transition('DONE')

        # ==============================================================
        # ARM — arm drone
        # ==============================================================
        elif self.phase == 'ARM':
            self.pub_offboard_heartbeat()
            self.pub_setpoint_hold()

            if self.tick % 5 == 0:
                self.send_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=1.0)
                print('  >>> ARM sent')

            if self.arm_acked:
                print('✓ ARM ACCEPTED')
                print(f'\n★ Drone ARMED — motor idle akan berjalan '
                      f'{ARMED_HOLD_S}s')
                print('★ Drone TIDAK terbang, setpoint = posisi current\n')
                self.transition('ARMED_HOLD')

            if self.time_in_phase() > CMD_TIMEOUT_S:
                print('\n✗ TIMEOUT: ARM command tidak di-ACK')
                print('  Kemungkinan: pre-arm check failed di Pixhawk')
                print('  Cek QGC untuk warning message')
                self.transition('DONE')

        # ==============================================================
        # ARMED_HOLD — drone armed, motor idle, TIDAK terbang
        # ==============================================================
        elif self.phase == 'ARMED_HOLD':
            self.pub_offboard_heartbeat()
            self.pub_setpoint_hold()

            if self.tick % 10 == 0:
                remaining = ARMED_HOLD_S - self.time_in_phase()
                print(f'  Armed ({remaining:.1f}s remaining)... '
                      f'arm_state={self.arming_state}')

            if self.time_in_phase() >= ARMED_HOLD_S:
                print('\n✓ Armed hold selesai')
                self.transition('DISARM')

        # ==============================================================
        # DISARM
        # ==============================================================
        elif self.phase == 'DISARM':
            if self.tick % 5 == 0:
                self.send_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=0.0)
                print('  >>> DISARM sent')

            if self.arming_state == 1:  # DISARMED
                print('✓ Drone DISARMED\n')
                self.transition('DONE')

            if self.time_in_phase() > CMD_TIMEOUT_S:
                print('!! DISARM timeout — force exit')
                self.transition('DONE')

        # ==============================================================
        # DONE — summary
        # ==============================================================
        elif self.phase == 'DONE':
            self._print_summary()
            rclpy.shutdown()

    def _print_summary(self):
        print('=' * 70)
        print('TEST SUMMARY')
        print('=' * 70)
        print(f'  Position messages    : {self.count_position}')
        print(f'  Status messages      : {self.count_status}')
        print(f'  ACK messages         : {self.count_ack}')
        print(f'  Offboard ACCEPTED    : {self.offboard_acked}')
        print(f'  ARM ACCEPTED         : {self.arm_acked}')
        print(f'  Final arming state   : {self.arming_state} '
              f'(1=DISARMED, 2=ARMED)')
        print('=' * 70)

        all_pass = (self.pos_received and self.status_received and
                    self.offboard_acked and self.arm_acked and
                    self.arming_state == 1)

        if all_pass:
            print('\n★ CONNECTION TEST: PASSED ★')
            print('  Pi ↔ Pixhawk slave bekerja dengan baik.')
            print('  Siap untuk swarm operation.')
        else:
            print('\n✗ CONNECTION TEST: FAILED')
            print('  Cek diagnostic messages di atas.')
        print()


def main(args=None):
    print('\n' + '=' * 70)
    print('PRE-FLIGHT CHECKLIST — SLAVE CONNECTION TEST')
    print('=' * 70)
    print('  □ Drone di area aman, radius 3m clear')
    print('  □ ⚠️  PROPELLER DILEPAS (motor akan spin saat armed)')
    print('  □ Pixhawk slave powered + booted')
    print('  □ Pi slave connected ke Pixhawk via UART TELEM1')
    print('  □ MicroXRCEAgent running (systemctl status microxrceagent)')
    print('  □ Pixhawk parameters:')
    print(f'      MAV_SYS_ID = {TARGET_SYSTEM_ID}')
    print(f'      UXRCE_DDS_KEY = 2 (untuk namespace {NAMESPACE})')
    print('  □ GPS lock (optional untuk test ini, tapi disarankan)')
    print('=' * 70)
    print('\nCATATAN:')
    print('  - Drone TIDAK terbang')
    print('  - Motor akan idle spin selama armed (~5 detik)')
    print('  - Ctrl+C untuk emergency disarm\n')

    response = input('Ketik "yes test" untuk lanjut, Enter untuk batal: ')
    if response.strip().lower() != 'yes test':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = SlaveConnectionTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
