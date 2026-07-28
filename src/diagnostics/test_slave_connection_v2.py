"""
test_slave_connection_v2.py
============================
Test koneksi ke Pixhawk slave via single-namespace + system_id filter.

ARSITEKTUR:
-----------
- Semua topic ada di /fmu/... (tanpa namespace)
- Pi master bisa lihat data kedua drone via ROS2 discovery
- Filter data slave berdasarkan system_id di callback
- Kirim command dengan target_system=3 → hanya Pixhawk slave yang respond

CARA PAKAI:
-----------
Run di Pi master (BUKAN laptop):
    ssh ubuntu@10.42.0.246
    cd ~/scripts
    python3 test_slave_connection_v2.py

FUNGSI TEST:
------------
1. Verify subscribe: terima data dari Pixhawk slave (filtered)
2. Verify publish: kirim command dengan target_system=3
3. Verify ACK: Pixhawk slave respond
4. Test arming + offboard mode
5. Hold armed 5 detik (motor idle)
6. Auto-disarm

SAFETY:
-------
⚠️  LEPAS PROPELLER dari drone slave sebelum test
⚠️  Motor akan spin idle saat armed
⚠️  Ctrl+C untuk emergency disarm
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
# KONFIGURASI
# =============================================================================

TARGET_SYSTEM_ID = 2   # MAV_SYS_ID Pixhawk slave

ARMED_HOLD_S = 5.0     # Berapa lama drone armed sebelum auto-disarm
DT = 0.1               # Control loop rate (10 Hz)

# Timeout per phase (detik)
WAIT_DATA_TIMEOUT_S = 15.0
CMD_TIMEOUT_S = 3.0


class SlaveConnectionTestV2(Node):
    def __init__(self):
        super().__init__('test_slave_connection_v2')

        # QoS best_effort untuk match PX4
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Publishers (tanpa namespace, target di message)
        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        # Subscribers (tanpa namespace)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack',
            self.cb_ack, qos)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self.cb_position, qos)

        # State — hanya data slave (filtered by system_id)
        self.slave_arming_state = 0
        self.slave_nav_state = 0
        self.slave_status_received = False

        self.pos_x = self.pos_y = self.pos_z = 0.0
        self.pos_received = False

        self.offboard_acked = False
        self.arm_acked = False
        self.disarm_acked = False

        # Message counters
        self.count_status_slave = 0
        self.count_status_master = 0
        self.count_status_other = 0
        self.count_ack = 0
        self.count_position = 0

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
        print('SLAVE CONNECTION TEST V2 — Single Namespace + system_id Filter')
        print('=' * 70)
        print(f'  Target system ID   : {TARGET_SYSTEM_ID} (slave)')
        print(f'  Filter data         : system_id == {TARGET_SYSTEM_ID}')
        print(f'  Command target      : target_system = {TARGET_SYSTEM_ID}')
        print(f'  Armed hold time     : {ARMED_HOLD_S}s')
        print('=' * 70)
        print('\nMemulai test...\n')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def cb_status(self, msg):
        """Filter status: hanya data slave (system_id == 3)."""
        if msg.system_id == TARGET_SYSTEM_ID:
            self.slave_arming_state = msg.arming_state
            self.slave_nav_state = msg.nav_state
            self.slave_status_received = True
            self.count_status_slave += 1
        elif msg.system_id == 2:
            self.count_status_master += 1
        else:
            self.count_status_other += 1

    def cb_ack(self, msg):
        """
        VehicleCommandAck: filter by our commands.
        (Karena kita hanya kirim ke slave, semua ACK relevant.)
        """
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
                # ACK untuk arm dan disarm sama-sama command 400
                if self.phase == 'ARM':
                    self.arm_acked = True
                elif self.phase == 'DISARM':
                    self.disarm_acked = True

    def cb_position(self, msg):
        """
        Position dari topic tanpa filter — bisa dari master atau slave.
        Kita tidak filter karena VehicleLocalPosition tidak punya system_id.
        Untuk test connection ini tidak critical.
        """
        self.pos_x = msg.x
        self.pos_y = msg.y
        self.pos_z = msg.z
        self.pos_received = True
        self.count_position += 1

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
        msg.target_system = TARGET_SYSTEM_ID   # HANYA slave yang respond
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
        """
        Setpoint di posisi (0, 0, 0) — drone di ground akan hold minimal.
        Note: Kedua drone terima setpoint ini, tapi hanya slave yang
        di offboard mode akan process. Master di POSCTL akan ignore.
        """
        msg = TrajectorySetpoint()
        msg.position = [0.0, 0.0, 0.0]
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
        # WAITING_DATA — verify slave publish (system_id filter)
        # ==============================================================
        if self.phase == 'WAITING_DATA':
            if self.tick % 20 == 0:
                print(f'  Waiting slave data... '
                      f'slave_msgs={self.count_status_slave}, '
                      f'master_msgs={self.count_status_master}, '
                      f't={self.time_in_phase():.1f}s')

            if self.slave_status_received:
                print(f'\n✓ SLAVE DATA RECEIVED')
                print(f'  Slave arming state : {self.slave_arming_state} '
                      f'(1=DISARMED, 2=ARMED)')
                print(f'  Slave nav state    : {self.slave_nav_state}')
                print(f'  Slave status msgs  : {self.count_status_slave}')
                print(f'  Master status msgs : {self.count_status_master} '
                      f'(bukan target kita)')
                self.transition('SEND_HEARTBEAT')

            if self.time_in_phase() > WAIT_DATA_TIMEOUT_S:
                print('\n✗ TIMEOUT: Tidak menerima data dari SLAVE')
                print('\nDiagnostic:')
                print(f'  Status master received : {self.count_status_master}')
                print(f'  Status slave received  : {self.count_status_slave}')
                print(f'  Position received      : {self.count_position}')
                print('\nKemungkinan:')
                if self.count_status_master > 0:
                    print('  - Master OK, tapi Slave TIDAK online')
                    print('  - Cek MicroXRCEAgent di Pi slave')
                    print('  - Cek Pixhawk slave powered dan uxrce_dds_client running')
                else:
                    print('  - Kedua drone tidak visible di ROS2')
                    print('  - Cek Pi master ROS2 environment')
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
        # ENGAGE_OFFBOARD
        # ==============================================================
        elif self.phase == 'ENGAGE_OFFBOARD':
            self.pub_offboard_heartbeat()
            self.pub_setpoint_hold()

            if self.tick % 5 == 0:
                self.send_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    param1=1.0, param2=6.0)
                print('  >>> DO_SET_MODE Offboard sent (target=3)')

            if self.offboard_acked:
                print('✓ Offboard mode ACCEPTED by slave')
                self.transition('ARM')

            if self.time_in_phase() > CMD_TIMEOUT_S:
                print('\n✗ TIMEOUT: Offboard mode command tidak di-ACK')
                print(f'  ACK messages received: {self.count_ack}')
                self.transition('DONE')

        # ==============================================================
        # ARM
        # ==============================================================
        elif self.phase == 'ARM':
            self.pub_offboard_heartbeat()
            self.pub_setpoint_hold()

            if self.tick % 5 == 0:
                self.send_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=1.0)
                print('  >>> ARM sent (target=3)')

            if self.arm_acked:
                print('✓ ARM ACCEPTED by slave')
                print(f'\n★ Slave ARMED — motor idle akan berjalan '
                      f'{ARMED_HOLD_S}s')
                print('★ Drone TIDAK terbang, hanya idle\n')
                self.transition('ARMED_HOLD')

            if self.time_in_phase() > CMD_TIMEOUT_S:
                print('\n✗ TIMEOUT: ARM command tidak di-ACK')
                print('  Kemungkinan: pre-arm check failed di slave Pixhawk')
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
                print(f'  Slave armed ({remaining:.1f}s remaining)... '
                      f'arm_state={self.slave_arming_state}')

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
                print('  >>> DISARM sent (target=3)')

            if self.slave_arming_state == 1:  # DISARMED
                print('✓ Slave DISARMED\n')
                self.transition('DONE')

            if self.time_in_phase() > CMD_TIMEOUT_S:
                print('!! DISARM timeout — force exit')
                self.transition('DONE')

        # ==============================================================
        # DONE
        # ==============================================================
        elif self.phase == 'DONE':
            self._print_summary()
            rclpy.shutdown()

    def _print_summary(self):
        print('=' * 70)
        print('TEST SUMMARY')
        print('=' * 70)
        print(f'  Slave status messages  : {self.count_status_slave}')
        print(f'  Master status messages : {self.count_status_master}')
        print(f'  Other status (ignored) : {self.count_status_other}')
        print(f'  ACK messages           : {self.count_ack}')
        print(f'  Position messages      : {self.count_position}')
        print(f'  Offboard ACCEPTED      : {self.offboard_acked}')
        print(f'  ARM ACCEPTED           : {self.arm_acked}')
        print(f'  Final slave arm state  : {self.slave_arming_state} '
              f'(1=DISARMED, 2=ARMED)')
        print('=' * 70)

        all_pass = (self.slave_status_received and
                    self.offboard_acked and self.arm_acked and
                    self.slave_arming_state == 1)

        if all_pass:
            print('\n★ CONNECTION TEST: PASSED ★')
            print('  Pi master ↔ Pixhawk slave bekerja dengan baik.')
            print('  Siap untuk swarm operation.')
        else:
            print('\n✗ CONNECTION TEST: FAILED')
            print('  Cek diagnostic messages di atas.')
        print()


def main(args=None):
    print('\n' + '=' * 70)
    print('PRE-FLIGHT CHECKLIST — SLAVE CONNECTION TEST V2')
    print('=' * 70)
    print('  □ Drone SLAVE di area aman, radius 3m clear')
    print('  □ ⚠️  PROPELLER SLAVE DILEPAS (motor akan spin saat armed)')
    print('  □ Pixhawk slave powered + booted, uxrce_dds_client running')
    print('  □ Pi slave connected ke Pixhawk via UART TELEM1')
    print('  □ MicroXRCEAgent slave running')
    print('  □ Pi master + Pi slave di ROS_DOMAIN_ID = 0')
    print('  □ Pixhawk slave MAV_SYS_ID = 3')
    print('  □ Script dijalankan di Pi master (bukan laptop!)')
    print('=' * 70)
    print('\nCATATAN:')
    print('  - Drone TIDAK terbang')
    print('  - Motor slave akan idle spin selama armed (~5 detik)')
    print('  - Command hanya di-target ke slave (system_id=3)')
    print('  - Master tidak akan terpengaruh')
    print('  - Ctrl+C untuk emergency disarm\n')

    response = input('Ketik "yes test v2" untuk lanjut, Enter untuk batal: ')
    if response.strip().lower() != 'yes test v2':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = SlaveConnectionTestV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
