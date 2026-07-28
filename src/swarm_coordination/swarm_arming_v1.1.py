"""
swarm_arming_v2.py
==================
Swarm arming coordination — FULL AUTO OFFBOARD & ARMING.

KONSEP BARU:
------------------------
- Script mengambil alih control KEDUA drone (Master & Slave).
- Script otomatis mengubah Master ke Offboard mode lalu Arming.
- Setelah Master sukses Armed, script otomatis mengubah Slave ke Offboard mode lalu Arming.
- Keduanya dibedakan melalui target_system pada VehicleCommand.

SAFETY:
-------
⚠️ PROPELLER KEDUA DRONE HARUS DILEPAS
⚠️ Ctrl+C untuk emergency disarm KEDUA drone sekaligus.
"""

import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleStatus, VehicleCommandAck)


# =============================================================================
# KONFIGURASI
# =============================================================================

MASTER_SYSTEM_ID = 2   # MAV_SYS_ID Pixhawk master
SLAVE_SYSTEM_ID  = 3   # MAV_SYS_ID Pixhawk slave

DT = 0.1               # Control loop rate (10 Hz)
CMD_RETRY_INTERVAL_S = 0.5


class SwarmArmingCoordinator(Node):
    def __init__(self):
        super().__init__('swarm_arming_coordinator')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Publishers (Broadcast untuk Offboard/Setpoint, spesifik untuk Command)
        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        # Subscribers
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack',
            self.cb_ack, qos)

        # State tracking (Master)
        self.master_arming_state = 0
        self.master_nav_state = 0
        self.master_status_received = False

        # State tracking (Slave)
        self.slave_arming_state = 0
        self.slave_nav_state = 0
        self.slave_status_received = False

        # Sequence Control
        self.sequence_state = 'WAIT_CONNECTION'
        self.last_cmd_time = 0.0

        # Message counters & Timer
        self.count_master_status = 0
        self.count_slave_status = 0
        self.count_ack = 0
        self.tick = 0

        # Emergency handler
        self.emergency = False
        signal.signal(signal.SIGINT, self._emergency)

        self.timer = self.create_timer(DT, self.cmdloop)
        self._print_startup()

    def _print_startup(self):
        print('\n' + '=' * 70)
        print('SWARM ARMING COORDINATOR — FULL AUTO TAHAP 1')
        print('=' * 70)
        print(f'  Master system ID  : {MASTER_SYSTEM_ID} (Auto-Offboard & Arm)')
        print(f'  Slave system ID   : {SLAVE_SYSTEM_ID} (Auto-Offboard & Arm)')
        print('=' * 70)
        print('\nPRINSIP KERJA:')
        print('  1. Wait sampai kedua drone data ter-detect')
        print('  2. Script Auto-Offboard & Auto-Arm MASTER')
        print('  3. Wait konfirmasi MASTER armed')
        print('  4. Script Auto-Offboard & Auto-Arm SLAVE')
        print('\nCtrl+C untuk exit + FORCE DISARM KEDUA DRONE.\n')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def cb_status(self, msg):
        if msg.system_id == MASTER_SYSTEM_ID:
            self.master_arming_state = msg.arming_state
            self.master_nav_state = msg.nav_state
            self.master_status_received = True
            self.count_master_status += 1
        elif msg.system_id == SLAVE_SYSTEM_ID:
            self.slave_arming_state = msg.arming_state
            self.slave_nav_state = msg.nav_state
            self.slave_status_received = True
            self.count_slave_status += 1

    def cb_ack(self, msg):
        result_str = {
            0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED',
            3: 'UNSUPPORTED', 4: 'FAILED', 5: 'IN_PROGRESS',
        }.get(msg.result, f'UNKNOWN({msg.result})')
        cmd_str = {
            176: 'DO_SET_MODE', 400: 'ARM_DISARM',
        }.get(msg.command, f'CMD_{msg.command}')
        
        # Di PX4 v1.13+, ACK juga mengembalikan target_system, tapi kita print umum saja
        self.get_logger().info(f'[ACK RX] {cmd_str} -> {result_str}')
        self.count_ack += 1

    def _emergency(self, signum, frame):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — FORCE DISARM MASTER & SLAVE !!\n')

    # ------------------------------------------------------------------
    # Vehicle commands
    # ------------------------------------------------------------------

    def send_vehicle_command(self, target_sys, command, param1=0.0, param2=0.0):
        """Kirim perintah spesifik ke drone berdasarkan system_id."""
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = target_sys
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_command.publish(msg)

    def pub_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = False
        msg.velocity = True
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_offboard.publish(msg)

    def pub_setpoint_zero_velocity(self):
        msg = TrajectorySetpoint()
        msg.position = [float('nan'), float('nan'), float('nan')]
        msg.velocity = [0.0, 0.0, 0.0]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.yaw = float('nan')
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_setpoint.publish(msg)

    # ------------------------------------------------------------------
    # Main control loop
    # ------------------------------------------------------------------

    def cmdloop(self):
        self.tick += 1
        now_s = self.tick * DT

        # Status boolean dari state enum PX4
        is_master_armed = (self.master_arming_state == 2)
        is_slave_armed = (self.slave_arming_state == 2)
        is_master_offboard = (self.master_nav_state == 14) # 14 = OFFBOARD
        is_slave_offboard = (self.slave_nav_state == 14)

        # ============================================================
        # EMERGENCY OVERRIDE
        # ============================================================
        if self.emergency:
            # Disarm keduanya
            self.send_vehicle_command(MASTER_SYSTEM_ID, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            self.send_vehicle_command(SLAVE_SYSTEM_ID, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            if self.tick % 5 == 0:
                print('  Sending emergency disarm to ALL...')
            if (self.master_arming_state == 1 and self.slave_arming_state == 1) or self.tick > 100:
                rclpy.shutdown()
            return

        # Continuous heartbeat (didengarkan oleh kedua drone di topik yang sama)
        self.pub_offboard_heartbeat()
        self.pub_setpoint_zero_velocity()

        # Cooldown timer untuk tidak spamming command ke DDS
        can_send_cmd = (now_s - self.last_cmd_time) >= CMD_RETRY_INTERVAL_S

        # Print status periodik
        if self.tick % 20 == 0:
            print(f'  [t={now_s:.1f}s | State: {self.sequence_state}] '
                  f'Master: {"ARMED" if is_master_armed else "DISARM"}({"OFFBOARD" if is_master_offboard else "OTHER"}) | '
                  f'Slave: {"ARMED" if is_slave_armed else "DISARM"}({"OFFBOARD" if is_slave_offboard else "OTHER"})')

        # ============================================================
        # STATE MACHINE LOGIC
        # ============================================================

        if self.sequence_state == 'WAIT_CONNECTION':
            if self.master_status_received and self.slave_status_received:
                print('\n★ KEDUA DRONE TERDETEKSI. Memulai sekuens otomatis...\n')
                self.sequence_state = 'ARMING_MASTER'
            elif now_s > 20.0:
                print('\n✗ TIMEOUT: Data tidak lengkap.')
                rclpy.shutdown()

        elif self.sequence_state == 'ARMING_MASTER':
            if can_send_cmd:
                if not is_master_offboard:
                    print('  >>> [Master] Mengirim DO_SET_MODE Offboard...')
                    self.send_vehicle_command(MASTER_SYSTEM_ID, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
                    self.last_cmd_time = now_s
                elif not is_master_armed:
                    print('  >>> [Master] Mengirim ARM command...')
                    self.send_vehicle_command(MASTER_SYSTEM_ID, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
                    self.last_cmd_time = now_s
                else:
                    print('\n★ MASTER SUKSES ARMED & OFFBOARD. Melanjutkan ke Slave...\n')
                    self.sequence_state = 'ARMING_SLAVE'

        elif self.sequence_state == 'ARMING_SLAVE':
            if can_send_cmd:
                if not is_slave_offboard:
                    print('  >>> [Slave] Mengirim DO_SET_MODE Offboard...')
                    self.send_vehicle_command(SLAVE_SYSTEM_ID, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
                    self.last_cmd_time = now_s
                elif not is_slave_armed:
                    print('  >>> [Slave] Mengirim ARM command...')
                    self.send_vehicle_command(SLAVE_SYSTEM_ID, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
                    self.last_cmd_time = now_s
                else:
                    print('\n★ SLAVE SUKSES ARMED & OFFBOARD. Swarm siap!\n')
                    self.sequence_state = 'ALL_READY'

        elif self.sequence_state == 'ALL_READY':
            # Keduanya sudah armed dan di dalam mode offboard, tinggal dimonitor.
            pass


def main(args=None):
    print('\n' + '=' * 70)
    print('PRE-FLIGHT CHECKLIST — FULL AUTO SWARM ARMING')
    print('=' * 70)
    print('  □ ⚠️ PROPELLER KEDUA DRONE HARUS DILEPAS')
    print('  □ Kedua Pixhawk powered + uxrce_dds_client running')
    print('  □ Kedua Pi + MicroXRCEAgent running')
    print('  □ Master MAV_SYS_ID = 2, Slave MAV_SYS_ID = 3')
    print('  □ Env laptop: Cyclone DDS + interface binding aktif')
    print('=' * 70)

    response = input('\nKetik "start" untuk memulai auto-sequence, Enter untuk batal: ')
    if response.strip().lower() != 'start':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = SwarmArmingCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
