"""
swarm_arming_v1.py
==================
Swarm arming coordination — MASTER-FOLLOWED-BY-SLAVE pattern.

KONSEP LEADER-FOLLOWER:
------------------------
- Master di-arm MANUAL (via QGC atau NSH oleh Owen)
- Script detect master arming state via VehicleStatus (filter system_id=2)
- Ketika master ARM detected → script auto-ARM slave (target_system=3)
- Ketika master DISARM detected → script auto-DISARM slave

ARSITEKTUR:
-----------
- Script run di LAPTOP
- Cyclone DDS + interface binding untuk discover kedua drone
- Filter data via system_id di callback:
    * VehicleStatus.system_id == 2 → data master
    * VehicleStatus.system_id == 3 → data slave (untuk verify)
- Kirim VehicleCommand dengan target_system=3 → hanya slave respond

CATATAN PENTING:
----------------
- Script TIDAK send arming command ke master (Owen manual)
- Script TIDAK send takeoff command (arming only untuk Tahap 1)
- Setpoint = velocity (0,0,0) supaya motor slave idle saat armed
- Offboard heartbeat continuous untuk slave

SAFETY:
-------
⚠️  PROPELLER KEDUA DRONE DILEPAS
⚠️  Motor slave akan spin idle saat auto-armed
⚠️  Ctrl+C untuk emergency disarm slave

CARA PAKAI:
-----------
Terminal 1 (laptop):
    export ROS_DOMAIN_ID=0
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="wlxbc307e232d6a"/></Interfaces></General></Domain></CycloneDDS>'
    source ~/ros2_ws/install/setup.bash
    python3 swarm_arming_v1.py

Terminal 2 (QGC atau NSH master):
    Manual arm/disarm master untuk trigger slave follow

TEST FLOW:
----------
1. Run script → wait data dari kedua drone
2. Anda arm master via QGC → script detect → auto-arm slave
3. Wait 10 detik → verify keduanya armed
4. Anda disarm master via QGC → script detect → auto-disarm slave
5. Ctrl+C → exit script

EXPECTED BEHAVIOR:
------------------
Master ARM   → Slave ARM (dengan delay ~1-2 detik)
Master DISARM → Slave DISARM (dengan delay ~1-2 detik)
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

# Retry ARM/DISARM kalau TEMP_REJECTED (Pixhawk butuh waktu untuk siap)
CMD_RETRY_INTERVAL_S = 0.5


class SwarmArmingCoordinator(Node):
    def __init__(self):
        super().__init__('swarm_arming_coordinator')

        # QoS best_effort untuk match PX4
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Publishers (tanpa namespace, target via message field)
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

        # State master
        self.master_arming_state = 0
        self.master_nav_state = 0
        self.master_status_received = False

        # State slave
        self.slave_arming_state = 0
        self.slave_nav_state = 0
        self.slave_status_received = False

        # Slave control tracking
        self.slave_offboard_engaged = False
        self.last_cmd_time = 0.0

        # Master state tracking (untuk detect perubahan)
        self.master_was_armed = False

        # Message counters
        self.count_master_status = 0
        self.count_slave_status = 0
        self.count_ack = 0

        # Tick
        self.tick = 0

        # Emergency handler
        self.emergency = False
        signal.signal(signal.SIGINT, self._emergency)

        # Timer
        self.timer = self.create_timer(DT, self.cmdloop)

        self._print_startup()

    def _print_startup(self):
        print('\n' + '=' * 70)
        print('SWARM ARMING COORDINATOR — Tahap 1')
        print('=' * 70)
        print(f'  Master system ID  : {MASTER_SYSTEM_ID} (Owen arm manual)')
        print(f'  Slave system ID   : {SLAVE_SYSTEM_ID} (auto-follow master)')
        print(f'  Filter mekanisme   : system_id di VehicleStatus')
        print('=' * 70)
        print('\nPRINSIP KERJA:')
        print('  1. Wait sampai kedua drone data ter-detect')
        print('  2. Anda arm master via QGC/NSH')
        print('  3. Script auto-arm slave (mengikuti master)')
        print('  4. Anda disarm master via QGC/NSH')
        print('  5. Script auto-disarm slave')
        print('\nCtrl+C untuk exit + force disarm slave.\n')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def cb_status(self, msg):
        """Filter status: pisahkan master vs slave berdasarkan system_id."""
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
        """Log ACK dari command yang kita kirim ke slave."""
        result_str = {
            0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED',
            3: 'UNSUPPORTED', 4: 'FAILED', 5: 'IN_PROGRESS',
        }.get(msg.result, f'UNKNOWN({msg.result})')
        cmd_str = {
            176: 'DO_SET_MODE', 400: 'ARM_DISARM',
        }.get(msg.command, f'CMD_{msg.command}')

        self.get_logger().info(f'[SLAVE ACK] {cmd_str} -> {result_str}')
        self.count_ack += 1

        # Track offboard engaged untuk slave
        if msg.result == 0 and msg.command == 176:
            self.slave_offboard_engaged = True

    def _emergency(self, signum, frame):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — force disarm slave, exit !!\n')

    # ------------------------------------------------------------------
    # Vehicle commands (ke slave saja)
    # ------------------------------------------------------------------

    def send_slave_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = SLAVE_SYSTEM_ID
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_command.publish(msg)

    def pub_offboard_heartbeat(self):
        """Heartbeat + velocity mode (motor idle saat armed di ground)."""
        msg = OffboardControlMode()
        msg.position = False
        msg.velocity = True   # velocity mode — drone try zero velocity
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_offboard.publish(msg)

    def pub_setpoint_zero_velocity(self):
        """Setpoint velocity=0 supaya slave diam di tempat, motor idle."""
        msg = TrajectorySetpoint()
        # Position NaN → PX4 ignore, pakai velocity command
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

        # Emergency: force disarm slave lalu exit
        if self.emergency:
            self.send_slave_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            if self.tick % 5 == 0:
                print('  Emergency disarm slave sent...')
            if self.slave_arming_state == 1 or self.tick > 100:
                rclpy.shutdown()
            return

        # ============================================================
        # Phase 1: Wait sampai kedua drone data ter-detect
        # ============================================================
        if not (self.master_status_received and self.slave_status_received):
            if self.tick % 20 == 0:
                print(f'  Waiting data... '
                      f'master={self.count_master_status}, '
                      f'slave={self.count_slave_status}')

            if now_s > 20.0:
                print('\n✗ TIMEOUT: Tidak menerima data dari kedua drone')
                if self.count_master_status == 0:
                    print('  Master TIDAK online')
                if self.count_slave_status == 0:
                    print('  Slave TIDAK online')
                rclpy.shutdown()
            return

        # ============================================================
        # Phase 2: Kedua drone detected — coordination loop
        # ============================================================

        # Continuous heartbeat untuk slave (biar bisa Offboard mode kalau perlu)
        self.pub_offboard_heartbeat()
        self.pub_setpoint_zero_velocity()

        # Detect perubahan state master
        is_master_armed = (self.master_arming_state == 2)
        is_slave_armed = (self.slave_arming_state == 2)

        # Print status periodic
        if self.tick % 20 == 0:
            master_str = 'ARMED' if is_master_armed else 'DISARMED'
            slave_str = 'ARMED' if is_slave_armed else 'DISARMED'
            offboard_str = 'ENGAGED' if self.slave_offboard_engaged else 'NOT_ENGAGED'
            print(f'  [t={now_s:.1f}s] Master={master_str}, '
                  f'Slave={slave_str}, Slave_Offboard={offboard_str}')

        # ============================================================
        # Coordination logic — TERMINOLOGI: master leads, slave follows
        # ============================================================

        # Cooldown untuk retry command (jangan spam)
        can_send_cmd = (now_s - self.last_cmd_time) >= CMD_RETRY_INTERVAL_S

        # ---------------------------------------------------------
        # CASE 1: Master ARMED, slave belum ARMED → auto-arm slave
        # ---------------------------------------------------------
        if is_master_armed and not is_slave_armed:
            if not self.master_was_armed:
                # Baru detect master arm (transition)
                print(f'\n★ MASTER ARMED detected (nav_state={self.master_nav_state})')
                print('  → Trigger slave arming sequence...\n')
                self.master_was_armed = True

            if can_send_cmd:
                # Step 1: Kalau Offboard belum engaged, engage dulu
                if not self.slave_offboard_engaged:
                    self.send_slave_command(
                        VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                        param1=1.0, param2=6.0)
                    print('  >>> [Slave] DO_SET_MODE Offboard sent')
                    self.last_cmd_time = now_s
                # Step 2: Kalau Offboard engaged, kirim ARM
                else:
                    self.send_slave_command(
                        VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                        param1=1.0)
                    print('  >>> [Slave] ARM sent')
                    self.last_cmd_time = now_s

        # ---------------------------------------------------------
        # CASE 2: Master DISARMED, slave masih ARMED → auto-disarm slave
        # ---------------------------------------------------------
        elif not is_master_armed and is_slave_armed:
            if self.master_was_armed:
                # Baru detect master disarm (transition)
                print(f'\n★ MASTER DISARMED detected')
                print('  → Trigger slave disarming sequence...\n')
                self.master_was_armed = False
                # Reset offboard status supaya siap sequence baru nanti
                self.slave_offboard_engaged = False

            if can_send_cmd:
                self.send_slave_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=0.0)
                print('  >>> [Slave] DISARM sent')
                self.last_cmd_time = now_s

        # ---------------------------------------------------------
        # CASE 3: Kedua drone sinkron (both armed atau both disarmed)
        # → nothing to do, just monitor
        # ---------------------------------------------------------
        else:
            # Update tracking flag untuk case future transition
            self.master_was_armed = is_master_armed


def main(args=None):
    print('\n' + '=' * 70)
    print('PRE-FLIGHT CHECKLIST — SWARM ARMING COORDINATOR')
    print('=' * 70)
    print('  □ ⚠️  PROPELLER KEDUA DRONE DILEPAS')
    print('  □ Kedua Pixhawk powered + uxrce_dds_client running')
    print('  □ Kedua Pi + MicroXRCEAgent running')
    print('  □ Master MAV_SYS_ID = 2, Slave MAV_SYS_ID = 3')
    print('  □ Env laptop: Cyclone DDS + interface binding aktif')
    print('  □ QGC atau NSH master siap untuk manual arm/disarm')
    print('=' * 70)
    print('\nCATATAN:')
    print('  - Script TIDAK auto-arm master (Anda manual)')
    print('  - Script TIDAK auto-takeoff (arming only untuk Tahap 1)')
    print('  - Motor slave idle spin saat armed (propeller lepas, aman)')
    print('  - Ctrl+C = emergency disarm slave + exit\n')

    response = input('Ketik "start swarm" untuk lanjut, Enter untuk batal: ')
    if response.strip().lower() != 'start swarm':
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
