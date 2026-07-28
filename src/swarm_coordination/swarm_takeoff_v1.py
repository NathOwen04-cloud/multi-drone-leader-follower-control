"""
swarm_takeoff_v1.py
===================
Tahap 2 — Coordinated TAKEOFF - HOVER - LAND (full-auto, satu script kontrol
KEDUA drone). Lanjutan dari swarm_arming_v1.1.py.

KONSEP (Pola A — simetris, master TIDAK manual):
------------------------------------------------
- Satu script meng-arm, takeoff, hover, dan land KEDUA drone.
- Takeoff & hover pakai OFFBOARD (setpoint di-broadcast, tiap drone
  menerjemahkan di frame lokalnya sendiri → takeoff di tempat).
- Karena topic /fmu/in/... tanpa namespace = di-share (setpoint identik ke
  kedua drone), STAGGERING dilakukan lewat VehicleCommand per-target_system
  (arm/offboard/land), BUKAN lewat setpoint.
- Landing reverse (slave dulu, baru master) pakai NAV_LAND per-target
  (mode AUTO) — satu-satunya cara stagger turun tanpa namespace.

SETPOINT TAKEOFF (anti-drift, menghindari bug "motor spin ke titik 0,0"):
- position = [nan, nan, -ALT]  → kontrol posisi HANYA di sumbu Z (naik ke ALT)
- velocity = [0, 0, nan]       → tahan horizontal dengan kecepatan 0 (diam di
                                  tempat), tanpa perlu tahu posisi absolut XY
  Ini bikin drone naik lurus & tahan posisi tanpa harus baca posisi per-drone
  (yang memang tidak bisa dibedakan tanpa namespace).

SAFETY (BEDA dari test arming!):
--------------------------------
⚠️ INI TEST TERBANG PERTAMA — PROPELLER HARUS TERPASANG.
⚠️ Area outdoor lapang, jauh dari orang. GPS lock bagus.
⚠️ RC transmitter SIAP di tangan untuk ambil alih / kill manual.
⚠️ Ctrl+C = LAND OTOMATIS kedua drone (bukan disarm — disarm saat mengudara
   = jatuh). Untuk potong daya darurat total, pakai kill switch RC.

PRASYARAT (lihat memori swarm-hw-env-config):
- Env Cyclone DDS ter-export (RMW + CYCLONEDDS_URI interface wlxbc307e232d6a).
- MAV_SYS_ID master=2, slave=3. QoS best_effort.
- Kedua bridge uxrce_dds_client "Running, connected".
"""

import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleStatus, VehicleCommandAck)


# =============================================================================
# KONFIGURASI  (ubah di sini)
# =============================================================================
MASTER_SYSTEM_ID = 2      # MAV_SYS_ID Pixhawk master
SLAVE_SYSTEM_ID  = 3      # MAV_SYS_ID Pixhawk slave

TAKEOFF_ALTITUDE = 3.0    # meter (sama untuk kedua drone). NAIKKAN pelan-pelan.
HOVER_DURATION_S = 10.0   # lama hover sebelum mulai landing
STAGGER_DELAY_S  = 3.0    # jeda master↔slave (takeoff) & slave↔master (land)
WARMUP_S         = 2.0    # stream setpoint dulu sebelum engage offboard

DT = 0.1                  # loop 10 Hz
CMD_RETRY_INTERVAL_S = 0.5

# Enum PX4
ARMING_STATE_ARMED = 2
NAV_STATE_OFFBOARD = 14


class SwarmTakeoffCoordinator(Node):
    def __init__(self):
        super().__init__('swarm_takeoff_coordinator')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Publishers (broadcast — diterima kedua drone)
        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        # Subscribers
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.cb_ack, qos)

        # State master
        self.master_arming_state = 0
        self.master_nav_state = 0
        self.master_status_received = False
        # State slave
        self.slave_arming_state = 0
        self.slave_nav_state = 0
        self.slave_status_received = False

        # Sequence
        self.phase = 'WAIT_CONNECTION'
        self.phase_t0 = 0.0          # waktu masuk fase (untuk timer fase)
        self.last_cmd_time = 0.0
        self.tick = 0

        self.emergency = False
        signal.signal(signal.SIGINT, self._emergency)

        self.timer = self.create_timer(DT, self.cmdloop)
        self._print_startup()

    def _print_startup(self):
        print('\n' + '=' * 70)
        print('SWARM TAKEOFF COORDINATOR — TAHAP 2 (OFFBOARD SIMETRIS)')
        print('=' * 70)
        print(f'  Master sysid={MASTER_SYSTEM_ID}, Slave sysid={SLAVE_SYSTEM_ID}')
        print(f'  Altitude   : {TAKEOFF_ALTITUDE:.1f} m (kedua drone)')
        print(f'  Hover      : {HOVER_DURATION_S:.0f} s')
        print(f'  Stagger    : {STAGGER_DELAY_S:.0f} s')
        print('  Urutan     : TAKEOFF master → (3s) → slave → HOVER →'
              ' LAND slave → (3s) → LAND master')
        print('  Ctrl+C     : LAND OTOMATIS kedua drone (bukan disarm)')
        print('=' * 70 + '\n')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def cb_status(self, msg):
        if msg.system_id == MASTER_SYSTEM_ID:
            self.master_arming_state = msg.arming_state
            self.master_nav_state = msg.nav_state
            self.master_status_received = True
        elif msg.system_id == SLAVE_SYSTEM_ID:
            self.slave_arming_state = msg.arming_state
            self.slave_nav_state = msg.nav_state
            self.slave_status_received = True

    def cb_ack(self, msg):
        result_str = {
            0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED',
            3: 'UNSUPPORTED', 4: 'FAILED', 5: 'IN_PROGRESS',
        }.get(msg.result, f'UNKNOWN({msg.result})')
        cmd_str = {
            176: 'DO_SET_MODE', 400: 'ARM_DISARM', 21: 'NAV_LAND',
        }.get(msg.command, f'CMD_{msg.command}')
        self.get_logger().info(f'[ACK] {cmd_str} -> {result_str}')

    def _emergency(self, signum, frame):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — LAND OTOMATIS MASTER & SLAVE !!')
            print('   (untuk kill total, gunakan kill switch RC)\n')

    # ------------------------------------------------------------------
    # Publishers helper
    # ------------------------------------------------------------------
    def _now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def send_vehicle_command(self, target_sys, command,
                             param1=0.0, param2=0.0, param7=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.param7 = param7
        msg.target_system = target_sys
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._now_us()
        self.pub_command.publish(msg)

    def pub_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True     # kontrol posisi (sumbu Z)
        msg.velocity = True     # kontrol kecepatan (sumbu XY)
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self._now_us()
        self.pub_offboard.publish(msg)

    def pub_climb_setpoint(self):
        """Naik lurus ke -ALT (NED), tahan horizontal dg kecepatan 0."""
        msg = TrajectorySetpoint()
        msg.position = [float('nan'), float('nan'), -float(TAKEOFF_ALTITUDE)]
        msg.velocity = [0.0, 0.0, float('nan')]
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3
        msg.yaw = float('nan')          # tahan heading saat ini
        msg.yawspeed = float('nan')
        msg.timestamp = self._now_us()
        self.pub_setpoint.publish(msg)

    # ------------------------------------------------------------------
    # Command wrappers
    # ------------------------------------------------------------------
    def cmd_offboard(self, sysid):
        self.send_vehicle_command(
            sysid, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)

    def cmd_arm(self, sysid):
        self.send_vehicle_command(
            sysid, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

    def cmd_land(self, sysid):
        self.send_vehicle_command(sysid, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    # ------------------------------------------------------------------
    # Status helpers
    # ------------------------------------------------------------------
    def is_armed(self, which):
        s = self.master_arming_state if which == 'M' else self.slave_arming_state
        return s == ARMING_STATE_ARMED

    def is_offboard(self, which):
        s = self.master_nav_state if which == 'M' else self.slave_nav_state
        return s == NAV_STATE_OFFBOARD

    def _set_phase(self, name, now_s):
        self.phase = name
        self.phase_t0 = now_s
        print(f'\n=== FASE: {name} (t={now_s:.1f}s) ===')

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    def cmdloop(self):
        self.tick += 1
        now_s = self.tick * DT

        # Heartbeat + setpoint WAJIB tiap cycle (syarat offboard tetap aktif).
        self.pub_offboard_heartbeat()
        self.pub_climb_setpoint()

        can_send = (now_s - self.last_cmd_time) >= CMD_RETRY_INTERVAL_S
        t_in_phase = now_s - self.phase_t0

        # -------------------- EMERGENCY --------------------
        if self.emergency:
            if can_send:
                self.cmd_land(MASTER_SYSTEM_ID)
                self.cmd_land(SLAVE_SYSTEM_ID)
                self.last_cmd_time = now_s
                print('  Mengirim NAV_LAND ke MASTER & SLAVE...')
            if (not self.is_armed('M')) and (not self.is_armed('S')):
                print('\n✓ Kedua drone sudah disarm (landed). Selesai.')
                rclpy.shutdown()
            return

        # Status periodik
        if self.tick % 20 == 0:
            print(f'  [t={now_s:5.1f} | {self.phase}] '
                  f'M:{"ARM" if self.is_armed("M") else "dis"}/'
                  f'{"OFFB" if self.is_offboard("M") else "----"}  '
                  f'S:{"ARM" if self.is_armed("S") else "dis"}/'
                  f'{"OFFB" if self.is_offboard("S") else "----"}')

        # -------------------- STATE MACHINE --------------------
        if self.phase == 'WAIT_CONNECTION':
            if self.master_status_received and self.slave_status_received:
                print('\n★ Kedua drone terdeteksi.')
                self._set_phase('WARMUP', now_s)
            elif now_s > 20.0:
                print('\n✗ TIMEOUT: data status tidak lengkap. Cek bridge/env.')
                rclpy.shutdown()

        elif self.phase == 'WARMUP':
            # Biarkan setpoint mengalir sebelum engage offboard.
            if t_in_phase >= WARMUP_S:
                self._set_phase('TAKEOFF_MASTER', now_s)

        elif self.phase == 'TAKEOFF_MASTER':
            if can_send:
                if not self.is_offboard('M'):
                    print('  >>> [Master] DO_SET_MODE Offboard...')
                    self.cmd_offboard(MASTER_SYSTEM_ID)
                    self.last_cmd_time = now_s
                elif not self.is_armed('M'):
                    print('  >>> [Master] ARM (mulai naik)...')
                    self.cmd_arm(MASTER_SYSTEM_ID)
                    self.last_cmd_time = now_s
                else:
                    print('\n★ MASTER armed & offboard — naik ke '
                          f'{TAKEOFF_ALTITUDE:.1f} m.')
                    self._set_phase('STAGGER_TO_SLAVE', now_s)

        elif self.phase == 'STAGGER_TO_SLAVE':
            if t_in_phase >= STAGGER_DELAY_S:
                self._set_phase('TAKEOFF_SLAVE', now_s)

        elif self.phase == 'TAKEOFF_SLAVE':
            if can_send:
                if not self.is_offboard('S'):
                    print('  >>> [Slave] DO_SET_MODE Offboard...')
                    self.cmd_offboard(SLAVE_SYSTEM_ID)
                    self.last_cmd_time = now_s
                elif not self.is_armed('S'):
                    print('  >>> [Slave] ARM (mulai naik)...')
                    self.cmd_arm(SLAVE_SYSTEM_ID)
                    self.last_cmd_time = now_s
                else:
                    print('\n★ SLAVE armed & offboard. Mulai HOVER '
                          f'{HOVER_DURATION_S:.0f}s.')
                    self._set_phase('HOVER', now_s)

        elif self.phase == 'HOVER':
            # Setpoint konstan -ALT sudah di-stream tiap cycle → keduanya hover.
            if t_in_phase >= HOVER_DURATION_S:
                self._set_phase('LAND_SLAVE', now_s)

        elif self.phase == 'LAND_SLAVE':
            if can_send and self.is_armed('S'):
                print('  >>> [Slave] NAV_LAND...')
                self.cmd_land(SLAVE_SYSTEM_ID)
                self.last_cmd_time = now_s
            if not self.is_armed('S'):     # sudah landed & auto-disarm
                print('\n★ SLAVE landed & disarmed.')
                self._set_phase('STAGGER_TO_MASTER_LAND', now_s)

        elif self.phase == 'STAGGER_TO_MASTER_LAND':
            if t_in_phase >= STAGGER_DELAY_S:
                self._set_phase('LAND_MASTER', now_s)

        elif self.phase == 'LAND_MASTER':
            if can_send and self.is_armed('M'):
                print('  >>> [Master] NAV_LAND...')
                self.cmd_land(MASTER_SYSTEM_ID)
                self.last_cmd_time = now_s
            if not self.is_armed('M'):
                print('\n★ MASTER landed & disarmed.')
                self._set_phase('DONE', now_s)

        elif self.phase == 'DONE':
            print('\n' + '=' * 70)
            print('✓ SEKUENS TAKEOFF-HOVER-LAND SELESAI. Kedua drone di darat.')
            print('=' * 70)
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 70)
    print('PRE-FLIGHT CHECKLIST — SWARM TAKEOFF (TAHAP 2)')
    print('=' * 70)
    print('  □ ⚠️ PROPELLER TERPASANG (ini test TERBANG, bukan arming)')
    print('  □ Area outdoor lapang, jauh dari orang')
    print('  □ GPS lock bagus di KEDUA drone (EKF ok)')
    print('  □ RC transmitter SIAP di tangan (ambil alih / kill)')
    print('  □ Kedua bridge uxrce_dds_client: Running, connected')
    print('  □ Env Cyclone DDS ter-export di terminal ini')
    print('  □ Baterai kedua drone cukup')
    print(f'  □ Altitude target = {TAKEOFF_ALTITUDE:.1f} m — sesuai rencana?')
    print('=' * 70)
    resp = input('\nKetik "start" untuk mulai, Enter untuk batal: ')
    if resp.strip().lower() != 'start':
        print('Dibatalkan.')
        return

    rclpy.init(args=args)
    node = SwarmTakeoffCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
