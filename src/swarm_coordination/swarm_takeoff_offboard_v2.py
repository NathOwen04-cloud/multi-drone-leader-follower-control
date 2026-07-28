"""
swarm_takeoff_offboard_v2.py
============================
Tahap 2 — TAKEOFF-HOVER-LAND mode OFFBOARD, versi PERBAIKAN dari
swarm_takeoff_v1.py setelah analisis ulog uji terbang pertama.

BUG YANG DIPERBAIKI (dari ulog master+slave):
---------------------------------------------
Bug A "slave tidak hover, langsung turun":
  Penyebab: hover-countdown mulai begitu slave armed+offboard, padahal slave
  naik lebih lambat (baru ~3.3m saat countdown habis) → NAV_LAND terkirim
  saat slave masih naik. Offboard tak bisa baca altitude per-drone tanpa
  namespace, jadi kita TAK bisa tahu persis kapan sampai.
  Fix: tambah fase CLIMB dengan CLIMB_TIME generous (disesuaikan drone paling
  lambat) SEBELUM hover-countdown. Ini open-loop → tetap perlu di-tune.

Bug B/C "master tak bisa turun / disarm ditolak (not landed)":
  Penyebab: (1) script SPAM NAV_LAND tiap 0.5s → 'Landing at current position'
  berulang → land detector tak settle → 'Disarming denied: not landed';
  (2) LAND_SLAVE hanya lanjut kalau slave DISARMED, yang tak kunjung terjadi.
  Fix: kirim NAV_LAND SEKALI (rate-limit 1s, hanya bila belum AUTO_LAND);
  maju fase saat disarm ATAU timeout; dan STOP stream offboard begitu tidak
  ada lagi drone di OFFBOARD supaya land detector settle & auto-disarm jalan.

⚠️ Catatan: pendekatan offboard tanpa namespace TETAP buta-altitude (timing
open-loop). Untuk hasil lebih andal lihat swarm_takeoff_auto_v1.py (AUTO).

SAFETY: propeller terpasang, RC siap, Ctrl+C = NAV_LAND sekali (bukan disarm).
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
MASTER_SYSTEM_ID = 2
SLAVE_SYSTEM_ID  = 3

TAKEOFF_ALTITUDE = 5.0     # m (sama kedua drone, frame lokal masing-masing)
CLIMB_TIME_S     = 12.0    # << FIX Bug A: waktu naik utk drone TERLAMBAT capai alt
HOVER_DURATION_S = 10.0
STAGGER_DELAY_S  = 3.0
WARMUP_S         = 2.0
LAND_TIMEOUT_S   = 30.0    # batas tunggu disarm sebelum lanjut (FIX Bug B)

DT = 0.1
CMD_RETRY_INTERVAL_S = 1.0   # << FIX Bug C: 1s, bukan 0.5s spam

ARMING_ARMED  = 2
NAV_OFFBOARD  = 14
NAV_AUTO_LAND = 18


class SwarmTakeoffOffboardV2(Node):
    def __init__(self):
        super().__init__('swarm_takeoff_offboard_v2')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        self.pub_offboard = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.pub_cmd = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.cb_ack, qos)

        self.M = {'arm': 0, 'nav': 0, 'rx': False}
        self.S = {'arm': 0, 'nav': 0, 'rx': False}

        self.phase = 'WAIT_CONNECTION'
        self.phase_t0 = 0.0
        self.last_cmd_time = 0.0
        self.tick = 0
        self.emergency = False
        signal.signal(signal.SIGINT, self._emergency)

        self.timer = self.create_timer(DT, self.cmdloop)
        self._banner()

    def _banner(self):
        print('\n' + '=' * 70)
        print('SWARM TAKEOFF — OFFBOARD v2 (patched)')
        print('=' * 70)
        print(f'  Alt {TAKEOFF_ALTITUDE:.1f}m | Climb {CLIMB_TIME_S:.0f}s | '
              f'Hover {HOVER_DURATION_S:.0f}s | Stagger {STAGGER_DELAY_S:.0f}s')
        print('  NAV_LAND sekali (no-spam) + stop stream saat landing')
        print('=' * 70 + '\n')

    # ---------------- Callbacks ----------------
    def cb_status(self, msg):
        d = self.M if msg.system_id == MASTER_SYSTEM_ID else \
            (self.S if msg.system_id == SLAVE_SYSTEM_ID else None)
        if d is not None:
            d['arm'], d['nav'], d['rx'] = msg.arming_state, msg.nav_state, True

    def cb_ack(self, msg):
        r = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 3: 'UNSUPPORTED',
             4: 'FAILED', 5: 'IN_PROGRESS'}.get(msg.result, msg.result)
        c = {176: 'DO_SET_MODE', 400: 'ARM', 21: 'NAV_LAND'}.get(
            msg.command, f'CMD_{msg.command}')
        self.get_logger().info(f'[ACK] {c} -> {r}')

    def _emergency(self, *_):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — NAV_LAND kedua drone (sekali) !!\n')

    # ---------------- Publishers ----------------
    def _us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _cmd(self, sysid, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command, m.param1, m.param2 = command, p1, p2
        m.target_system = sysid
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        m.timestamp = self._us()
        self.pub_cmd.publish(m)

    def offboard_cmd(self, sysid):
        self._cmd(sysid, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, p1=1.0, p2=6.0)

    def arm(self, sysid):
        self._cmd(sysid, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=1.0)

    def land(self, sysid):
        self._cmd(sysid, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def stream_offboard(self):
        hb = OffboardControlMode()
        hb.position = True
        hb.velocity = True
        hb.timestamp = self._us()
        self.pub_offboard.publish(hb)

        sp = TrajectorySetpoint()
        sp.position = [float('nan'), float('nan'), -float(TAKEOFF_ALTITUDE)]
        sp.velocity = [0.0, 0.0, float('nan')]   # tahan XY dg kecepatan 0
        sp.acceleration = [float('nan')] * 3
        sp.jerk = [float('nan')] * 3
        sp.yaw = float('nan')
        sp.yawspeed = float('nan')
        sp.timestamp = self._us()
        self.pub_setpoint.publish(sp)

    # ---------------- Helpers ----------------
    @staticmethod
    def armed(d):    return d['arm'] == ARMING_ARMED
    @staticmethod
    def offb(d):     return d['nav'] == NAV_OFFBOARD
    @staticmethod
    def landing(d):  return d['nav'] == NAV_AUTO_LAND

    def _phase(self, name, now):
        self.phase, self.phase_t0 = name, now
        print(f'\n=== FASE: {name} (t={now:.1f}s) ===')

    def _should_stream(self):
        """Stream offboard hanya selama masih dibutuhkan.
        Berhenti begitu tidak ada drone di OFFBOARD (biar land detector settle)."""
        if self.phase in ('WAIT_CONNECTION', 'DONE'):
            return False
        if self.phase in ('LAND_MASTER',) or self.emergency:
            # Selama masih ada yang di offboard, tetap stream; kalau sudah tidak, stop.
            return self.offb(self.M) or self.offb(self.S)
        return True

    def _do_land(self, d, sysid, tag, now, nxt):
        if not self.armed(d):
            print(f'\n★ {tag} landed & disarmed.')
            self._phase(nxt, now)
            return
        if (not self.landing(d)) and (now - self.last_cmd_time) >= CMD_RETRY_INTERVAL_S:
            print(f'  >>> [{tag}] NAV_LAND...')
            self.land(sysid)
            self.last_cmd_time = now
        if (now - self.phase_t0) > LAND_TIMEOUT_S:
            print(f'\n⚠ {tag} belum disarm {LAND_TIMEOUT_S:.0f}s '
                  '(cek COM_DISARM_LAND). Lanjut.')
            self._phase(nxt, now)

    # ---------------- Main loop ----------------
    def cmdloop(self):
        self.tick += 1
        now = self.tick * DT
        t_in = now - self.phase_t0

        if self._should_stream():
            self.stream_offboard()

        if self.emergency:
            if (now - self.last_cmd_time) >= CMD_RETRY_INTERVAL_S:
                if self.armed(self.M):
                    self.land(MASTER_SYSTEM_ID)
                if self.armed(self.S):
                    self.land(SLAVE_SYSTEM_ID)
                self.last_cmd_time = now
                print('  NAV_LAND ke drone yang masih armed...')
            if not self.armed(self.M) and not self.armed(self.S):
                print('\n✓ Kedua drone disarmed. Selesai.')
                rclpy.shutdown()
            return

        if self.tick % 20 == 0:
            print(f'  [t={now:5.1f}|{self.phase}] '
                  f'M:{"ARM" if self.armed(self.M) else "dis"}/'
                  f'{"OFFB" if self.offb(self.M) else ("LAND" if self.landing(self.M) else "----")}  '
                  f'S:{"ARM" if self.armed(self.S) else "dis"}/'
                  f'{"OFFB" if self.offb(self.S) else ("LAND" if self.landing(self.S) else "----")}')

        can = (now - self.last_cmd_time) >= CMD_RETRY_INTERVAL_S

        if self.phase == 'WAIT_CONNECTION':
            if self.M['rx'] and self.S['rx']:
                print('\n★ Kedua drone terdeteksi.'); self._phase('WARMUP', now)
            elif now > 20.0:
                print('\n✗ TIMEOUT status.'); rclpy.shutdown()

        elif self.phase == 'WARMUP':
            if t_in >= WARMUP_S:
                self._phase('TAKEOFF_MASTER', now)

        elif self.phase == 'TAKEOFF_MASTER':
            if can:
                if not self.offb(self.M):
                    print('  >>> [Master] DO_SET_MODE Offboard...'); self.offboard_cmd(MASTER_SYSTEM_ID); self.last_cmd_time = now
                elif not self.armed(self.M):
                    print('  >>> [Master] ARM...'); self.arm(MASTER_SYSTEM_ID); self.last_cmd_time = now
                else:
                    print('\n★ Master armed & offboard — naik.'); self._phase('STAGGER_TO_SLAVE', now)

        elif self.phase == 'STAGGER_TO_SLAVE':
            if t_in >= STAGGER_DELAY_S:
                self._phase('TAKEOFF_SLAVE', now)

        elif self.phase == 'TAKEOFF_SLAVE':
            if can:
                if not self.offb(self.S):
                    print('  >>> [Slave] DO_SET_MODE Offboard...'); self.offboard_cmd(SLAVE_SYSTEM_ID); self.last_cmd_time = now
                elif not self.armed(self.S):
                    print('  >>> [Slave] ARM...'); self.arm(SLAVE_SYSTEM_ID); self.last_cmd_time = now
                else:
                    print(f'\n★ Slave armed & offboard. CLIMB {CLIMB_TIME_S:.0f}s '
                          '(tunggu keduanya capai altitude).'); self._phase('CLIMB', now)

        elif self.phase == 'CLIMB':
            # FIX Bug A: beri waktu naik SEBELUM hover-countdown (open-loop).
            if t_in >= CLIMB_TIME_S:
                print(f'\n★ Asumsi kedua drone di ~{TAKEOFF_ALTITUDE:.1f}m. HOVER.')
                self._phase('HOVER', now)

        elif self.phase == 'HOVER':
            if t_in >= HOVER_DURATION_S:
                self._phase('LAND_SLAVE', now)

        elif self.phase == 'LAND_SLAVE':
            self._do_land(self.S, SLAVE_SYSTEM_ID, 'Slave', now, 'STAGGER_TO_MASTER_LAND')

        elif self.phase == 'STAGGER_TO_MASTER_LAND':
            if t_in >= STAGGER_DELAY_S:
                self._phase('LAND_MASTER', now)

        elif self.phase == 'LAND_MASTER':
            # Stream berhenti otomatis via _should_stream saat master keluar OFFBOARD.
            self._do_land(self.M, MASTER_SYSTEM_ID, 'Master', now, 'DONE')

        elif self.phase == 'DONE':
            print('\n' + '=' * 70)
            print('✓ TAKEOFF-HOVER-LAND (OFFBOARD v2) SELESAI.')
            print('=' * 70)
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 70)
    print('PRE-FLIGHT — SWARM TAKEOFF OFFBOARD v2')
    print('=' * 70)
    print('  □ ⚠️ PROPELLER TERPASANG')
    print('  □ Area lapang, RC siap ambil alih/kill')
    print(f'  □ Altitude target {TAKEOFF_ALTITUDE:.1f}m, CLIMB_TIME {CLIMB_TIME_S:.0f}s')
    print('     (naikkan CLIMB_TIME kalau slave naik lambat)')
    print('  □ Bridge uxrce connected + env Cyclone DDS ter-export')
    print('=' * 70)
    if input('\nKetik "start" untuk mulai: ').strip().lower() != 'start':
        print('Dibatalkan.'); return
    rclpy.init(args=args)
    node = SwarmTakeoffOffboardV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
