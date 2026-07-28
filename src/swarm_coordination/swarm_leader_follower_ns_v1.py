"""
swarm_leader_follower_ns_v1.py
==============================
Tahap 3 — LEADER-FOLLOWER, NAMESPACE (/px4_2 master, /px4_3 slave).
Konsep dari simple_swarm.py, versi hardware.

SKENARIO:
  1. Master takeoff (naik di tempat) ke ALT.  (sequential)
  2. Slave takeoff (naik di tempat) ke ALT.
  3. Slave pindah ke FORMASI = posisi master + offset (baca posisi master
     real-time via /px4_2/.../vehicle_local_position) lalu menahannya.
  4. MASTER MAJU LURUS +FORWARD_DIST m ke UTARA (yaw dipatok 0 = utara).
     Slave MENGIKUTI terus (target = posisi master live + offset).
  5. Setelah maju, tahan sebentar, lalu LAND BARENG (kedua drone bersamaan,
     beda dari takeoff yang sequential).

OFFSET slave (frame master, master menghadap utara):
  3 m di BELAKANG (-X/selatan) dan 3 m di KIRI (-Y/barat) -> jarak ~4.24 m
  (separasi aman). Offset dirotasi oleh heading master (formasi ikut arah master).

ANTI-LUNGE: saat takeoff, slave naik DI TEMPAT dulu (bukan langsung ke
formasi) supaya tidak menyambar horizontal dari darat. Baru setelah di
altitude, transisi ke follow.

SAFETY: PROPELLER TERPASANG. Area LUAS (master maju 5 m). RC siap kill.
  Taruh slave di darat kira-kira di posisi offset (belakang-kiri master) biar
  koreksi horizontal saat FORM kecil. Ctrl+C = NAV_LAND kedua drone.
"""

import math
import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleStatus, VehicleCommandAck, VehicleLocalPosition)


# =============================================================================
# KONFIGURASI
# =============================================================================
ALT          = 3.0     # m, tinggi terbang (rendah dulu utk uji follower)
FORWARD_DIST = 5.0     # m, jarak maju master ke utara
MOVE_TIME_S  = 12.0    # durasi maju (5m/12s ~ 0.42 m/s, pelan & aman)
OFF_X        = -3.0    # offset slave: -X = 3m di belakang master
OFF_Y        = -3.0    # offset slave: -Y = 3m di kiri master (saat hadap utara)

ALT_TOL       = 0.4
STAGGER_S     = 2.0    # jeda takeoff master->slave
WARMUP_S      = 2.0
CLIMB_MAX_S   = 15.0
FORM_SETTLE_S = 6.0    # tunggu slave capai formasi sebelum master maju
HOLD_S        = 3.0    # tahan setelah maju sebelum land
LAND_TIMEOUT_S = 30.0

DT = 0.1
CMD_RETRY_INTERVAL_S = 1.0

ARMING_ARMED  = 2
NAV_OFFBOARD  = 14
NAV_AUTO_LAND = 18


class LeaderFollowerNS(Node):
    def __init__(self):
        super().__init__('leader_follower_ns')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        def mk(ns, sysid, role):
            e = {'ns': ns, 'sysid': sysid, 'role': role,
                 'arm': 0, 'nav': 0, 'status_rx': False, 'active': False,
                 'active_t0': 0.0, 'x': 0.0, 'y': 0.0, 'z': 0.0,
                 'vx': 0.0, 'vy': 0.0, 'hdg': 0.0, 'pv': False}
            e['pub_off'] = self.create_publisher(
                OffboardControlMode, f'/{ns}/fmu/in/offboard_control_mode', qos)
            e['pub_sp'] = self.create_publisher(
                TrajectorySetpoint, f'/{ns}/fmu/in/trajectory_setpoint', qos)
            e['pub_cmd'] = self.create_publisher(
                VehicleCommand, f'/{ns}/fmu/in/vehicle_command', qos)
            self.create_subscription(VehicleStatus, f'/{ns}/fmu/out/vehicle_status_v1',
                                     lambda m, e=e: self._status(m, e), qos)
            self.create_subscription(VehicleLocalPosition, f'/{ns}/fmu/out/vehicle_local_position',
                                     lambda m, e=e: self._lpos(m, e), qos)
            self.create_subscription(VehicleCommandAck, f'/{ns}/fmu/out/vehicle_command_ack',
                                     lambda m, e=e: self._ack(m, e), qos)
            return e

        self.M = mk('px4_2', 2, 'MASTER')
        self.S = mk('px4_3', 3, 'SLAVE')
        self.mstart_x = 0.0
        self.mstart_y = 0.0
        self.phase = 'WAIT'
        self.phase_t0 = 0.0
        self.last_cmd = 0.0
        self.tick = 0
        self.emergency = False
        signal.signal(signal.SIGINT, self._emergency)
        self.timer = self.create_timer(DT, self.loop)
        self._banner()

    def _banner(self):
        print('\n' + '=' * 68)
        print('LEADER-FOLLOWER NS — master maju +%.0fm, slave ikut, LAND bareng' % FORWARD_DIST)
        print('=' * 68)
        print('  ALT=%.1fm  offset slave=(%.0f,%.0f) (belakang-kiri)' % (ALT, OFF_X, OFF_Y))
        print('  maju %.0fm dalam %.0fs' % (FORWARD_DIST, MOVE_TIME_S))
        print('  AREA LUAS. Taruh slave di posisi offset. Ctrl+C = NAV_LAND both.')
        print('=' * 68 + '\n')

    # -------- callbacks --------
    def _status(self, m, e):
        e['arm'], e['nav'], e['status_rx'] = m.arming_state, m.nav_state, True

    def _lpos(self, m, e):
        e['x'], e['y'], e['z'] = m.x, m.y, m.z
        e['vx'], e['vy'], e['hdg'] = m.vx, m.vy, m.heading
        e['pv'] = bool(m.xy_valid and m.z_valid)

    def _ack(self, m, e):
        r = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 4: 'FAILED'}.get(m.result, m.result)
        c = {176: 'DO_SET_MODE', 400: 'ARM', 21: 'NAV_LAND'}.get(m.command, m.command)
        self.get_logger().info(f"[{e['role']}] {c} -> {r}")

    def _emergency(self, *_):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — NAV_LAND kedua drone !!\n')

    # -------- publishers --------
    def _us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _hb(self, e):
        hb = OffboardControlMode()
        hb.position = True
        hb.velocity = True
        hb.timestamp = self._us()
        e['pub_off'].publish(hb)

    def _sp(self, e, px, py, vx=float('nan'), vy=float('nan'), yaw=0.0):
        sp = TrajectorySetpoint()
        sp.position = [px, py, -float(ALT)]
        sp.velocity = [vx, vy, float('nan')]
        sp.acceleration = [float('nan')] * 3
        sp.jerk = [float('nan')] * 3
        sp.yaw = yaw
        sp.yawspeed = float('nan')
        sp.timestamp = self._us()
        e['pub_sp'].publish(sp)

    def _sp_climb(self, e):
        # naik di tempat: tahan XY dg kecepatan 0, kontrol Z ke -ALT
        self._sp(e, float('nan'), float('nan'), vx=0.0, vy=0.0, yaw=0.0)

    def cmd(self, e, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command, m.param1, m.param2 = command, p1, p2
        m.target_system = e['sysid']
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        m.timestamp = self._us()
        e['pub_cmd'].publish(m)

    def set_offboard(self, e):
        self.cmd(e, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    def arm(self, e):
        self.cmd(e, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def land(self, e):
        self.cmd(e, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    @staticmethod
    def armed(e):
        return e['arm'] == ARMING_ARMED

    @staticmethod
    def offb(e):
        return e['nav'] == NAV_OFFBOARD

    @staticmethod
    def landing(e):
        return e['nav'] == NAV_AUTO_LAND

    def alt(self, e):
        return -e['z']

    def reached(self, e):
        return e['pv'] and self.alt(e) >= (ALT - ALT_TOL)

    def _phase(self, n, now):
        self.phase, self.phase_t0 = n, now
        print(f'\n=== FASE: {n} (t={now:.1f}s) ===')

    def slave_target(self):
        """Posisi target slave = posisi master live + offset (rotasi heading master)."""
        h = self.M['hdg']
        wx = OFF_X * math.cos(h) - OFF_Y * math.sin(h)
        wy = OFF_X * math.sin(h) + OFF_Y * math.cos(h)
        return self.M['x'] + wx, self.M['y'] + wy

    def _do_takeoff(self, e, now, nxt):
        if not e['active']:
            e['active'] = True
            e['active_t0'] = now
        if self.reached(e) or (now - self.phase_t0) > CLIMB_MAX_S:
            print(f"\n★ {e['role']} di altitude (alt={self.alt(e):.1f}m).")
            self._phase(nxt, now)
            return
        if (now - e['active_t0']) >= WARMUP_S and (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
            if not self.offb(e):
                print(f"  >>> [{e['role']}] Offboard...")
                self.set_offboard(e)
                self.last_cmd = now
            elif not self.armed(e):
                print(f"  >>> [{e['role']}] ARM...")
                self.arm(e)
                self.last_cmd = now

    # -------- streaming setpoint per fase --------
    def stream_setpoints(self):
        now = self.tick * DT
        # MASTER
        if self.M['active']:
            self._hb(self.M)
            if self.phase in ('TAKEOFF_MASTER', 'CAPTURE'):
                self._sp_climb(self.M)
            elif self.phase == 'FORWARD':
                ramp = min(1.0, (now - self.phase_t0) / MOVE_TIME_S)
                self._sp(self.M, self.mstart_x + FORWARD_DIST * ramp, self.mstart_y, yaw=0.0)
            elif self.phase in ('STAGGER', 'TAKEOFF_SLAVE', 'FORM'):
                self._sp(self.M, self.mstart_x, self.mstart_y, yaw=0.0)          # hold start
            elif self.phase == 'HOLD':
                self._sp(self.M, self.mstart_x + FORWARD_DIST, self.mstart_y, yaw=0.0)
        # SLAVE
        if self.S['active']:
            self._hb(self.S)
            if self.phase == 'TAKEOFF_SLAVE':
                self._sp_climb(self.S)
            elif self.phase in ('FORM', 'FORWARD', 'HOLD'):
                if self.M['pv']:
                    tx, ty = self.slave_target()
                    self._sp(self.S, tx, ty, vx=self.M['vx'], vy=self.M['vy'], yaw=0.0)
                else:
                    self._sp_climb(self.S)   # master pos invalid -> tahan di tempat

    def loop(self):
        self.tick += 1
        now = self.tick * DT
        self.stream_setpoints()

        if self.emergency:
            for e in (self.M, self.S):
                e['active'] = False
            if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                if self.armed(self.M):
                    self.land(self.M)
                if self.armed(self.S):
                    self.land(self.S)
                self.last_cmd = now
                print('  NAV_LAND ke yang masih armed...')
            if not self.armed(self.M) and not self.armed(self.S):
                print('\n✓ Keduanya disarmed. Selesai.')
                rclpy.shutdown()
            return

        if self.tick % 20 == 0:
            print(f'  [t={now:5.1f}|{self.phase}] '
                  f'M:{"ARM" if self.armed(self.M) else "dis"} '
                  f'({self.M["x"]:.1f},{self.M["y"]:.1f},{self.alt(self.M):.1f})  '
                  f'S:{"ARM" if self.armed(self.S) else "dis"} '
                  f'({self.S["x"]:.1f},{self.S["y"]:.1f},{self.alt(self.S):.1f})')

        if self.phase == 'WAIT':
            if self.M['status_rx'] and self.S['status_rx'] and self.M['pv']:
                print('\n★ Kedua drone terdeteksi + posisi master valid.')
                self._phase('TAKEOFF_MASTER', now)
            elif now > 20.0:
                print('\n✗ TIMEOUT status/posisi.')
                rclpy.shutdown()

        elif self.phase == 'TAKEOFF_MASTER':
            self._do_takeoff(self.M, now, 'CAPTURE')

        elif self.phase == 'CAPTURE':
            self.mstart_x, self.mstart_y = self.M['x'], self.M['y']
            print(f'  Master start dikunci: ({self.mstart_x:.1f}, {self.mstart_y:.1f})')
            self._phase('STAGGER', now)

        elif self.phase == 'STAGGER':
            if (now - self.phase_t0) >= STAGGER_S:
                self._phase('TAKEOFF_SLAVE', now)

        elif self.phase == 'TAKEOFF_SLAVE':
            self._do_takeoff(self.S, now, 'FORM')

        elif self.phase == 'FORM':
            if (now - self.phase_t0) >= FORM_SETTLE_S:
                print('\n★ Slave di formasi. Master MAJU.')
                self._phase('FORWARD', now)

        elif self.phase == 'FORWARD':
            if (now - self.phase_t0) >= MOVE_TIME_S:
                print(f'\n★ Master capai +{FORWARD_DIST:.0f}m. Tahan {HOLD_S:.0f}s.')
                self._phase('HOLD', now)

        elif self.phase == 'HOLD':
            if (now - self.phase_t0) >= HOLD_S:
                print('\n★ LAND BARENG.')
                self._phase('LAND_BOTH', now)

        elif self.phase == 'LAND_BOTH':
            if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                if self.armed(self.M) and not self.landing(self.M):
                    self.land(self.M)
                if self.armed(self.S) and not self.landing(self.S):
                    self.land(self.S)
                self.last_cmd = now
            for e in (self.M, self.S):
                if self.landing(e):
                    e['active'] = False
            if (not self.armed(self.M) and not self.armed(self.S)) or (now - self.phase_t0) > LAND_TIMEOUT_S:
                print('\n★ Kedua drone landed/disarmed.')
                self._phase('DONE', now)

        elif self.phase == 'DONE':
            print('\n' + '=' * 68)
            print('✓ LEADER-FOLLOWER SELESAI.')
            print('=' * 68)
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 68)
    print('PRE-FLIGHT — LEADER-FOLLOWER NS (Tahap 3)')
    print('=' * 68)
    print('  [ ] PROPELLER TERPASANG, AREA LUAS (master maju 5m)')
    print('  [ ] Slave diletakkan ~di posisi offset (3m belakang + 3m kiri master)')
    print('  [ ] GPS lock bagus KEDUA drone (follow butuh posisi akurat)')
    print('  [ ] RC siap ambil alih/kill, battery cukup')
    print('  [ ] ALT=%.1fm; /px4_2 & /px4_3 tampil di ros2 topic list' % ALT)
    print('=' * 68)
    if input('\nKetik "start" untuk mulai: ').strip().lower() != 'start':
        print('Dibatalkan.')
        return
    rclpy.init(args=args)
    node = LeaderFollowerNS()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
