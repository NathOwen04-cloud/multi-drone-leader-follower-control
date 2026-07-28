"""
swarm_leader_follower_circle_ns.py
==================================
Leader-follower CIRCLE, versi SATU NODE (gabungan) — untuk reliabilitas.

KENAPA DIGABUNG:
- Dua node terpisah (master script + follower) = dua peserta DDS -> trafik
  discovery ganda -> congesti WiFi -> arming master ditolak & aliran offboard
  tersendat (bahkan menjatuhkan master saat follower start di tengah).
- Satu node = separuh trafik, arming dalam satu urutan terkendali, tidak ada
  "node kedua" yang membanjiri WiFi saat master sudah mengudara.
- Ini pola yang sama dengan "swarm maju" yang terbukti terbang (RMSE ~0,24 m).

SKENARIO: master arm+takeoff -> slave arm+takeoff -> slave masuk formasi ->
master terbang LINGKARAN, slave mengikuti (master live + offset + velocity FF)
-> master kembali ke origin -> KEDUA drone position-land pelan bareng.

ARMING GIGIH: retry offboard+arm (berbasis STATE) tiap 0,5 dtk sampai benar-
benar armed+offboard (tahan link tersendat).

SAFETY: PROPELLER TERPASANG, area luas, RC siaga. COM_OF_LOSS_T set tinggi
(mis. 35s) di kedua Pixhawk. Ctrl+C = position-land pelan kedua drone.
"""

import math
import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleStatus, VehicleLocalPosition)


# =============================================================================
# KONFIGURASI
# =============================================================================
MASTER_NS, MASTER_SYS = 'px4_2', 2
SLAVE_NS,  SLAVE_SYS  = 'px4_3', 3

ALT            = 3.0     # tinggi terbang (m)
CIRCLE_RADIUS  = 1.5     # radius lingkaran (diameter 3 m)
SPEED          = 1.0     # m/s (pelan dulu -> formasi lebih rapat)
N_LOOPS        = 1       # jumlah putaran

OFF_X, OFF_Y   = -2.12, -2.12   # offset slave -> jarak diagonal 3,0 m

ALT_TOL        = 0.4
STAGGER_S      = 2.0
WARMUP_S       = 2.0
FORM_ERR       = 0.5     # ambang error formasi utk lanjut
FORM_HOLD_S    = 1.5
FORM_MAX_S     = 25.0
ARM_RETRY_S    = 0.5
ARM_MAX_S      = 60.0    # batas arming per drone

LAND_VZ         = 0.20
ON_GROUND_TOL   = 0.20
LAND_TIMEOUT_S  = 35.0

DT = 0.1
NAV_OFFBOARD = 14
ARMED = 2


class LFCircle(Node):
    def __init__(self):
        super().__init__('swarm_lf_circle_ns')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        def mk(ns, sysid, role):
            e = {'ns': ns, 'sys': sysid, 'role': role, 'arm': 0, 'nav': 0,
                 'x': 0.0, 'y': 0.0, 'z': 0.0, 'vx': 0.0, 'vy': 0.0,
                 'hdg': 0.0, 'pv': False, 'rx': False, 'last_arm': 0.0,
                 'land_x': 0.0, 'land_y': 0.0, 'land_z': 0.0}
            e['p_off'] = self.create_publisher(OffboardControlMode, f'/{ns}/fmu/in/offboard_control_mode', qos)
            e['p_sp'] = self.create_publisher(TrajectorySetpoint, f'/{ns}/fmu/in/trajectory_setpoint', qos)
            e['p_cmd'] = self.create_publisher(VehicleCommand, f'/{ns}/fmu/in/vehicle_command', qos)
            self.create_subscription(VehicleStatus, f'/{ns}/fmu/out/vehicle_status_v1',
                                     lambda m, e=e: self._st(m, e), qos)
            self.create_subscription(VehicleLocalPosition, f'/{ns}/fmu/out/vehicle_local_position',
                                     lambda m, e=e: self._lp(m, e), qos)
            return e
        self.M = mk(MASTER_NS, MASTER_SYS, 'MASTER')
        self.S = mk(SLAVE_NS, SLAVE_SYS, 'SLAVE')

        self.mstart_x = self.mstart_y = 0.0
        self.cx = self.cy = 0.0
        self.omega = SPEED / CIRCLE_RADIUS
        self.circle_time = (2 * math.pi / self.omega) * N_LOOPS
        self.circle_t0 = 0.0
        self.form_ok_since = None

        self.phase = 'WAIT'
        self.phase_t0 = 0.0
        self.tick = 0
        self.emergency = False
        signal.signal(signal.SIGINT, self._emerg)
        self.timer = self.create_timer(DT, self.loop)
        self._banner()

    def _banner(self):
        print('\n' + '=' * 66)
        print('LEADER-FOLLOWER CIRCLE (SATU NODE) — /px4_2 + /px4_3')
        print('=' * 66)
        print('  ALT=%.1fm radius=%.1fm speed=%.1fm/s loops=%d (t=%.1fs/loop)'
              % (ALT, CIRCLE_RADIUS, SPEED, N_LOOPS, 2 * math.pi / self.omega))
        print('  offset slave=(%.2f,%.2f) diag=%.2fm | arming gigih | land pelan'
              % (OFF_X, OFF_Y, math.hypot(OFF_X, OFF_Y)))
        print('  Ctrl+C = position-land pelan kedua drone')
        print('=' * 66 + '\n')

    # -------- callbacks --------
    def _st(self, m, e):
        e['arm'], e['nav'], e['rx'] = m.arming_state, m.nav_state, True

    def _lp(self, m, e):
        e['x'], e['y'], e['z'] = m.x, m.y, m.z
        e['vx'], e['vy'], e['hdg'] = m.vx, m.vy, m.heading
        e['pv'] = bool(m.xy_valid and m.z_valid)

    def _emerg(self, *_):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — position-land pelan kedua drone !!\n')

    # -------- publishers --------
    def _us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _hb(self, e):
        h = OffboardControlMode(); h.position = True; h.velocity = True
        h.timestamp = self._us(); e['p_off'].publish(h)

    def _sp(self, e, px, py, pz, vx=float('nan'), vy=float('nan'), yaw=0.0):
        s = TrajectorySetpoint()
        s.position = [px, py, pz]; s.velocity = [vx, vy, float('nan')]
        s.acceleration = [float('nan')] * 3; s.jerk = [float('nan')] * 3
        s.yaw = yaw; s.yawspeed = float('nan'); s.timestamp = self._us()
        e['p_sp'].publish(s)

    def _cmd(self, e, cmd, p1=0.0, p2=0.0):
        m = VehicleCommand(); m.command, m.param1, m.param2 = cmd, p1, p2
        m.target_system = e['sys']; m.target_component = 1
        m.source_system = 1; m.source_component = 1; m.from_external = True
        m.timestamp = self._us(); e['p_cmd'].publish(m)

    def _set_offb(self, e): self._cmd(e, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
    def _arm(self, e): self._cmd(e, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    @staticmethod
    def armed(e): return e['arm'] == ARMED
    @staticmethod
    def offb(e): return e['nav'] == NAV_OFFBOARD
    def alt(self, e): return -e['z']

    def target(self):
        h = self.M['hdg']
        wx = OFF_X * math.cos(h) - OFF_Y * math.sin(h)
        wy = OFF_X * math.sin(h) + OFF_Y * math.cos(h)
        return self.M['x'] + wx, self.M['y'] + wy

    def form_err(self):
        if not (self.S['pv'] and self.M['pv']):
            return 99.0
        tx, ty = self.target()
        return math.hypot(self.S['x'] - tx, self.S['y'] - ty)

    def _phase(self, n, now):
        self.phase, self.phase_t0 = n, now
        print(f'\n=== FASE: {n} (t={now:.1f}s) ===')

    def _persist_arm(self, e, now):
        """Retry offboard+arm gigih. True bila sudah armed+offboard."""
        if self.armed(e) and self.offb(e):
            return True
        if (now - self.phase_t0) >= WARMUP_S and (now - e['last_arm']) >= ARM_RETRY_S:
            e['last_arm'] = now
            if not self.offb(e):
                self._set_offb(e)
            elif not self.armed(e):
                self._arm(e)
        return False

    def _lock_land(self, e):
        e['land_x'], e['land_y'], e['land_z'] = e['x'], e['y'], e['z']

    def _do_land(self, e, now):
        """position-land pelan; return True bila sudah menyentuh tanah."""
        self._hb(e)
        tz = min(e['land_z'] + (now - self.phase_t0) * LAND_VZ, 0.5)
        self._sp(e, e['land_x'], e['land_y'], tz, yaw=0.0)
        return e['pv'] and self.alt(e) < ON_GROUND_TOL

    # -------- streaming setpoint per fase --------
    def stream(self, now):
        # MASTER
        ph = self.phase
        if ph in ('TAKEOFF_MASTER',):
            self._hb(self.M); self._sp(self.M, float('nan'), float('nan'), -ALT, vx=0.0, vy=0.0)
        elif ph in ('STAGGER', 'TAKEOFF_SLAVE', 'FORM', 'RETURN'):
            self._hb(self.M); self._sp(self.M, self.mstart_x, self.mstart_y, -ALT)
        elif ph == 'CIRCLE':
            th = -math.pi / 2 + self.omega * (now - self.circle_t0)
            x = self.cx + CIRCLE_RADIUS * math.cos(th)
            y = self.cy + CIRCLE_RADIUS * math.sin(th)
            vx = -CIRCLE_RADIUS * self.omega * math.sin(th)
            vy = CIRCLE_RADIUS * self.omega * math.cos(th)
            self._hb(self.M); self._sp(self.M, x, y, -ALT, vx=vx, vy=vy)
        # SLAVE
        if ph == 'TAKEOFF_SLAVE':
            self._hb(self.S); self._sp(self.S, float('nan'), float('nan'), -ALT, vx=0.0, vy=0.0)
        elif ph in ('FORM', 'CIRCLE', 'RETURN'):
            tx, ty = self.target()
            self._hb(self.S); self._sp(self.S, tx, ty, -ALT, vx=self.M['vx'], vy=self.M['vy'])

    # -------- main loop --------
    def loop(self):
        self.tick += 1
        now = self.tick * DT
        t_in = now - self.phase_t0

        if self.emergency:
            if self.phase != 'LAND_BOTH':
                if self.armed(self.M): self._lock_land(self.M)
                if self.armed(self.S): self._lock_land(self.S)
                self._phase('LAND_BOTH', now)

        if self.phase not in ('LAND_BOTH', 'DISARM', 'DONE'):
            self.stream(now)

        if self.tick % 20 == 0 and self.phase not in ('DONE',):
            print('  [t=%5.1f|%s] M:%s %.1fm S:%s %.1fm ferr=%.2f'
                  % (now, self.phase, 'ARM' if self.armed(self.M) else 'dis', self.alt(self.M),
                     'ARM' if self.armed(self.S) else 'dis', self.alt(self.S), self.form_err()))

        if self.phase == 'WAIT':
            if self.M['rx'] and self.S['rx'] and self.M['pv']:
                print('\n★ Kedua drone terdeteksi + posisi master valid.')
                self._phase('TAKEOFF_MASTER', now)
            elif now > 20:
                print('\n✗ TIMEOUT status/posisi.'); rclpy.shutdown()

        elif self.phase == 'TAKEOFF_MASTER':
            self._persist_arm(self.M, now)
            if self.M['pv'] and self.alt(self.M) >= ALT - ALT_TOL:
                self.mstart_x, self.mstart_y = self.M['x'], self.M['y']
                self.cx, self.cy = self.mstart_x, self.mstart_y + CIRCLE_RADIUS
                print('\n★ Master di %.1fm. Origin dikunci (%.1f,%.1f).' % (self.alt(self.M), self.mstart_x, self.mstart_y))
                self._phase('STAGGER', now)
            elif t_in > ARM_MAX_S:
                print('\n✗ Master gagal arm/takeoff %.0fs. Abort.' % ARM_MAX_S); self.emergency = True

        elif self.phase == 'STAGGER':
            if t_in >= STAGGER_S: self._phase('TAKEOFF_SLAVE', now)

        elif self.phase == 'TAKEOFF_SLAVE':
            self._persist_arm(self.S, now)
            if self.S['pv'] and self.alt(self.S) >= ALT - ALT_TOL:
                print('\n★ Slave di %.1fm. Masuk formasi.' % self.alt(self.S))
                self.form_ok_since = None
                self._phase('FORM', now)
            elif t_in > ARM_MAX_S:
                print('\n✗ Slave gagal arm/takeoff %.0fs. Abort.' % ARM_MAX_S); self.emergency = True

        elif self.phase == 'FORM':
            if self.form_err() < FORM_ERR:
                if self.form_ok_since is None: self.form_ok_since = now
                elif (now - self.form_ok_since) >= FORM_HOLD_S:
                    print('\n★ Slave di FORMASI. Master mulai CIRCLE.')
                    self.circle_t0 = now; self._phase('CIRCLE', now)
            else:
                self.form_ok_since = None
            if t_in > FORM_MAX_S:
                print('\n⚠ FORM timeout (err=%.2f). Lanjut CIRCLE.' % self.form_err())
                self.circle_t0 = now; self._phase('CIRCLE', now)

        elif self.phase == 'CIRCLE':
            if (now - self.circle_t0) >= self.circle_time:
                print('\n★ Circle selesai. Return ke origin.')
                self._phase('RETURN', now)

        elif self.phase == 'RETURN':
            dxy = math.hypot(self.M['x'] - self.mstart_x, self.M['y'] - self.mstart_y)
            if dxy < 0.3 or t_in > 15:
                print('\n★ Master di origin. LAND BARENG.')
                self._lock_land(self.M); self._lock_land(self.S)
                self._phase('LAND_BOTH', now)

        elif self.phase == 'LAND_BOTH':
            gm = self._do_land(self.M, now) if self.armed(self.M) else True
            gs = self._do_land(self.S, now) if self.armed(self.S) else True
            if (gm and gs) or t_in > LAND_TIMEOUT_S:
                print('\n★ Kedua drone di tanah. DISARM.')
                self._phase('DISARM', now)

        elif self.phase == 'DISARM':
            if self.tick % 5 == 0:
                if self.armed(self.M): self._cmd(self.M, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
                if self.armed(self.S): self._cmd(self.S, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
            if (not self.armed(self.M) and not self.armed(self.S)) or t_in > 4:
                print('\n✓ Selesai.'); self._phase('DONE', now)

        elif self.phase == 'DONE':
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 66)
    print('PRE-FLIGHT — LEADER-FOLLOWER CIRCLE (SATU NODE)')
    print('=' * 66)
    print('  [ ] ⚠️ PROPELLER TERPASANG, AREA LUAS')
    print('  [ ] Slave ditaruh ~di posisi offset (belakang-kiri master)')
    print('  [ ] GPS lock bagus KEDUA drone, EKF sehat (z_valid), RC siaga')
    print('  [ ] COM_OF_LOSS_T tinggi (mis. 35s) di kedua Pixhawk')
    print('  [ ] /px4_2 & /px4_3 tampil di ros2 topic list')
    print('=' * 66)
    if input('\nKetik "start" untuk mulai: ').strip().lower() != 'start':
        print('Dibatalkan.'); return
    rclpy.init(args=args)
    node = LFCircle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
