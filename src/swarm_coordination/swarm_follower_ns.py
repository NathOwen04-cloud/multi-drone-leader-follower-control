"""
swarm_follower_ns.py
====================
Node FOLLOWER (pengganti simple_swarm.py untuk hardware namespace).
Mengatur SLAVE (/px4_3) untuk mengikuti MASTER (/px4_2) dalam formasi.

KONSEP (sesuai simple_swarm.py — pemisahan peran):
- Node ini TIDAK mengendalikan master. Master diterbangkan script trajektori
  terpisah (mis. offboard_circle_v9_1A_master_ns.py).
- Node ini hanya MEMBACA posisi/status master (/px4_2/.../vehicle_local_position)
  lalu menggerakkan slave = posisi master + offset (dirotasi heading master) +
  velocity feedforward, seperti simple_swarm.
- Karena hanya mengikuti posisi master live, node ini TRAJEKTORI-AGNOSTIK:
  satu file untuk circle, square, maupun lemniscate.

HANDSHAKE:
- Setelah slave naik & mencapai formasi, node publish /swarm/slave_ready = True.
  Script master menunggu flag ini sebelum mengeksekusi trajektori → koordinasi
  deterministik (tidak tergantung tebakan waktu).

LANDING (gaya "position land" Variant A, TIDAK agresif):
- Saat master terdeteksi turun, slave turun PELAN di dalam OFFBOARD: XY dikunci
  di tempat, setpoint Z di-ramp turun LAND_VZ=0.20 m/s, lalu DISARM saat dekat
  tanah. Bukan NAV_LAND/AUTO.LAND.

ANTI-LUNGE: saat aktivasi, slave naik DI TEMPAT dulu ke altitude master, baru
transisi ke formasi (hindari menyambar horizontal dari darat).

SAFETY: ⚠️ PROPELLER TERPASANG. Slave ditaruh ~di posisi offset. Ctrl+C =
position-land pelan; kill keras via RC.
"""

import math
import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleStatus, VehicleLocalPosition)
from std_msgs.msg import Bool


# =============================================================================
# KONFIGURASI
# =============================================================================
MASTER_NS = 'px4_2'
SLAVE_NS  = 'px4_3'
SLAVE_SYSID = 3

OFF_X = -3.0     # slave 3 m di belakang master (-X saat master hadap utara)
OFF_Y = -3.0     # slave 3 m di kiri master (-Y)

FLYING_ALT   = 1.0   # master dianggap "terbang" bila altitude > 1 m
STAGGER_S    = 2.0   # jeda setelah master terbang sebelum slave naik
WARMUP_S     = 2.0
CLIMB_MAX_S  = 15.0  # fallback bila altitude tak terkonfirmasi
FORM_SETTLE_S = 6.0  # tunggu slave stabil di formasi sebelum slave_ready
ALT_TOL      = 0.4

LAND_VZ         = 0.20   # kecepatan turun position-land (m/s)
ON_GROUND_Z_TOL = 0.20
LAND_TIMEOUT_S  = 30.0

DT = 0.1
CMD_RETRY_INTERVAL_S = 1.0

ARMING_ARMED = 2
NAV_OFFBOARD = 14


class SwarmFollowerNS(Node):
    def __init__(self):
        super().__init__('swarm_follower_ns')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        # Master state (read-only)
        self.m = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'vx': 0.0, 'vy': 0.0,
                  'hdg': 0.0, 'pv': False, 'arm': 0, 'rx': False}
        # Slave state
        self.s = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'pv': False,
                  'arm': 0, 'nav': 0, 'rx': False}

        # Subscribers — MASTER
        self.create_subscription(VehicleLocalPosition,
            f'/{MASTER_NS}/fmu/out/vehicle_local_position', self.cb_m_pos, qos)
        self.create_subscription(VehicleStatus,
            f'/{MASTER_NS}/fmu/out/vehicle_status_v1', self.cb_m_status, qos)
        # Subscribers — SLAVE
        self.create_subscription(VehicleLocalPosition,
            f'/{SLAVE_NS}/fmu/out/vehicle_local_position', self.cb_s_pos, qos)
        self.create_subscription(VehicleStatus,
            f'/{SLAVE_NS}/fmu/out/vehicle_status_v1', self.cb_s_status, qos)

        # Publishers — SLAVE
        self.pub_off = self.create_publisher(
            OffboardControlMode, f'/{SLAVE_NS}/fmu/in/offboard_control_mode', qos)
        self.pub_sp = self.create_publisher(
            TrajectorySetpoint, f'/{SLAVE_NS}/fmu/in/trajectory_setpoint', qos)
        self.pub_cmd = self.create_publisher(
            VehicleCommand, f'/{SLAVE_NS}/fmu/in/vehicle_command', qos)
        # Handshake
        self.pub_ready = self.create_publisher(Bool, '/swarm/slave_ready', qos)

        self.phase = 'WAIT_MASTER'
        self.phase_t0 = 0.0
        self.last_cmd = 0.0
        self.tick = 0
        self.slave_ready = False
        self.land_x = self.land_y = self.land_z0 = 0.0
        self.emergency = False
        signal.signal(signal.SIGINT, self._emergency)
        self.timer = self.create_timer(DT, self.loop)
        self._banner()

    def _banner(self):
        print('\n' + '=' * 66)
        print('SWARM FOLLOWER NS — slave /%s ikuti master /%s' % (SLAVE_NS, MASTER_NS))
        print('=' * 66)
        print('  Offset slave = (%.0f, %.0f) (belakang-kiri master)' % (OFF_X, OFF_Y))
        print('  Handshake: publish /swarm/slave_ready saat slave di formasi')
        print('  Land: position-land pelan (LAND_VZ=%.2f m/s). Ctrl+C = land pelan.' % LAND_VZ)
        print('=' * 66 + '\n')

    # -------- callbacks --------
    def cb_m_pos(self, msg):
        self.m['x'], self.m['y'], self.m['z'] = msg.x, msg.y, msg.z
        self.m['vx'], self.m['vy'], self.m['hdg'] = msg.vx, msg.vy, msg.heading
        self.m['pv'] = bool(msg.xy_valid and msg.z_valid)

    def cb_m_status(self, msg):
        self.m['arm'], self.m['rx'] = msg.arming_state, True

    def cb_s_pos(self, msg):
        self.s['x'], self.s['y'], self.s['z'] = msg.x, msg.y, msg.z
        self.s['pv'] = bool(msg.xy_valid and msg.z_valid)

    def cb_s_status(self, msg):
        self.s['arm'], self.s['nav'], self.s['rx'] = msg.arming_state, msg.nav_state, True

    def _emergency(self, *_):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — SLAVE position-land pelan !!\n')

    # -------- helpers --------
    def _us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _hb(self):
        hb = OffboardControlMode()
        hb.position = True
        hb.velocity = True
        hb.timestamp = self._us()
        self.pub_off.publish(hb)

    def _sp(self, px, py, pz, vx=float('nan'), vy=float('nan'), yaw=0.0):
        m = TrajectorySetpoint()
        m.position = [px, py, pz]
        m.velocity = [vx, vy, float('nan')]
        m.acceleration = [float('nan')] * 3
        m.jerk = [float('nan')] * 3
        m.yaw = yaw
        m.yawspeed = float('nan')
        m.timestamp = self._us()
        self.pub_sp.publish(m)

    def cmd(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command, m.param1, m.param2 = command, p1, p2
        m.target_system = SLAVE_SYSID
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        m.timestamp = self._us()
        self.pub_cmd.publish(m)

    def set_offboard(self):
        self.cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    def arm(self):
        self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def disarm(self):
        self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)

    def publish_ready(self):
        b = Bool()
        b.data = self.slave_ready
        self.pub_ready.publish(b)

    @staticmethod
    def armed(d):
        return d['arm'] == ARMING_ARMED

    def m_alt(self):
        return -self.m['z']

    def s_alt(self):
        return -self.s['z']

    def master_flying(self):
        return self.armed(self.m) and self.m['pv'] and self.m_alt() > FLYING_ALT

    def slave_target(self):
        h = self.m['hdg']
        wx = OFF_X * math.cos(h) - OFF_Y * math.sin(h)
        wy = OFF_X * math.sin(h) + OFF_Y * math.cos(h)
        return self.m['x'] + wx, self.m['y'] + wy, h

    def _phase(self, name, now):
        self.phase, self.phase_t0 = name, now
        print(f'\n=== FASE: {name} (t={now:.1f}s) ===')

    # -------- main loop --------
    def loop(self):
        self.tick += 1
        now = self.tick * DT
        t_in = now - self.phase_t0
        self.publish_ready()   # broadcast handshake tiap cycle

        # ---------- EMERGENCY ----------
        if self.emergency:
            self.slave_ready = False
            if self.armed(self.s) and self.phase not in ('LAND', 'DISARM', 'DONE'):
                self._begin_land(now)
            # jalankan LAND/DISARM di bawah
            if self.phase not in ('LAND', 'DISARM', 'DONE'):
                self._phase('LAND', now)

        if self.tick % 20 == 0 and self.phase != 'DONE':
            print('  [t=%5.1f|%s] M:%s alt=%.1f  S:%s alt=%.1f  ready=%s'
                  % (now, self.phase, 'ARM' if self.armed(self.m) else 'dis', self.m_alt(),
                     'ARM' if self.armed(self.s) else 'dis', self.s_alt(), self.slave_ready))

        # ---------- STATE MACHINE ----------
        if self.phase == 'WAIT_MASTER':
            if self.m['rx'] and self.s['rx'] and self.master_flying():
                print('\n★ Master terdeteksi TERBANG. Menyiapkan slave...')
                self._phase('STAGGER', now)

        elif self.phase == 'STAGGER':
            if t_in >= STAGGER_S:
                self._phase('TAKEOFF', now)

        elif self.phase == 'TAKEOFF':
            # naik DI TEMPAT ke altitude master (anti-lunge)
            self._hb()
            self._sp(float('nan'), float('nan'), self.m['z'], vx=0.0, vy=0.0, yaw=self.m['hdg'])
            reached = self.s['pv'] and abs(self.s['z'] - self.m['z']) < ALT_TOL
            if reached or t_in > CLIMB_MAX_S:
                print('\n★ Slave di altitude (%.1fm). Masuk formasi.' % self.s_alt())
                self._phase('FORM', now)
            elif t_in >= WARMUP_S and (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                if self.s['nav'] != NAV_OFFBOARD:
                    print('  >>> [Slave] Offboard...'); self.set_offboard(); self.last_cmd = now
                elif not self.armed(self.s):
                    print('  >>> [Slave] ARM...'); self.arm(); self.last_cmd = now

        elif self.phase == 'FORM':
            tx, ty, h = self.slave_target()
            self._hb()
            self._sp(tx, ty, self.m['z'], vx=self.m['vx'], vy=self.m['vy'], yaw=h)
            if t_in >= FORM_SETTLE_S:
                self.slave_ready = True
                print('\n★ Slave di FORMASI. slave_ready=True. FOLLOW.')
                self._phase('FOLLOW', now)

        elif self.phase == 'FOLLOW':
            tx, ty, h = self.slave_target()
            self._hb()
            self._sp(tx, ty, self.m['z'], vx=self.m['vx'], vy=self.m['vy'], yaw=h)
            # master turun / disarm -> slave ikut land pelan
            master_down = (not self.armed(self.m)) or (self.m['pv'] and self.m_alt() < FLYING_ALT)
            if master_down:
                print('\n★ Master turun/disarm. Slave position-land.')
                self.slave_ready = False
                self._begin_land(now)
                self._phase('LAND', now)

        elif self.phase == 'LAND':
            self._hb()
            target_z = self.land_z0 + t_in * LAND_VZ      # z naik ke 0 (turun)
            target_z = min(target_z, 0.5)                 # sedikit di bawah tanah
            self._sp(self.land_x, self.land_y, target_z, yaw=self.m['hdg'])
            if self.s['pv'] and self.s_alt() < ON_GROUND_Z_TOL:
                print('\n★ Slave menyentuh tanah. DISARM.')
                self._phase('DISARM', now)
            elif t_in > LAND_TIMEOUT_S:
                print('\n⚠ Land timeout. DISARM paksa.')
                self._phase('DISARM', now)

        elif self.phase == 'DISARM':
            if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                self.disarm(); self.last_cmd = now
            if not self.armed(self.s) or t_in > 3.0:
                print('\n✓ Slave disarmed. Selesai.')
                self._phase('DONE', now)

        elif self.phase == 'DONE':
            rclpy.shutdown()

    def _begin_land(self, now):
        """Kunci XY slave di posisi saat ini untuk position-land."""
        self.land_x = self.s['x']
        self.land_y = self.s['y']
        self.land_z0 = self.s['z']


def main(args=None):
    print('\n' + '=' * 66)
    print('PRE-FLIGHT — SWARM FOLLOWER NS')
    print('=' * 66)
    print('  [ ] ⚠️ PROPELLER TERPASANG, area luas')
    print('  [ ] Slave diletakkan ~di posisi offset (3m belakang + 3m kiri master)')
    print('  [ ] GPS lock bagus KEDUA drone, RC siap kill')
    print('  [ ] /px4_2 & /px4_3 tampil di ros2 topic list')
    print('  [ ] Jalankan bersama script master (mis. offboard_circle_v9_1A_master_ns.py)')
    print('=' * 66)
    if input('\nKetik "start" untuk mulai follower: ').strip().lower() != 'start':
        print('Dibatalkan.'); return
    rclpy.init(args=args)
    node = SwarmFollowerNS()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
