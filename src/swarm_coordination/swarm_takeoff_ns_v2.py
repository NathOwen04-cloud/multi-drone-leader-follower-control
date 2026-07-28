"""
swarm_takeoff_ns_v2.py
======================
Tahap 2 — TAKEOFF - HOVER - LAND, NAMESPACE, versi TIMING RAPIH.
Perbaikan dari swarm_takeoff_ns_v1: mengurangi master "menggantung lama".

TEMUAN ns_v1 (dari ulog): master hover ~45s, slave ~11s. Master menggantung
karena: sampai altitude duluan -> tunggu slave naik -> hover -> lalu MENUNGGU
slave TURUN & disarm PENUH -> stagger -> baru master turun.

PERUBAHAN di v2:
  1. LANDING BARENG: setelah hover, NAV_LAND dikirim ke KEDUA drone (hampir)
     bersamaan, tak menunggu slave disarm dulu. Ini memotong ~16s linger.
  2. STAGGER takeoff diperkecil (2s).
  3. Feedback altitude per-drone tetap (hover mulai setelah SLAVE benar-benar
     sampai altitude).

CATATAN: naik/turun lambat karena param. Untuk lebih cepat & simetris, di QGC
naikkan MPC_TKO_SPEED (mis. 1.5-2.0) dan MPC_LAND_SPEED di KEDUA drone.

SAFETY: ⚠️ PROPELLER TERPASANG. Ctrl+C = NAV_LAND kedua drone (sekali).
"""

import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleStatus, VehicleCommandAck, VehicleLocalPosition)


MASTER_ALT = 5.0
SLAVE_ALT  = 5.0
ALT_TOL    = 0.4

HOVER_S        = 10.0
STAGGER_S      = 2.0      # takeoff master->slave (dikecilkan dari 3s)
WARMUP_S       = 2.0
CLIMB_MAX_S    = 15.0
LAND_TIMEOUT_S = 30.0

DT = 0.1
CMD_RETRY_INTERVAL_S = 1.0

ARMING_ARMED  = 2
NAV_OFFBOARD  = 14
NAV_AUTO_LAND = 18

MASTER = ('px4_2', 2, 'MASTER', MASTER_ALT)
SLAVE  = ('px4_3', 3, 'SLAVE',  SLAVE_ALT)


class SwarmTakeoffNSv2(Node):
    def __init__(self):
        super().__init__('swarm_takeoff_ns_v2')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
        self.drones = {}
        for ns, sysid, role, alt in (MASTER, SLAVE):
            e = {'ns': ns, 'sysid': sysid, 'role': role, 'alt': alt,
                 'arm': 0, 'nav': 0, 'z': 0.0, 'z_valid': False,
                 'status_rx': False, 'active': False, 'active_t0': 0.0}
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
            self.drones[role] = e
        self.M, self.S = self.drones['MASTER'], self.drones['SLAVE']
        self.phase = 'WAIT'; self.phase_t0 = 0.0; self.last_cmd = 0.0
        self.tick = 0; self.emergency = False
        signal.signal(signal.SIGINT, self._emergency)
        self.timer = self.create_timer(DT, self.loop)
        self._banner()

    def _banner(self):
        print('\n' + '=' * 68)
        print('SWARM TAKEOFF NS v2 — timing rapih (LAND bareng)')
        print('=' * 68)
        print(f'  Alt M={MASTER_ALT:.1f} S={SLAVE_ALT:.1f}  Hover {HOVER_S:.0f}s  '
              f'Stagger {STAGGER_S:.0f}s')
        print('  Tips: naikkan MPC_TKO_SPEED & MPC_LAND_SPEED biar lebih cepat')
        print('=' * 68 + '\n')

    def _status(self, m, e): e['arm'], e['nav'], e['status_rx'] = m.arming_state, m.nav_state, True
    def _lpos(self, m, e): e['z'], e['z_valid'] = m.z, bool(m.z_valid)
    def _ack(self, m, e):
        r = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 4: 'FAILED'}.get(m.result, m.result)
        c = {176: 'DO_SET_MODE', 400: 'ARM', 21: 'NAV_LAND'}.get(m.command, m.command)
        self.get_logger().info(f"[{e['role']}] {c} -> {r}")
    def _emergency(self, *_):
        if not self.emergency:
            self.emergency = True; print('\n\n!! EMERGENCY — NAV_LAND kedua drone !!\n')

    def _us(self): return int(self.get_clock().now().nanoseconds / 1000)
    def stream_climb(self, e):
        hb = OffboardControlMode(); hb.position = True; hb.velocity = True; hb.timestamp = self._us()
        e['pub_off'].publish(hb)
        sp = TrajectorySetpoint()
        sp.position = [float('nan'), float('nan'), -float(e['alt'])]
        sp.velocity = [0.0, 0.0, float('nan')]
        sp.acceleration = [float('nan')] * 3; sp.jerk = [float('nan')] * 3
        sp.yaw = float('nan'); sp.yawspeed = float('nan'); sp.timestamp = self._us()
        e['pub_sp'].publish(sp)
    def cmd(self, e, command, p1=0.0, p2=0.0):
        m = VehicleCommand(); m.command, m.param1, m.param2 = command, p1, p2
        m.target_system = e['sysid']; m.target_component = 1
        m.source_system = 1; m.source_component = 1; m.from_external = True
        m.timestamp = self._us(); e['pub_cmd'].publish(m)
    def set_offboard(self, e): self.cmd(e, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
    def arm(self, e): self.cmd(e, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
    def land(self, e): self.cmd(e, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    @staticmethod
    def armed(e): return e['arm'] == ARMING_ARMED
    @staticmethod
    def offb(e): return e['nav'] == NAV_OFFBOARD
    @staticmethod
    def landing(e): return e['nav'] == NAV_AUTO_LAND
    def altitude(self, e): return -e['z']
    def reached(self, e): return e['z_valid'] and self.altitude(e) >= (e['alt'] - ALT_TOL)
    def _phase(self, n, now): self.phase, self.phase_t0 = n, now; print(f'\n=== FASE: {n} (t={now:.1f}s) ===')

    def _do_takeoff(self, e, now, nxt):
        if not e['active']: e['active'] = True; e['active_t0'] = now
        if self.reached(e) or (now - self.phase_t0) > CLIMB_MAX_S:
            tag = 'altitude OK' if self.reached(e) else 'TIMEOUT climb'
            print(f"\n★ {e['role']} {tag} (alt={self.altitude(e):.1f}m)."); self._phase(nxt, now); return
        if (now - e['active_t0']) >= WARMUP_S and (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
            if not self.offb(e): print(f"  >>> [{e['role']}] Offboard..."); self.set_offboard(e); self.last_cmd = now
            elif not self.armed(e): print(f"  >>> [{e['role']}] ARM (naik)..."); self.arm(e); self.last_cmd = now

    def loop(self):
        self.tick += 1; now = self.tick * DT
        for e in (self.M, self.S):
            if e['active']: self.stream_climb(e)

        if self.emergency:
            for e in (self.M, self.S): e['active'] = False
            if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                if self.armed(self.M): self.land(self.M)
                if self.armed(self.S): self.land(self.S)
                self.last_cmd = now; print('  NAV_LAND ke yang masih armed...')
            if not self.armed(self.M) and not self.armed(self.S):
                print('\n✓ Keduanya disarmed. Selesai.'); rclpy.shutdown()
            return

        if self.tick % 20 == 0:
            print(f'  [t={now:5.1f}|{self.phase}] '
                  f'M:{"ARM" if self.armed(self.M) else "dis"}/{self.altitude(self.M):.1f}m  '
                  f'S:{"ARM" if self.armed(self.S) else "dis"}/{self.altitude(self.S):.1f}m')

        if self.phase == 'WAIT':
            if self.M['status_rx'] and self.S['status_rx']:
                print('\n★ Kedua drone terdeteksi.'); self._phase('TAKEOFF_MASTER', now)
            elif now > 20.0: print('\n✗ TIMEOUT status.'); rclpy.shutdown()
        elif self.phase == 'TAKEOFF_MASTER':
            self._do_takeoff(self.M, now, 'STAGGER')
        elif self.phase == 'STAGGER':
            if (now - self.phase_t0) >= STAGGER_S: self._phase('TAKEOFF_SLAVE', now)
        elif self.phase == 'TAKEOFF_SLAVE':
            self._do_takeoff(self.S, now, 'HOVER')
        elif self.phase == 'HOVER':
            if (now - self.phase_t0) >= HOVER_S:
                print(f'\n★ Hover {HOVER_S:.0f}s selesai. LAND BARENG.'); self._phase('LAND_BOTH', now)
        elif self.phase == 'LAND_BOTH':
            # NAV_LAND kedua drone (sekali, rate-limit); stop stream saat AUTO_LAND.
            if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                if self.armed(self.M) and not self.landing(self.M): self.land(self.M)
                if self.armed(self.S) and not self.landing(self.S): self.land(self.S)
                self.last_cmd = now
            for e in (self.M, self.S):
                if self.landing(e): e['active'] = False
            if (not self.armed(self.M) and not self.armed(self.S)) or (now - self.phase_t0) > LAND_TIMEOUT_S:
                print('\n★ Kedua drone landed/disarmed.'); self._phase('DONE', now)
        elif self.phase == 'DONE':
            print('\n' + '=' * 68); print('✓ TAKEOFF-HOVER-LAND NS v2 SELESAI.'); print('=' * 68)
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 68)
    print('PRE-FLIGHT — SWARM TAKEOFF NS v2')
    print('=' * 68)
    print('  [ ] ⚠️ PROPELLER TERPASANG, area lapang, RC siap')
    print('  [ ] GPS lock bagus, battery cukup')
    print(f'  [ ] Alt M={MASTER_ALT:.1f} S={SLAVE_ALT:.1f}m; /px4_2 & /px4_3 tampil')
    print('=' * 68)
    if input('\nKetik "start" untuk mulai: ').strip().lower() != 'start':
        print('Dibatalkan.'); return
    rclpy.init(args=args)
    node = SwarmTakeoffNSv2()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
