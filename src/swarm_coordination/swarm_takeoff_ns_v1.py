"""
swarm_takeoff_ns_v1.py
======================
Tahap 2 (ulang) — TAKEOFF - HOVER - LAND, versi NAMESPACE (/px4_2 & /px4_3),
mode OFFBOARD. Pengganti swarm_takeoff_offboard_v2 / auto yang pakai /fmu polos.

KEUNGGULAN BERKAT NAMESPACE (mengatasi bug uji terbang pertama):
---------------------------------------------------------------
1. FEEDBACK ALTITUDE PER-DRONE: kita baca /px4_X/fmu/out/vehicle_local_position
   -> tahu PERSIS kapan tiap drone capai altitude (bukan timer open-loop).
   Ini membunuh Bug A (dulu slave di-land saat masih naik).
2. SETPOINT PER-DRONE: tiap drone punya /px4_X/fmu/in/trajectory_setpoint
   sendiri. Jadi saat landing bisa distagger BERSIH: stop stream ke slave
   (yang mendarat) sambil master tetap di-stream (hover). Tidak ada lagi
   konflik "satu topik untuk dua drone".
3. NAV_LAND dikirim SEKALI (rate-limit), bukan spam -> land detector settle.

Altitude master & slave bisa SAMA atau OFFSET (ubah MASTER_ALT / SLAVE_ALT).
Setpoint anti-drift: pos=[nan,nan,-ALT], vel=[0,0,nan] (naik lurus, tahan XY).

SAFETY: ⚠️ PROPELLER TERPASANG (test terbang). RC siap ambil alih/kill.
        Ctrl+C = NAV_LAND kedua drone (sekali, bukan disarm).
"""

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
MASTER_ALT = 3.0     # m (tinggi hover master). Untuk offset, beda-kan dari slave.
SLAVE_ALT  = 3.0     # m (tinggi hover slave).
ALT_TOL    = 0.4     # dianggap "sampai" bila altitude >= target - TOL

HOVER_S        = 10.0
STAGGER_S      = 3.0
WARMUP_S       = 2.0    # stream offboard sebelum engage
CLIMB_MAX_S    = 15.0   # fallback: lanjut walau altitude tak terkonfirmasi
LAND_TIMEOUT_S = 30.0

DT = 0.1
CMD_RETRY_INTERVAL_S = 1.0

ARMING_ARMED  = 2
NAV_OFFBOARD  = 14
NAV_AUTO_LAND = 18

MASTER = ('px4_2', 2, 'MASTER', MASTER_ALT)
SLAVE  = ('px4_3', 3, 'SLAVE',  SLAVE_ALT)


class SwarmTakeoffNS(Node):
    def __init__(self):
        super().__init__('swarm_takeoff_ns')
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
            self.create_subscription(
                VehicleStatus, f'/{ns}/fmu/out/vehicle_status_v1',
                lambda m, e=e: self._status(m, e), qos)
            self.create_subscription(
                VehicleLocalPosition, f'/{ns}/fmu/out/vehicle_local_position',
                lambda m, e=e: self._lpos(m, e), qos)
            self.create_subscription(
                VehicleCommandAck, f'/{ns}/fmu/out/vehicle_command_ack',
                lambda m, e=e: self._ack(m, e), qos)
            self.drones[role] = e
        self.M, self.S = self.drones['MASTER'], self.drones['SLAVE']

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
        print('SWARM TAKEOFF — NAMESPACE (/px4_2 & /px4_3), OFFBOARD + feedback alt')
        print('=' * 68)
        print(f'  Master alt={MASTER_ALT:.1f}m  Slave alt={SLAVE_ALT:.1f}m  '
              f'Hover {HOVER_S:.0f}s  Stagger {STAGGER_S:.0f}s')
        print('  Ctrl+C = NAV_LAND kedua drone (sekali)')
        print('=' * 68 + '\n')

    # -------- callbacks --------
    def _status(self, m, e):
        e['arm'], e['nav'], e['status_rx'] = m.arming_state, m.nav_state, True

    def _lpos(self, m, e):
        e['z'] = m.z
        e['z_valid'] = bool(m.z_valid)

    def _ack(self, m, e):
        r = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 3: 'UNSUPPORTED',
             4: 'FAILED', 5: 'IN_PROGRESS'}.get(m.result, m.result)
        c = {176: 'DO_SET_MODE', 400: 'ARM', 21: 'NAV_LAND'}.get(m.command, m.command)
        self.get_logger().info(f"[{e['role']} ACK] {c} -> {r}")

    def _emergency(self, *_):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — NAV_LAND MASTER & SLAVE (sekali) !!\n')

    # -------- helpers --------
    def _us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def stream_climb(self, e):
        hb = OffboardControlMode()
        hb.position = True
        hb.velocity = True
        hb.timestamp = self._us()
        e['pub_off'].publish(hb)
        sp = TrajectorySetpoint()
        sp.position = [float('nan'), float('nan'), -float(e['alt'])]
        sp.velocity = [0.0, 0.0, float('nan')]
        sp.acceleration = [float('nan')] * 3
        sp.jerk = [float('nan')] * 3
        sp.yaw = float('nan')
        sp.yawspeed = float('nan')
        sp.timestamp = self._us()
        e['pub_sp'].publish(sp)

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
        self.cmd(e, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, p1=1.0, p2=6.0)

    def arm(self, e):
        self.cmd(e, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=1.0)

    def land(self, e):
        self.cmd(e, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    @staticmethod
    def armed(e):   return e['arm'] == ARMING_ARMED
    @staticmethod
    def offb(e):    return e['nav'] == NAV_OFFBOARD
    @staticmethod
    def landing(e): return e['nav'] == NAV_AUTO_LAND

    def altitude(self, e):
        return -e['z']            # NED: z negatif = tinggi

    def reached(self, e):
        return e['z_valid'] and self.altitude(e) >= (e['alt'] - ALT_TOL)

    def _phase(self, name, now):
        self.phase, self.phase_t0 = name, now
        print(f'\n=== FASE: {name} (t={now:.1f}s) ===')

    def _do_takeoff(self, e, now, nxt):
        """Aktifkan stream, engage offboard+arm, selesai saat altitude tercapai."""
        if not e['active']:
            e['active'] = True
            e['active_t0'] = now
        warm = (now - e['active_t0']) >= WARMUP_S
        if self.reached(e) or (now - self.phase_t0) > CLIMB_MAX_S:
            tag = 'altitude OK' if self.reached(e) else 'TIMEOUT climb (lanjut)'
            print(f"\n★ {e['role']} {tag} (alt={self.altitude(e):.1f}m).")
            self._phase(nxt, now)
            return
        if warm and (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
            if not self.offb(e):
                print(f"  >>> [{e['role']}] DO_SET_MODE Offboard..."); self.set_offboard(e); self.last_cmd = now
            elif not self.armed(e):
                print(f"  >>> [{e['role']}] ARM (naik)..."); self.arm(e); self.last_cmd = now

    def _do_land(self, e, now, nxt):
        """NAV_LAND sekali; stop stream saat sudah AUTO_LAND; lanjut saat disarm/timeout."""
        if not self.armed(e):
            print(f"\n★ {e['role']} landed & disarmed."); self._phase(nxt, now)
            return
        if self.landing(e):
            e['active'] = False          # sudah AUTO_LAND -> hentikan stream offboard
        elif (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
            print(f"  >>> [{e['role']}] NAV_LAND..."); self.land(e); self.last_cmd = now
        if (now - self.phase_t0) > LAND_TIMEOUT_S:
            print(f"\n⚠ {e['role']} belum disarm {LAND_TIMEOUT_S:.0f}s "
                  "(cek COM_DISARM_LAND). Lanjut."); e['active'] = False; self._phase(nxt, now)

    # -------- main loop --------
    def loop(self):
        self.tick += 1
        now = self.tick * DT

        # Stream climb HANYA ke drone yang aktif (tiap drone topik sendiri)
        for e in (self.M, self.S):
            if e['active']:
                self.stream_climb(e)

        if self.emergency:
            for e in (self.M, self.S):
                e['active'] = False
            if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                if self.armed(self.M): self.land(self.M)
                if self.armed(self.S): self.land(self.S)
                self.last_cmd = now
                print('  NAV_LAND ke yang masih armed...')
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
            elif now > 20.0:
                print('\n✗ TIMEOUT status.'); rclpy.shutdown()

        elif self.phase == 'TAKEOFF_MASTER':
            self._do_takeoff(self.M, now, 'STAGGER_TO_SLAVE')

        elif self.phase == 'STAGGER_TO_SLAVE':
            if (now - self.phase_t0) >= STAGGER_S:
                self._phase('TAKEOFF_SLAVE', now)

        elif self.phase == 'TAKEOFF_SLAVE':
            self._do_takeoff(self.S, now, 'HOVER')

        elif self.phase == 'HOVER':
            if (now - self.phase_t0) >= HOVER_S:
                print(f'\n★ Hover {HOVER_S:.0f}s selesai. Landing.')
                self._phase('LAND_SLAVE', now)

        elif self.phase == 'LAND_SLAVE':
            self._do_land(self.S, now, 'STAGGER_TO_MASTER_LAND')

        elif self.phase == 'STAGGER_TO_MASTER_LAND':
            if (now - self.phase_t0) >= STAGGER_S:
                self._phase('LAND_MASTER', now)

        elif self.phase == 'LAND_MASTER':
            self._do_land(self.M, now, 'DONE')

        elif self.phase == 'DONE':
            print('\n' + '=' * 68)
            print('✓ TAKEOFF-HOVER-LAND (NS) SELESAI.')
            print('=' * 68)
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 68)
    print('PRE-FLIGHT — SWARM TAKEOFF NAMESPACE (Tahap 2)')
    print('=' * 68)
    print('  [ ] ⚠️ PROPELLER TERPASANG (test terbang)')
    print('  [ ] Area lapang, RC siap ambil alih/kill')
    print('  [ ] GPS lock bagus (EKF ok), battery cukup')
    print(f'  [ ] Altitude M={MASTER_ALT:.1f}m S={SLAVE_ALT:.1f}m — sesuai rencana?')
    print('  [ ] ros2 topic list menampilkan /px4_2/ dan /px4_3/')
    print('=' * 68)
    if input('\nKetik "start" untuk mulai: ').strip().lower() != 'start':
        print('Dibatalkan.'); return
    rclpy.init(args=args)
    node = SwarmTakeoffNS()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
