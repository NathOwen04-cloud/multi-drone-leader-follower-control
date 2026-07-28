"""
swarm_takeoff_auto_v1.py
========================
Tahap 2 — Coordinated TAKEOFF - HOVER - LAND memakai MODE AUTO (bukan offboard).
Satu script kontrol KEDUA drone. Master TIDAK manual.

KENAPA AUTO (ringkas konsep):
-----------------------------
- OFFBOARD: setpoint disuplai terus-menerus dari luar (laptop). Berhenti
  nyuplai -> failsafe. Timing kita yang menentukan gerak drone.
- AUTO_LOITER: navigator PX4 sendiri yang MENAHAN altitude/posisi. Tidak
  perlu stream apa pun. Kita hanya kirim PERINTAH DISKRET untuk pindah state.
- Alur mode: (arm) -> AUTO_TAKEOFF (naik) -> otomatis AUTO_LOITER (hold) ->
  AUTO_LAND (turun) -> disarm.
- Karena tidak ada setpoint stream yang di-share, masalah "satu topik untuk
  dua drone" hilang. Semua lewat VehicleCommand + target_system (terbukti
  jalan sejak arming). Dan kita bisa TAHU takeoff selesai dari transisi
  nav_state -> AUTO_LOITER (vehicle_status punya system_id -> bisa dibaca
  per-drone walau tanpa namespace).

PARAMETER YANG MENENTUKAN (set di QGC per Pixhawk, BUKAN di script):
--------------------------------------------------------------------
- MIS_TAKEOFF_ALT : tinggi takeoff (m, relatif ke titik takeoff). Script ini
  TIDAK mengirim altitude via param7 (menghindari bug overshoot konflik
  param7 vs MIS_TAKEOFF_ALT). Set MIS_TAKEOFF_ALT = tinggi hover yang kamu mau
  (mis. 5.0) di KEDUA drone. Untuk offset, beda-kan nilainya per drone.
- MPC_TKO_SPEED   : kecepatan naik saat takeoff (m/s). Kalau slave naik lambat,
  cek/naikkan ini di slave.
- COM_DISARM_LAND : auto-disarm setelah mendarat (detik). Default ON. Deteksi
  "landed" script ini mengandalkan ini.
- Mode AUTO WAJIB global position + home ter-set (GPS lock bagus). Kalau GPS
  jelek, NAV_TAKEOFF bisa DITOLAK ("takeoff denied").

SAFETY:
-------
PROPELLER TERPASANG (test terbang). Area lapang. RC siap ambil alih/kill.
Ctrl+C = NAV_LAND kedua drone SEKALI (bukan disarm, bukan spam).
"""

import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)
from px4_msgs.msg import VehicleCommand, VehicleStatus, VehicleCommandAck


# =============================================================================
# KONFIGURASI
# =============================================================================
MASTER_SYSTEM_ID = 2
SLAVE_SYSTEM_ID  = 3

HOVER_DURATION_S = 10.0    # lama hover di AUTO_LOITER setelah KEDUA drone hold
STAGGER_DELAY_S  = 3.0     # jeda master-slave
TAKEOFF_TIMEOUT_S = 30.0   # batas tunggu tiap drone capai LOITER
LAND_TIMEOUT_S    = 30.0   # batas tunggu tiap drone disarm setelah NAV_LAND

DT = 0.1
CMD_RETRY_INTERVAL_S = 1.0   # tidak spam: kirim ulang command tiap 1s bila perlu

# --- Enum PX4 nav_state (vehicle_status.nav_state) ---
NAV_AUTO_LOITER  = 4
NAV_OFFBOARD     = 14
NAV_AUTO_TAKEOFF = 17
NAV_AUTO_LAND    = 18
ARMING_ARMED     = 2


class SwarmTakeoffAuto(Node):
    def __init__(self):
        super().__init__('swarm_takeoff_auto')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        self.pub_cmd = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self.cb_status, qos)
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.cb_ack, qos)

        # State per drone: (arming_state, nav_state, received?)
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
        print('SWARM TAKEOFF — MODE AUTO (NAV_TAKEOFF -> LOITER -> NAV_LAND)')
        print('=' * 70)
        print(f'  Master sysid={MASTER_SYSTEM_ID}, Slave sysid={SLAVE_SYSTEM_ID}')
        print('  Altitude   : dari param MIS_TAKEOFF_ALT tiap Pixhawk (QGC)')
        print(f'  Hover      : {HOVER_DURATION_S:.0f}s | Stagger: {STAGGER_DELAY_S:.0f}s')
        print('  Ctrl+C     : NAV_LAND kedua drone (sekali, bukan spam)')
        print('=' * 70 + '\n')

    # ---------------- Callbacks ----------------
    def cb_status(self, msg):
        d = self.M if msg.system_id == MASTER_SYSTEM_ID else \
            (self.S if msg.system_id == SLAVE_SYSTEM_ID else None)
        if d is not None:
            d['arm'] = msg.arming_state
            d['nav'] = msg.nav_state
            d['rx'] = True

    def cb_ack(self, msg):
        r = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 3: 'UNSUPPORTED',
             4: 'FAILED', 5: 'IN_PROGRESS'}.get(msg.result, msg.result)
        c = {176: 'DO_SET_MODE', 400: 'ARM', 22: 'NAV_TAKEOFF',
             21: 'NAV_LAND'}.get(msg.command, f'CMD_{msg.command}')
        self.get_logger().info(f'[ACK] {c} -> {r}')

    def _emergency(self, *_):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — NAV_LAND MASTER & SLAVE (sekali) !!')
            print('   (kill total via RC)\n')

    # ---------------- Command helpers ----------------
    def _cmd(self, sysid, command, p1=0.0, p2=0.0, p4=float('nan'),
             p5=float('nan'), p6=float('nan'), p7=float('nan')):
        m = VehicleCommand()
        m.command = command
        m.param1, m.param2 = p1, p2
        m.param4, m.param5, m.param6, m.param7 = p4, p5, p6, p7
        m.target_system = sysid
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        m.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.pub_cmd.publish(m)

    def arm(self, sysid):
        self._cmd(sysid, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=1.0)

    def takeoff(self, sysid):
        # param7=NaN -> PX4 pakai MIS_TAKEOFF_ALT (hindari konflik param7).
        self._cmd(sysid, VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF, p7=float('nan'))

    def land(self, sysid):
        self._cmd(sysid, VehicleCommand.VEHICLE_CMD_NAV_LAND)

    # ---------------- Status helpers ----------------
    @staticmethod
    def armed(d):
        return d['arm'] == ARMING_ARMED

    @staticmethod
    def loiter(d):
        return d['nav'] == NAV_AUTO_LOITER

    @staticmethod
    def landing(d):
        return d['nav'] == NAV_AUTO_LAND

    @staticmethod
    def taking_off(d):
        return d['nav'] == NAV_AUTO_TAKEOFF

    def _phase(self, name, now):
        self.phase, self.phase_t0 = name, now
        print(f'\n=== FASE: {name} (t={now:.1f}s) ===')

    # ---------------- Takeoff / Land sub-logic ----------------
    def _do_takeoff(self, d, sysid, tag, now, next_phase):
        """ARM lalu NAV_TAKEOFF; selesai saat nav_state == AUTO_LOITER."""
        if self.loiter(d):
            print(f'\n★ {tag} sudah HOLD di altitude (AUTO_LOITER).')
            self._phase(next_phase, now)
            return
        if (now - self.last_cmd_time) >= CMD_RETRY_INTERVAL_S:
            # Urutan: ARM dulu, baru NAV_TAKEOFF (pola MAVSDK arm() lalu takeoff()).
            if not self.armed(d):
                print(f'  >>> [{tag}] ARM...')
                self.arm(sysid)
                self.last_cmd_time = now
            elif not (self.taking_off(d) or self.loiter(d)):
                print(f'  >>> [{tag}] NAV_TAKEOFF (naik ke MIS_TAKEOFF_ALT)...')
                self.takeoff(sysid)
                self.last_cmd_time = now
        if (now - self.phase_t0) > TAKEOFF_TIMEOUT_S:
            print(f'\n✗ TIMEOUT takeoff {tag}. Cek GPS/home/param. Abort -> land.')
            self.emergency = True

    def _do_land(self, d, sysid, tag, now, next_phase):
        """NAV_LAND (tidak spam), lanjut saat disarm atau timeout."""
        if not self.armed(d):
            print(f'\n★ {tag} landed & disarmed.')
            self._phase(next_phase, now)
            return
        # Kirim NAV_LAND hanya jika belum AUTO_LAND, dan rate-limit.
        if (not self.landing(d)) and (now - self.last_cmd_time) >= CMD_RETRY_INTERVAL_S:
            print(f'  >>> [{tag}] NAV_LAND...')
            self.land(sysid)
            self.last_cmd_time = now
        if (now - self.phase_t0) > LAND_TIMEOUT_S:
            print(f'\n⚠ {tag} belum disarm setelah {LAND_TIMEOUT_S:.0f}s '
                  '(cek COM_DISARM_LAND / land detector). Lanjut.')
            self._phase(next_phase, now)

    # ---------------- Main loop ----------------
    def cmdloop(self):
        self.tick += 1
        now = self.tick * DT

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
            def tag(d):
                return {NAV_AUTO_TAKEOFF: 'TKOFF', NAV_AUTO_LOITER: 'LOITER',
                        NAV_AUTO_LAND: 'LAND', NAV_OFFBOARD: 'OFFB'}.get(
                            d['nav'], f"n{d['nav']}")
            print(f'  [t={now:5.1f}|{self.phase}] '
                  f'M:{"ARM" if self.armed(self.M) else "dis"}/{tag(self.M)}  '
                  f'S:{"ARM" if self.armed(self.S) else "dis"}/{tag(self.S)}')

        if self.phase == 'WAIT_CONNECTION':
            if self.M['rx'] and self.S['rx']:
                print('\n★ Kedua drone terdeteksi.')
                self._phase('TAKEOFF_MASTER', now)
            elif now > 20.0:
                print('\n✗ TIMEOUT: status tidak lengkap.')
                rclpy.shutdown()

        elif self.phase == 'TAKEOFF_MASTER':
            self._do_takeoff(self.M, MASTER_SYSTEM_ID, 'Master', now,
                             'STAGGER_TO_SLAVE')

        elif self.phase == 'STAGGER_TO_SLAVE':
            if (now - self.phase_t0) >= STAGGER_DELAY_S:
                self._phase('TAKEOFF_SLAVE', now)

        elif self.phase == 'TAKEOFF_SLAVE':
            self._do_takeoff(self.S, SLAVE_SYSTEM_ID, 'Slave', now, 'HOVER')

        elif self.phase == 'HOVER':
            if (now - self.phase_t0) >= HOVER_DURATION_S:
                print(f'\n★ Hover {HOVER_DURATION_S:.0f}s selesai. Mulai landing.')
                self._phase('LAND_SLAVE', now)

        elif self.phase == 'LAND_SLAVE':
            self._do_land(self.S, SLAVE_SYSTEM_ID, 'Slave', now,
                          'STAGGER_TO_MASTER_LAND')

        elif self.phase == 'STAGGER_TO_MASTER_LAND':
            if (now - self.phase_t0) >= STAGGER_DELAY_S:
                self._phase('LAND_MASTER', now)

        elif self.phase == 'LAND_MASTER':
            self._do_land(self.M, MASTER_SYSTEM_ID, 'Master', now, 'DONE')

        elif self.phase == 'DONE':
            print('\n' + '=' * 70)
            print('✓ TAKEOFF-HOVER-LAND (AUTO) SELESAI.')
            print('=' * 70)
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 70)
    print('PRE-FLIGHT — SWARM TAKEOFF AUTO')
    print('=' * 70)
    print('  [ ] PROPELLER TERPASANG')
    print('  [ ] GPS LOCK BAGUS + HOME ter-set di KEDUA drone (WAJIB utk AUTO)')
    print('  [ ] MIS_TAKEOFF_ALT sudah di-set (mis. 5.0) di kedua Pixhawk')
    print('  [ ] RC siap ambil alih / kill')
    print('  [ ] Bridge uxrce connected + env Cyclone DDS ter-export')
    print('=' * 70)
    if input('\nKetik "start" untuk mulai: ').strip().lower() != 'start':
        print('Dibatalkan.')
        return
    rclpy.init(args=args)
    node = SwarmTakeoffAuto()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
