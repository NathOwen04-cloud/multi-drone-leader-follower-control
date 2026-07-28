"""
swarm_arming_ns_v1.py
=====================
Tahap 1 (ulang) — Arming coordination, versi NAMESPACE (/px4_2 & /px4_3).
Pengganti swarm_arming_v1.1.py yang pakai /fmu/... polos + filter system_id.

KENAPA VERSI BARU:
------------------
Setelah namespace hardware aktif, tiap drone punya topic sendiri:
  master = /px4_2/fmu/...   slave = /px4_3/fmu/...
Jadi TIDAK perlu lagi filter system_id — cukup subscribe/publish ke namespace
masing-masing. Command tetap set target_system (2/3) sebagai pengaman.

POLA A (simetris, master TIDAK manual): satu script arm KEDUA drone,
sequential master -> (3s) -> slave, hold, lalu disarm reverse (slave -> master).

SAFETY: ⚠️ PROPELLER KEDUA DRONE DILEPAS. Ctrl+C = disarm keduanya (aman, di darat).
Setpoint pakai VELOCITY 0 (bukan posisi) supaya motor idle saat armed.
"""

import signal
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                       HistoryPolicy, DurabilityPolicy)
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleStatus, VehicleCommandAck)


DT = 0.1
CMD_RETRY_INTERVAL_S = 0.5
WARMUP_S       = 2.0
STAGGER_S      = 3.0     # jeda arm master -> slave
HOLD_S         = 5.0     # lama tahan armed sebelum disarm

ARMING_ARMED = 2
NAV_OFFBOARD = 14

# (namespace, MAV_SYS_ID, role)
MASTER = ('px4_2', 2, 'MASTER')
SLAVE  = ('px4_3', 3, 'SLAVE')


class SwarmArmingNS(Node):
    def __init__(self):
        super().__init__('swarm_arming_ns')
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        self.drones = {}
        for ns, sysid, role in (MASTER, SLAVE):
            e = {'ns': ns, 'sysid': sysid, 'role': role,
                 'arm': 0, 'nav': 0, 'rx': False}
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
        print('SWARM ARMING — NAMESPACE (/px4_2 & /px4_3) — POLA A')
        print('=' * 68)
        print('  Master=/px4_2 (sysid 2), Slave=/px4_3 (sysid 3)')
        print(f'  Sequential arm, jeda {STAGGER_S:.0f}s, hold {HOLD_S:.0f}s, disarm reverse')
        print('  ⚠️ PROPELLER DILEPAS. Ctrl+C = disarm keduanya.')
        print('=' * 68 + '\n')

    # -------- callbacks --------
    def _status(self, m, e):
        e['arm'], e['nav'], e['rx'] = m.arming_state, m.nav_state, True

    def _ack(self, m, e):
        r = {0: 'ACCEPTED', 1: 'TEMP_REJECTED', 2: 'DENIED', 3: 'UNSUPPORTED',
             4: 'FAILED', 5: 'IN_PROGRESS'}.get(m.result, m.result)
        c = {176: 'DO_SET_MODE', 400: 'ARM_DISARM'}.get(m.command, m.command)
        self.get_logger().info(f"[{e['role']} ACK] {c} -> {r}")

    def _emergency(self, *_):
        if not self.emergency:
            self.emergency = True
            print('\n\n!! EMERGENCY — DISARM MASTER & SLAVE !!\n')

    # -------- helpers --------
    def _us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def stream_idle(self, e):
        hb = OffboardControlMode()
        hb.position = False
        hb.velocity = True
        hb.timestamp = self._us()
        e['pub_off'].publish(hb)
        sp = TrajectorySetpoint()
        sp.position = [float('nan')] * 3
        sp.velocity = [0.0, 0.0, 0.0]      # idle: diam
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

    def disarm(self, e):
        self.cmd(e, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=0.0)

    @staticmethod
    def armed(e):    return e['arm'] == ARMING_ARMED
    @staticmethod
    def offb(e):     return e['nav'] == NAV_OFFBOARD

    def _phase(self, name, now):
        self.phase, self.phase_t0 = name, now
        print(f'\n=== FASE: {name} (t={now:.1f}s) ===')

    def _engage(self, e, now, nxt):
        """Set offboard lalu arm; selesai saat armed+offboard."""
        if (now - self.last_cmd) < CMD_RETRY_INTERVAL_S:
            return
        if not self.offb(e):
            print(f"  >>> [{e['role']}] DO_SET_MODE Offboard...")
            self.set_offboard(e); self.last_cmd = now
        elif not self.armed(e):
            print(f"  >>> [{e['role']}] ARM...")
            self.arm(e); self.last_cmd = now
        else:
            print(f"\n★ {e['role']} armed & offboard.")
            self._phase(nxt, now)

    # -------- main loop --------
    def loop(self):
        self.tick += 1
        now = self.tick * DT
        t_in = now - self.phase_t0

        # Heartbeat idle terus untuk KEDUA drone (syarat offboard tetap aktif)
        self.stream_idle(self.M)
        self.stream_idle(self.S)

        if self.emergency:
            if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                self.disarm(self.M); self.disarm(self.S); self.last_cmd = now
                print('  Disarm ALL...')
            if not self.armed(self.M) and not self.armed(self.S):
                print('\n✓ Keduanya disarmed. Selesai.'); rclpy.shutdown()
            return

        if self.tick % 20 == 0:
            print(f'  [t={now:5.1f}|{self.phase}] '
                  f'M:{"ARM" if self.armed(self.M) else "dis"}/'
                  f'{"OFFB" if self.offb(self.M) else "----"}  '
                  f'S:{"ARM" if self.armed(self.S) else "dis"}/'
                  f'{"OFFB" if self.offb(self.S) else "----"}')

        if self.phase == 'WAIT':
            if self.M['rx'] and self.S['rx']:
                print('\n★ Kedua drone terdeteksi.'); self._phase('WARMUP', now)
            elif now > 20.0:
                print('\n✗ TIMEOUT status. Cek bridge/env Cyclone DDS.'); rclpy.shutdown()

        elif self.phase == 'WARMUP':
            if t_in >= WARMUP_S:
                self._phase('ARM_MASTER', now)

        elif self.phase == 'ARM_MASTER':
            self._engage(self.M, now, 'STAGGER')

        elif self.phase == 'STAGGER':
            if t_in >= STAGGER_S:
                self._phase('ARM_SLAVE', now)

        elif self.phase == 'ARM_SLAVE':
            self._engage(self.S, now, 'HOLD')

        elif self.phase == 'HOLD':
            if t_in >= HOLD_S:
                print(f'\n★ Hold {HOLD_S:.0f}s selesai. Disarm reverse.')
                self._phase('DISARM_SLAVE', now)

        elif self.phase == 'DISARM_SLAVE':
            if self.armed(self.S):
                if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                    print('  >>> [SLAVE] DISARM...'); self.disarm(self.S); self.last_cmd = now
            else:
                print('\n★ Slave disarmed.'); self._phase('DISARM_MASTER', now)

        elif self.phase == 'DISARM_MASTER':
            if self.armed(self.M):
                if (now - self.last_cmd) >= CMD_RETRY_INTERVAL_S:
                    print('  >>> [MASTER] DISARM...'); self.disarm(self.M); self.last_cmd = now
            else:
                print('\n★ Master disarmed.'); self._phase('DONE', now)

        elif self.phase == 'DONE':
            print('\n' + '=' * 68)
            print('✓ ARMING COORDINATION (NS) SELESAI. Keduanya disarmed.')
            print('=' * 68)
            rclpy.shutdown()


def main(args=None):
    print('\n' + '=' * 68)
    print('PRE-FLIGHT — SWARM ARMING NAMESPACE (Tahap 1)')
    print('=' * 68)
    print('  [ ] ⚠️ PROPELLER KEDUA DRONE DILEPAS')
    print('  [ ] Kedua bridge uxrce: Running, connected')
    print('  [ ] Env Cyclone DDS ter-export di terminal ini')
    print('  [ ] ros2 topic list menampilkan /px4_2/ dan /px4_3/')
    print('=' * 68)
    if input('\nKetik "start" untuk mulai: ').strip().lower() != 'start':
        print('Dibatalkan.'); return
    rclpy.init(args=args)
    node = SwarmArmingNS()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
