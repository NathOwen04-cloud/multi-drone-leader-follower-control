import rclpy
from rclpy.node import Node
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition)
import math
from enum import Enum, auto
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


class FlightState(Enum):
    INIT             = auto()
    TAKEOFF_UP       = auto()    # naik lurus ke (0, 0, altitude)
    HOVER_AT_ORIGIN  = auto()    # diam di origin altitude, kasih waktu slave catch up
    MOVING           = auto()    # bergerak antar waypoint (PELAN)
    HOVERING         = auto()    # stabilisasi di waypoint sebelum lanjut (LAMA untuk swarm)
    LANDING          = auto()
    DONE             = auto()


class SquareTrajectoryNode(Node):
    POS_XY_THRESHOLD = 0.08
    POS_Z_THRESHOLD  = 0.15
    VEL_THRESHOLD    = 0.05

    # Tuning untuk swarm safety
    HOVER_AT_ORIGIN_TICKS = 100   # 10 detik @ 10Hz — slave naik ke formasi
    HOVER_TICKS_CORNER    = 40    # 4 detik di setiap corner — slave catch up sebelum belok
    HOVER_TICKS_FINAL     = 20    # 2 detik di WP terakhir sebelum landing
    MAX_VEL               = 4   # m/s — pelan supaya slave tidak ketinggalan
    BRAKE_RADIUS          = 2.0   # m — mulai decelerate lebih awal sebelum corner

    FIXED_YAW = 0.0

    def __init__(self):
        super().__init__('square_trajectory_node')

        # Publisher
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/px4_1/fmu/in/offboard_control_mode', 10)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/px4_1/fmu/in/trajectory_setpoint', 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/px4_1/fmu/in/vehicle_command', 10)

        # QoS
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.create_subscription(
            VehicleLocalPosition,
            '/px4_1/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            qos
        )

        # State
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.vel_x = 0.0
        self.vel_y = 0.0
        self.vel_z = 0.0

        # Counters — semua diinisialisasi
        self.init_counter         = 0
        self.hover_counter        = 0
        self.origin_hover_counter = 0

        self.state    = FlightState.INIT
        self.wp_index = 0

        # =====================================================================
        # Waypoints (X, Y, Z) — NED Frame
        # WP0 = origin = entry takeoff (TIDAK termasuk dalam square corners)
        # WP1-WP4 = empat corner square
        # WP5 = kembali ke origin sebelum landing
        # =====================================================================
        self.waypoints = [
            (0.0, 0.0, -5.0),   # WP0: posisi setelah takeoff (origin altitude)
            (50.0, 0.0, -5.0),   # WP1: maju  +X (utara)
            (50.0, 50.0, -5.0),   # WP2: kanan +Y (timur)
            (0.0, 50.0, -5.0),   # WP3: mundur -X (selatan)
            (0.0, 0.0, -5.0),   # WP4: kiri  -Y (barat) = kembali ke origin
        ]

        self.get_logger().info('=' * 55)
        self.get_logger().info('SQUARE TRAJECTORY — Swarm-Safe Version')
        self.get_logger().info(f'  Size            : 5m × 5m')
        self.get_logger().info(f'  Altitude        : 3 m')
        self.get_logger().info(f'  Max velocity    : {self.MAX_VEL} m/s')
        self.get_logger().info(f'  Brake radius    : {self.BRAKE_RADIUS} m')
        self.get_logger().info(f'  Hover at origin : {self.HOVER_AT_ORIGIN_TICKS * 0.1:.1f} s')
        self.get_logger().info(f'  Hover at corner : {self.HOVER_TICKS_CORNER * 0.1:.1f} s')
        self.get_logger().info(f'  Yaw             : FIXED {math.degrees(self.FIXED_YAW):.0f}°')
        self.get_logger().info(f'  Waypoints       : {len(self.waypoints)}')
        self.get_logger().info('=' * 55)

        self.timer = self.create_timer(0.1, self.timer_callback)

        # Foxglove publishers
        self.pose_pub        = self.create_publisher(PoseStamped, '/drone/pose_3d', 10)
        self.path_pub        = self.create_publisher(Path, '/drone/trajectory_path', 10)
        self.path_msg        = Path()
        self.target_path_pub = self.create_publisher(Path, '/drone/target_path', 10)
        self.target_path_msg = Path()

    # =========================================================================
    # Position callback
    # =========================================================================
    def position_callback(self, msg):
        self.pos_x = msg.x
        self.pos_y = msg.y
        self.pos_z = msg.z
        self.vel_x = msg.vx
        self.vel_y = msg.vy
        self.vel_z = msg.vz

        pose_msg = PoseStamped()
        pose_msg.header.stamp    = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.position.x = float(self.pos_x)
        pose_msg.pose.position.y = float(self.pos_y)
        pose_msg.pose.position.z = float(-self.pos_z)
        self.pose_pub.publish(pose_msg)

        self.path_msg.header = pose_msg.header
        self.path_msg.poses.append(pose_msg)
        if len(self.path_msg.poses) > 50000:
            self.path_msg.poses.pop(0)
        self.path_pub.publish(self.path_msg)

    # =========================================================================
    # PX4 commands
    # =========================================================================
    def arm(self):
        self._send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('>>> ARM')

    def disarm(self):
        self._send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
        self.get_logger().info('>>> DISARM')

    def engage_offboard(self):
        self._send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('>>> OFFBOARD MODE')

    def land(self):
        self._send_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info('>>> LAND')

    def _send_cmd(self, command, **params):
        msg = VehicleCommand()
        msg.command          = command
        msg.param1           = params.get('param1', 0.0)
        msg.param2           = params.get('param2', 0.0)
        msg.target_system    = 1
        msg.target_component = 1
        msg.source_system    = 1
        msg.source_component = 1
        msg.from_external    = True
        msg.timestamp        = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)

    def _pub_offboard_ctrl(self):
        msg = OffboardControlMode()
        msg.position  = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

    # =========================================================================
    # Setpoint helpers
    # =========================================================================
    def _pub_setpoint(self, x, y, z):
        """
        Selalu pakai FIXED_YAW. Feedforward velocity dengan brake zone yang
        lebih lebar supaya master decelerate dini sebelum corner — slave
        punya waktu untuk catch up tanpa overshoot ke jalur master.
        """
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw      = self.FIXED_YAW

        dist = self._dist_xy(x, y)

        if dist > self.BRAKE_RADIUS:
            scale = self.MAX_VEL / dist
            msg.velocity = [
                (x - self.pos_x) * scale,
                (y - self.pos_y) * scale,
                (z - self.pos_z) * 0.5
            ]
        else:
            # Brake zone: ramp velocity ke nol secara proporsional
            # Memberi deceleration yang mulus, tidak hard-stop
            brake_scale = (dist / self.BRAKE_RADIUS) * self.MAX_VEL
            if dist > 0.01:
                msg.velocity = [
                    (x - self.pos_x) / dist * brake_scale,
                    (y - self.pos_y) / dist * brake_scale,
                    0.0
                ]
            else:
                msg.velocity = [0.0, 0.0, 0.0]

        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)
        self._record_target_path(x, y, z)

    def _record_target_path(self, tx, ty, tz):
        target_pose = PoseStamped()
        target_pose.header.stamp    = self.get_clock().now().to_msg()
        target_pose.header.frame_id = 'map'
        target_pose.pose.position.x = float(tx)
        target_pose.pose.position.y = float(ty)
        target_pose.pose.position.z = float(-tz)

        self.target_path_msg.header = target_pose.header
        self.target_path_msg.poses.append(target_pose)
        if len(self.target_path_msg.poses) > 50000:
            self.target_path_msg.poses.pop(0)
        self.target_path_pub.publish(self.target_path_msg)

    # =========================================================================
    # Helpers
    # =========================================================================
    def _dist_xy(self, tx, ty):
        return math.sqrt((self.pos_x - tx)**2 + (self.pos_y - ty)**2)

    def _reached_waypoint(self, tx, ty, tz):
        dxy = self._dist_xy(tx, ty)
        dz  = abs(self.pos_z - tz)
        vxy = math.sqrt(self.vel_x**2 + self.vel_y**2)
        return (dxy < self.POS_XY_THRESHOLD and
                dz  < self.POS_Z_THRESHOLD  and
                vxy < self.VEL_THRESHOLD)

    def _is_final_waypoint(self):
        """WP terakhir = return ke origin sebelum landing."""
        return self.wp_index == len(self.waypoints) - 1

    def _hover_ticks_for_current_wp(self):
        """
        Corner waypoints (WP1-WP3) butuh hover lama supaya slave catch up.
        WP final pakai hover normal.
        """
        if self._is_final_waypoint():
            return self.HOVER_TICKS_FINAL
        return self.HOVER_TICKS_CORNER

    # =========================================================================
    # State Machine — Swarm-safe square
    #
    #  INIT → TAKEOFF_UP → HOVER_AT_ORIGIN → MOVING → HOVERING → MOVING → ...
    #       → LANDING → DONE
    # =========================================================================
    def timer_callback(self):
        if self.state == FlightState.DONE:
            return

        self._pub_offboard_ctrl()

        # -----------------------------------------------------------------
        # INIT
        # -----------------------------------------------------------------
        if self.state == FlightState.INIT:
            tx, ty, tz = self.waypoints[0]
            self._pub_setpoint(tx, ty, tz)
            self.init_counter += 1

            if self.init_counter == 10:
                self.engage_offboard()
                self.arm()
            if self.init_counter >= 15:
                self.get_logger().info(
                    f'=== TAKEOFF_UP: naik ke {abs(self.waypoints[0][2])}m ==='
                )
                self.state = FlightState.TAKEOFF_UP

        # -----------------------------------------------------------------
        # TAKEOFF_UP — naik vertikal ke WP0 (origin altitude)
        # -----------------------------------------------------------------
        elif self.state == FlightState.TAKEOFF_UP:
            tx, ty, tz = self.waypoints[0]
            self._pub_setpoint(tx, ty, tz)

            if self._reached_waypoint(tx, ty, tz):
                self.hover_counter += 1
                if self.hover_counter >= 20:  # 2 detik stabilisasi awal
                    self.get_logger().info(
                        f'=== Altitude tercapai. HOVER_AT_ORIGIN '
                        f'({self.HOVER_AT_ORIGIN_TICKS * 0.1:.1f}s) ==='
                    )
                    self.hover_counter        = 0
                    self.origin_hover_counter = 0
                    self.state = FlightState.HOVER_AT_ORIGIN
            else:
                self.hover_counter = 0
                self.get_logger().info(
                    f'[TAKEOFF_UP] dZ={abs(self.pos_z - tz):.3f}m',
                    throttle_duration_sec=1.0
                )

        # -----------------------------------------------------------------
        # HOVER_AT_ORIGIN — KRITIS untuk swarm
        # -----------------------------------------------------------------
        elif self.state == FlightState.HOVER_AT_ORIGIN:
            tx, ty, tz = self.waypoints[0]
            self._pub_setpoint(tx, ty, tz)
            self.origin_hover_counter += 1

            self.get_logger().info(
                f'[HOVER_AT_ORIGIN] {self.origin_hover_counter * 0.1:.1f}s '
                f'/ {self.HOVER_AT_ORIGIN_TICKS * 0.1:.1f}s '
                f'— menunggu slave catch up',
                throttle_duration_sec=1.0
            )

            if self.origin_hover_counter >= self.HOVER_AT_ORIGIN_TICKS:
                # Mulai bergerak ke WP1 (corner pertama square)
                self.wp_index = 1
                self.get_logger().info(
                    f'=== Slave seharusnya sudah siap. MOVING ke WP{self.wp_index} '
                    f'→ {self.waypoints[self.wp_index]} ==='
                )
                self.state = FlightState.MOVING

        # -----------------------------------------------------------------
        # MOVING — bergerak PELAN ke waypoint dengan yaw tetap
        # -----------------------------------------------------------------
        elif self.state == FlightState.MOVING:
            tx, ty, tz = self.waypoints[self.wp_index]
            self._pub_setpoint(tx, ty, tz)

            dxy = self._dist_xy(tx, ty)
            vxy = math.sqrt(self.vel_x**2 + self.vel_y**2)
            self.get_logger().info(
                f'[MOVING → WP{self.wp_index}] '
                f'dXY={dxy:.3f}m  vXY={vxy:.3f}m/s',
                throttle_duration_sec=1.0
            )

            if self._reached_waypoint(tx, ty, tz):
                hover_target = self._hover_ticks_for_current_wp()
                self.get_logger().info(
                    f'>>> WP{self.wp_index} TERCAPAI '
                    f'(dXY={dxy:.3f}m, vXY={vxy:.3f}m/s). '
                    f'HOVERING {hover_target * 0.1:.1f}s untuk swarm catch up...'
                )
                self.hover_counter = 0
                self.state = FlightState.HOVERING

        # -----------------------------------------------------------------
        # HOVERING — tahan posisi di corner, kasih slave waktu catch up
        # Durasi tergantung apakah ini corner atau WP final
        # -----------------------------------------------------------------
        elif self.state == FlightState.HOVERING:
            tx, ty, tz = self.waypoints[self.wp_index]
            self._pub_setpoint(tx, ty, tz)
            self.hover_counter += 1

            hover_target = self._hover_ticks_for_current_wp()

            self.get_logger().info(
                f'[HOVERING @ WP{self.wp_index}] '
                f'{self.hover_counter * 0.1:.1f}s / {hover_target * 0.1:.1f}s',
                throttle_duration_sec=1.0
            )

            if self.hover_counter >= hover_target:
                self.wp_index += 1
                if self.wp_index < len(self.waypoints):
                    self.get_logger().info(
                        f'=== MOVING ke WP{self.wp_index} '
                        f'→ {self.waypoints[self.wp_index]} ==='
                    )
                    self.state = FlightState.MOVING
                else:
                    self.get_logger().info('=== Semua WP selesai → LANDING ===')
                    self.state = FlightState.LANDING

        # -----------------------------------------------------------------
        # LANDING
        # -----------------------------------------------------------------
        elif self.state == FlightState.LANDING:
            self.land()
            if self.pos_z > -0.15:
                self.disarm()
                self.get_logger().info('✓ MISI SELESAI.')
                self.state = FlightState.DONE
                rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = SquareTrajectoryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
