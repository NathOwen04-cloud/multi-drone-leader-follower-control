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
    INIT     = auto()
    MOVING   = auto()
    HOVERING = auto()   # Stabilisasi di waypoint sebelum lanjut
    LANDING  = auto()
    DONE     = auto()


class SquareTrajectoryNode(Node):
    # -------------------------------------------------------------------------
    # Konstanta — sesuaikan dengan kondisi simulasi
    # -------------------------------------------------------------------------
    POS_XY_THRESHOLD  = 0.08   # meter, threshold XY lebih ketat
    POS_Z_THRESHOLD   = 0.15   # meter, threshold Z lebih longgar
    VEL_THRESHOLD     = 0.05   # m/s, tunggu drone benar-benar diam
    HOVER_TICKS       = 20     # 20 × 0.1s = 2 detik stabilisasi

    # Yaw dikunci ke 0.0 rad = selalu menghadap +X (Utara di NED)
    FIXED_YAW         = 0.0

    def __init__(self):
        super().__init__('square_trajectory_node')

        # --- Publisher ---
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)

        # --- QoS ---
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            qos
        )

        # --- State ---
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.vel_x = 0.0   # kecepatan aktual dari PX4
        self.vel_y = 0.0
        self.vel_z = 0.0
        self.init_counter  = 0
        self.hover_counter = 0
        self.state    = FlightState.INIT
        self.wp_index = 0

        # =====================================================================
        # Waypoints (X, Y, Z) — NED Frame
        # Drone TIDAK perlu berputar sama sekali, moncong selalu hadap +X
        # =====================================================================
        self.waypoints = [
            (0.0, 0.0, -5.0),   # WP0: Takeoff
            (5.0, 0.0, -5.0),   # WP1: Maju  +X
            (5.0, 5.0, -5.0),   # WP2: Kanan +Y
            (0.0, 5.0, -5.0),   # WP3: Mundur -X
            (0.0, 0.0, -5.0),   # WP4: Kiri  -Y
        ]

        self.get_logger().info(
            f'Fixed Heading Mode: yaw selalu {math.degrees(self.FIXED_YAW):.1f}° '
            f'(menghadap +X / Utara)'
        )
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        # Publisher standar ROS 2 untuk visualisasi 3D Foxglove
        self.pose_pub = self.create_publisher(PoseStamped, '/drone/pose_3d', 10)
        
        self.path_pub = self.create_publisher(Path, '/drone/trajectory_path', 10)
        self.path_msg = Path() # Variabel memori penyimpan jejak
        
        # --- TAMBAHAN UNTUK TRAIL SETPOINT (TARGET) ---
        self.target_path_pub = self.create_publisher(Path, '/drone/target_path', 10)
        self.target_path_msg = Path()

    # =========================================================================
    # Callback: baca posisi DAN kecepatan aktual
    # =========================================================================
    def position_callback(self, msg):
        self.pos_x = msg.x
        self.pos_y = msg.y
        self.pos_z = msg.z
        self.vel_x = msg.vx  # m/s
        self.vel_y = msg.vy
        self.vel_z = msg.vz
    
    # --- TERJEMAHAN UNTUK FOXGLOVE 3D ---
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'map' # Memberi tahu Foxglove bahwa ini adalah koordinat global
        
        # Masukkan posisi (Perhatikan Z dibalik menjadi negatif karena perbedaan sumbu PX4 dan ROS2)
        pose_msg.pose.position.x = float(self.pos_x)
        pose_msg.pose.position.y = float(self.pos_y)
        pose_msg.pose.position.z = float(-self.pos_z) 
        
        self.pose_pub.publish(pose_msg)
        
        # --- LOGIKA PEMBUAT JARINGAN GARIS (TRAIL) ---
        self.path_msg.header = pose_msg.header
        self.path_msg.poses.append(pose_msg) # Tambahkan posisi saat ini ke memori
        
        # Batasi panjang ekor maksimal 500 titik agar komputer tidak lag
        if len(self.path_msg.poses) > 50000:
            self.path_msg.poses.pop(0) # Hapus jejak paling usang
            
        self.path_pub.publish(self.path_msg) # Kirim garisnya ke Foxglove
    # =========================================================================
    # Perintah PX4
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

    def _pub_setpoint(self, x, y, z):
        """
        Selalu gunakan FIXED_YAW — drone tidak pernah berputar.
        Velocity feedforward untuk mengurangi lag PX4.
        """
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw      = self.FIXED_YAW

        # Feedforward velocity: dorong ke target, rem mendekati waypoint
        dist = self._dist_xy(x, y)
        BRAKE_RADIUS = 1.0   # meter, mulai kurangi kecepatan
        MAX_VEL      = 3.0   # m/s

        if dist > BRAKE_RADIUS:
            scale = MAX_VEL / dist
            msg.velocity = [
                (x - self.pos_x) * scale,
                (y - self.pos_y) * scale,
                (z - self.pos_z) * 0.5
            ]
        else:
            # Brake zone: paksa kecepatan nol agar tidak overshoot
            msg.velocity = [0.0, 0.0, 0.0]

        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)
        
        # --- TERJEMAHAN SETPOINT KE FOXGLOVE 3D ---
        target_pose = PoseStamped()
        target_pose.header.stamp = self.get_clock().now().to_msg()
        target_pose.header.frame_id = 'map'
        
        target_pose.pose.position.x = float(x)
        target_pose.pose.position.y = float(y)
        target_pose.pose.position.z = float(-z) # Dibalik jadi positif (NED ke ENU)
        
        self.target_path_msg.header = target_pose.header
        self.target_path_msg.poses.append(target_pose)
        
        # Batasi panjang ekor target
        if len(self.target_path_msg.poses) > 50000:
            self.target_path_msg.poses.pop(0)
            
        self.target_path_pub.publish(self.target_path_msg)

    # =========================================================================
    # Helper
    # =========================================================================
    def _dist_xy(self, tx, ty):
        """Jarak horizontal saja — lebih relevan untuk kotak 2D."""
        return math.sqrt((self.pos_x - tx)**2 + (self.pos_y - ty)**2)

    def _dist_xyz(self, tx, ty, tz):
        return math.sqrt(
            (self.pos_x - tx)**2 +
            (self.pos_y - ty)**2 +
            (self.pos_z - tz)**2
        )

    def _reached_waypoint(self, tx, ty, tz):
        """
        Dual threshold: XY ketat, Z longgar.
        Tambahan: cek kecepatan mendekati nol (drone benar-benar diam).
        """
        dxy  = self._dist_xy(tx, ty)
        dz   = abs(self.pos_z - tz)
        vxy  = math.sqrt(self.vel_x**2 + self.vel_y**2)

        return (dxy  < self.POS_XY_THRESHOLD and
                dz   < self.POS_Z_THRESHOLD  and
                vxy  < self.VEL_THRESHOLD)

    # =========================================================================
    # State Machine — lebih sederhana karena tidak ada fase TURNING
    #
    #  INIT → MOVING → HOVERING → MOVING → ... → LANDING → DONE
    # =========================================================================
    def timer_callback(self):
        if self.state == FlightState.DONE:
            return

        self._pub_offboard_ctrl()

        # -----------------------------------------------------------------
        # INIT — sinkronisasi 1.5 detik, kirim setpoint WP0
        # -----------------------------------------------------------------
        if self.state == FlightState.INIT:
            tx, ty, tz = self.waypoints[0]
            self._pub_setpoint(tx, ty, tz)
            self.init_counter += 1

            if self.init_counter == 10:
                self.engage_offboard()
                self.arm()
            if self.init_counter >= 15:
                self.get_logger().info('=== Takeoff: MOVING ke WP0 ===')
                self.state = FlightState.MOVING

        # -----------------------------------------------------------------
        # MOVING — terbang ke waypoint dengan yaw tetap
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
                self.get_logger().info(
                    f'>>> WP{self.wp_index} TERCAPAI '
                    f'(dXY={dxy:.3f}m, vXY={vxy:.3f}m/s). Stabilisasi...'
                )
                self.hover_counter = 0
                self.state = FlightState.HOVERING

        # -----------------------------------------------------------------
        # HOVERING — tahan posisi + konfirmasi drone diam, lalu lanjut
        # -----------------------------------------------------------------
        elif self.state == FlightState.HOVERING:
            tx, ty, tz = self.waypoints[self.wp_index]
            self._pub_setpoint(tx, ty, tz)
            self.hover_counter += 1

            if self.hover_counter >= self.HOVER_TICKS:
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
