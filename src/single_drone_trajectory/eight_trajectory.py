import rclpy
from rclpy.node import Node
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition)
import math
from enum import Enum, auto
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

# --- 1. TAMBAHAN IMPORT FOXGLOVE ---
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

class FlightState(Enum):
    INIT    = auto()
    TAKEOFF = auto()
    LOOP1   = auto()
    CROSS   = auto()
    LOOP2   = auto()
    RETURN  = auto()
    LANDING = auto()
    DONE    = auto()


class EightTrajectoryNode(Node):
    RADIUS_X     = 2.5   
    RADIUS_Y     = 1.5   
    CIRCLE_ALT   = -3.0  
    CIRCLE_SPEED = 1.5   
    LAPS         = 1     

    POS_XY_THRESHOLD = 0.10  
    POS_Z_THRESHOLD  = 0.15  
    VEL_THRESHOLD    = 0.08  
    HOVER_TICKS      = 20    

    FIXED_YAW = 0.0

    def __init__(self):
        super().__init__('eight_trajectory_node')

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)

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

        self.pos_x = 0.0
        self.pos_y = 0.0
        self.pos_z = 0.0
        self.vel_x = 0.0
        self.vel_y = 0.0
        self.vel_z = 0.0

        self.init_counter  = 0
        self.hover_counter = 0
        self.state = FlightState.INIT

        self.dt    = 0.1
        self.omega = self.CIRCLE_SPEED / ((self.RADIUS_X + self.RADIUS_Y) / 2)

        self.theta1     = -math.pi / 2
        self.theta1_end = self.theta1 + self.LAPS * 2 * math.pi

        self.theta2     = math.pi / 2
        self.theta2_end = self.theta2 - self.LAPS * 2 * math.pi

        self.entry_x = 0.0
        self.entry_y = 0.0

        a, b = self.RADIUS_X, self.RADIUS_Y
        circ    = math.pi * (3*(a+b) - math.sqrt((3*a+b) * (a+3*b)))
        dur_est = 2 * circ * self.LAPS / self.CIRCLE_SPEED

        self.get_logger().info('=' * 55)
        self.get_logger().info('FIGURE-8 OVAL TRAJECTORY — Fixed Heading')
        self.get_logger().info(f'  Semi-axis X    : {self.RADIUS_X} m  →  lebar {self.RADIUS_X*2:.1f} m')
        self.get_logger().info(f'  Semi-axis Y    : {self.RADIUS_Y} m  →  tinggi {self.RADIUS_Y*2:.1f} m per loop')
        self.get_logger().info(f'  Total span N-S : {self.RADIUS_Y * 4:.1f} m')
        self.get_logger().info(f'  Altitude       : {abs(self.CIRCLE_ALT)} m')
        self.get_logger().info(f'  Speed          : {self.CIRCLE_SPEED} m/s')
        self.get_logger().info(f'  Laps           : {self.LAPS}x per loop')
        self.get_logger().info(f'  Est. Duration  : {dur_est:.1f} s')
        self.get_logger().info(f'  Yaw            : FIXED {math.degrees(self.FIXED_YAW):.0f}°')
        self.get_logger().info('=' * 55)

        self.timer = self.create_timer(self.dt, self.timer_callback)

        # --- 2. INISIALISASI PUBLISHER FOXGLOVE ---
        self.pose_pub = self.create_publisher(PoseStamped, '/drone/pose_3d', 10)
        self.path_pub = self.create_publisher(Path, '/drone/trajectory_path', 10)
        self.path_msg = Path()
        self.target_path_pub = self.create_publisher(Path, '/drone/target_path', 10)
        self.target_path_msg = Path()

    def position_callback(self, msg):
        self.pos_x = msg.x
        self.pos_y = msg.y
        self.pos_z = msg.z
        self.vel_x = msg.vx
        self.vel_y = msg.vy
        self.vel_z = msg.vz

        # --- 3. REKAM JEJAK AKTUAL DRONE ---
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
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

    def _pub_setpoint_static(self, tx, ty, tz):
        msg = TrajectorySetpoint()
        msg.position = [tx, ty, tz]
        msg.yaw      = self.FIXED_YAW

        dist_xy      = self._dist_xy(tx, ty)
        BRAKE_RADIUS = 1.0
        MAX_VEL      = 1.5

        if dist_xy > BRAKE_RADIUS:
            scale = MAX_VEL / dist_xy
            msg.velocity = [(tx - self.pos_x) * scale, (ty - self.pos_y) * scale, (tz - self.pos_z) * 0.5]
        else:
            msg.velocity = [0.0, 0.0, 0.0]

        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)

        # --- 4A. REKAM JEJAK TARGET (STATIC) ---
        self._record_target_path(tx, ty, tz)


    def _pub_setpoint_loop1(self, theta):
        cy = self.RADIUS_Y
        tx = self.RADIUS_X * math.cos(theta)
        ty = cy + self.RADIUS_Y * math.sin(theta)
        tz = self.CIRCLE_ALT

        vx = -self.RADIUS_X * self.omega * math.sin(theta)
        vy =  self.RADIUS_Y * self.omega * math.cos(theta)

        msg = TrajectorySetpoint()
        msg.position  = [tx, ty, tz]
        msg.velocity  = [vx, vy, 0.0]
        msg.yaw       = self.FIXED_YAW
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)
        
        # --- 4B. REKAM JEJAK TARGET (LOOP 1) ---
        self._record_target_path(tx, ty, tz)
        
        return tx, ty

    def _pub_setpoint_loop2(self, theta):
        cy = -self.RADIUS_Y
        tx = self.RADIUS_X * math.cos(theta)
        ty = cy + self.RADIUS_Y * math.sin(theta)
        tz = self.CIRCLE_ALT

        vx =  self.RADIUS_X * self.omega * math.sin(theta)
        vy = -self.RADIUS_Y * self.omega * math.cos(theta)

        msg = TrajectorySetpoint()
        msg.position  = [tx, ty, tz]
        msg.velocity  = [vx, vy, 0.0]
        msg.yaw       = self.FIXED_YAW
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)
        
        # --- 4C. REKAM JEJAK TARGET (LOOP 2) ---
        self._record_target_path(tx, ty, tz)
        
        return tx, ty

    # --- FUNGSI HELPER BARU UNTUK MENCEGAH KODE BERULANG ---
    def _record_target_path(self, tx, ty, tz):
        target_pose = PoseStamped()
        target_pose.header.stamp = self.get_clock().now().to_msg()
        target_pose.header.frame_id = 'map'
        target_pose.pose.position.x = float(tx)
        target_pose.pose.position.y = float(ty)
        target_pose.pose.position.z = float(-tz)
        
        self.target_path_msg.header = target_pose.header
        self.target_path_msg.poses.append(target_pose)
        if len(self.target_path_msg.poses) > 50000:
            self.target_path_msg.poses.pop(0)
        self.target_path_pub.publish(self.target_path_msg)

    def _dist_xy(self, tx, ty):
        return math.sqrt((self.pos_x - tx)**2 + (self.pos_y - ty)**2)

    def _is_static_reached(self, tx, ty, tz):
        dxy = self._dist_xy(tx, ty)
        dz  = abs(self.pos_z - tz)
        vxy = math.sqrt(self.vel_x**2 + self.vel_y**2)
        return (dxy < self.POS_XY_THRESHOLD and
                dz  < self.POS_Z_THRESHOLD  and
                vxy < self.VEL_THRESHOLD)

    def timer_callback(self):
        if self.state == FlightState.DONE:
            return

        self._pub_offboard_ctrl()

        if self.state == FlightState.INIT:
            self._pub_setpoint_static(0.0, 0.0, self.CIRCLE_ALT)
            self.init_counter += 1
            if self.init_counter == 10:
                self.engage_offboard()
                self.arm()
            if self.init_counter >= 15:
                self.get_logger().info('=== TAKEOFF — naik ke entry point ===')
                self.state = FlightState.TAKEOFF

        elif self.state == FlightState.TAKEOFF:
            self._pub_setpoint_static(self.entry_x, self.entry_y, self.CIRCLE_ALT)

            if self._is_static_reached(self.entry_x, self.entry_y, self.CIRCLE_ALT):
                self.hover_counter += 1
                if self.hover_counter >= self.HOVER_TICKS:
                    self.get_logger().info(
                        '=== Entry point tercapai. Mulai LOOP 1 (oval CCW) ==='
                    )
                    self.theta1        = -math.pi / 2
                    self.theta1_end    = self.theta1 + self.LAPS * 2 * math.pi
                    self.hover_counter = 0
                    self.state         = FlightState.LOOP1
            else:
                self.hover_counter = 0
                self.get_logger().info(
                    f'[TAKEOFF] dXY={self._dist_xy(self.entry_x, self.entry_y):.3f}m  '
                    f'dZ={abs(self.pos_z - self.CIRCLE_ALT):.3f}m',
                    throttle_duration_sec=1.0
                )

        elif self.state == FlightState.LOOP1:
            tx, ty = self._pub_setpoint_loop1(self.theta1)
            self.theta1 += self.omega * self.dt

            prog = math.degrees(self.theta1 - (-math.pi / 2))
            self.get_logger().info(
                f'[LOOP1 CCW] {prog:.1f}° / {self.LAPS * 360:.0f}°  '
                f'target=({tx:.2f}, {ty:.2f})  '
                f'pos=({self.pos_x:.2f}, {self.pos_y:.2f})',
                throttle_duration_sec=1.0
            )

            if self.theta1 >= self.theta1_end:
                self.get_logger().info(
                    '=== LOOP 1 selesai. Stabilisasi di titik silang ==='
                )
                self.hover_counter = 0
                self.state = FlightState.CROSS

        elif self.state == FlightState.CROSS:
            self._pub_setpoint_static(0.0, 0.0, self.CIRCLE_ALT)

            vxy = math.sqrt(self.vel_x**2 + self.vel_y**2)
            if self._is_static_reached(0.0, 0.0, self.CIRCLE_ALT):
                self.hover_counter += 1
                if self.hover_counter >= self.HOVER_TICKS:
                    self.get_logger().info(
                        '=== Titik silang stabil. Mulai LOOP 2 (oval CW) ==='
                    )
                    self.theta2        = math.pi / 2
                    self.theta2_end    = self.theta2 - self.LAPS * 2 * math.pi
                    self.hover_counter = 0
                    self.state         = FlightState.LOOP2
            else:
                self.hover_counter = 0
                self.get_logger().info(
                    f'[CROSS] dXY={self._dist_xy(0.0, 0.0):.3f}m  vXY={vxy:.3f}m/s',
                    throttle_duration_sec=1.0
                )

        elif self.state == FlightState.LOOP2:
            tx, ty = self._pub_setpoint_loop2(self.theta2)
            self.theta2 -= self.omega * self.dt

            prog = math.degrees((math.pi / 2) - self.theta2)
            self.get_logger().info(
                f'[LOOP2 CW]  {prog:.1f}° / {self.LAPS * 360:.0f}°  '
                f'target=({tx:.2f}, {ty:.2f})  '
                f'pos=({self.pos_x:.2f}, {self.pos_y:.2f})',
                throttle_duration_sec=1.0
            )

            if self.theta2 <= self.theta2_end:
                self.get_logger().info(
                    '=== LOOP 2 selesai. Kembali ke origin ==='
                )
                self.hover_counter = 0
                self.state = FlightState.RETURN

        elif self.state == FlightState.RETURN:
            self._pub_setpoint_static(0.0, 0.0, self.CIRCLE_ALT)

            if self._is_static_reached(0.0, 0.0, self.CIRCLE_ALT):
                self.hover_counter += 1
                if self.hover_counter >= self.HOVER_TICKS:
                    self.get_logger().info('=== Origin tercapai. LANDING ===')
                    self.state = FlightState.LANDING
            else:
                self.hover_counter = 0
                self.get_logger().info(
                    f'[RETURN] dXY={self._dist_xy(0.0, 0.0):.3f}m',
                    throttle_duration_sec=1.0
                )

        elif self.state == FlightState.LANDING:
            self.land()
            if self.pos_z > -0.15:
                self.disarm()
                self.get_logger().info('✓ MISI SELESAI.')
                self.state = FlightState.DONE
                rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = EightTrajectoryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
