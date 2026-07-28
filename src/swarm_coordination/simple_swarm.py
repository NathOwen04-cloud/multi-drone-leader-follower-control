import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import math

from px4_msgs.msg import VehicleStatus
from px4_msgs.msg import VehicleOdometry
from px4_msgs.msg import TrajectorySetpoint
from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import VehicleCommand

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from px4_msgs.msg import VehicleLocalPosition


class SwarmManager(Node):
    def __init__(self):
        super().__init__('swarm_manager_node')

        self.slaves = [
            {'id': 'px4_2', 'x': -3.0, 'y':  0.0, 'state': 'GROUND', 'activate_delay': 15},
            {'id': 'px4_3', 'x': -3.0, 'y': -3.0, 'state': 'GROUND', 'activate_delay': 15},
        ]

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.odom_topic   = '/px4_1/fmu/out/vehicle_odometry'
        self.status_topic = '/px4_1/fmu/out/vehicle_status_v2'

        print(f"\n=== SWARM CONTINUOUS (PERFECT LANDING READY) ===")
        print(f"Posisi: {self.odom_topic}")
        print(f"Status: {self.status_topic}")

        self.master_odom_sub = self.create_subscription(
            VehicleOdometry, self.odom_topic, self.master_pos_callback, qos_profile)
        self.master_status_sub = self.create_subscription(
            VehicleStatus, self.status_topic, self.master_status_callback, qos_profile)

        for slave in self.slaves:
            slave_id = slave['id']
            slave['pub_offboard'] = self.create_publisher(
                OffboardControlMode, f'/{slave_id}/fmu/in/offboard_control_mode', qos_profile)
            slave['pub_traj'] = self.create_publisher(
                TrajectorySetpoint, f'/{slave_id}/fmu/in/trajectory_setpoint', qos_profile)
            slave['pub_cmd'] = self.create_publisher(
                VehicleCommand, f'/{slave_id}/fmu/in/vehicle_command', qos_profile)
            
            # --- TAMBAHAN UNTUK FOXGLOVE SLAVE ---
            slave['pose_pub'] = self.create_publisher(PoseStamped, f'/{slave_id}/pose_3d', 10)
            slave['path_pub'] = self.create_publisher(Path, f'/{slave_id}/trajectory_path', 10)
            slave['path_msg'] = Path()  
            
            self.create_subscription(
                VehicleLocalPosition,
                f'/{slave_id}/fmu/out/vehicle_local_position_v1',
                lambda msg, sid=slave_id: self.slave_foxglove_callback(msg, sid),
                qos_profile
            )

        # State master
        self.master_odom         = None
        self.master_yaw          = 0.0
        self.master_vx           = 0.0  # ← inisialisasi defensif
        self.master_vy           = 0.0
        self.master_vz           = 0.0
        self.master_arming_state = 1

        # Counters
        self.print_counter  = 0
        self.flying_counter = 0  # diincrement SEKALI per cycle, bukan per slave

        self.timer = self.create_timer(0.1, self.cmdloop_callback)

    # =========================================================================
    # Callbacks
    # =========================================================================
    def master_pos_callback(self, msg):
        # NaN guard — kalau salah satu field NaN, drop pesan ini
        q = msg.q
        if any(math.isnan(x) for x in q) or any(math.isnan(p) for p in msg.position):
            return
        if any(math.isnan(v) for v in msg.velocity):
            return

        self.master_odom = msg
        self.master_yaw = math.atan2(
            2.0 * (q[0] * q[3] + q[1] * q[2]),
            1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3])
        )
        self.master_vx = msg.velocity[0]
        self.master_vy = msg.velocity[1]
        self.master_vz = msg.velocity[2]

    def master_status_callback(self, msg):
        self.master_arming_state = msg.arming_state

    # =========================================================================
    # Main control loop
    # =========================================================================
    def cmdloop_callback(self):
        if self.master_odom is None:
            return

        current_x = self.master_odom.position[0]
        current_y = self.master_odom.position[1]
        current_z = self.master_odom.position[2]

        is_master_armed  = (self.master_arming_state == 2)
        is_master_flying = current_z < -1.0  # Z negatif ke atas (NED)

        # Increment flying counter SEKALI per cycle, bukan per slave
        if is_master_armed and is_master_flying:
            self.flying_counter += 1
        else:
            self.flying_counter = 0  # reset kalau master turun

        # ---------------------------------------------------------------------
        # LOOP 1: Publish setpoint untuk setiap slave
        # ---------------------------------------------------------------------
        for slave in self.slaves:
            self.publish_offboard_heartbeat(slave)

            traj_msg = TrajectorySetpoint()
            traj_msg.timestamp    = int(self.get_clock().now().nanoseconds / 1000)
            traj_msg.yaw          = self.master_yaw
            traj_msg.velocity     = [float('nan'), float('nan'), float('nan')]
            traj_msg.acceleration = [float('nan'), float('nan'), float('nan')]
            traj_msg.jerk         = [float('nan'), float('nan'), float('nan')]

            # KONDISI 1: Master terbang tinggi → ikuti formasi
            if is_master_armed and is_master_flying:
                offset_x = slave['x']
                offset_y = slave['y']
                theta    = self.master_yaw

                rotated_x = (offset_x * math.cos(theta)) - (offset_y * math.sin(theta))
                rotated_y = (offset_x * math.sin(theta)) + (offset_y * math.cos(theta))

                traj_msg.position = [
                    current_x + rotated_x,
                    current_y + rotated_y,
                    current_z
                ]
                # Velocity feedforward dari master — slave catch up lebih cepat
                traj_msg.velocity = [
                    float(self.master_vx),
                    float(self.master_vy),
                    float(self.master_vz)
                ]
                slave['pub_traj'].publish(traj_msg)

            # KONDISI 2: Master mendarat → paksa slave landing in place
            elif is_master_armed and not is_master_flying:
                if slave['state'] == 'FLYING':
                    print(f">>> MASTER DESCENDING! LANDING SLAVE IN PLACE: {slave['id']}")
                    self.send_command(slave, VehicleCommand.VEHICLE_CMD_NAV_LAND)
                    slave['state'] = 'LANDING'
                # NaN position → PX4 ignore XY tarikan, biarkan AUTO_LAND ambil alih
                traj_msg.position = [float('nan'), float('nan'), float('nan')]
                slave['pub_traj'].publish(traj_msg)

            # KONDISI 3: Master disarm → matikan slave
            elif not is_master_armed:
                traj_msg.position = [float('nan'), float('nan'), float('nan')]
                slave['pub_traj'].publish(traj_msg)

                if slave['state'] in ['FLYING', 'LANDING']:
                    if self.print_counter % 20 == 0:
                        print(f">>> MASTER DOWN! DISARMING SLAVE: {slave['id']}")
                    self.set_mode(slave, "DISARM")
                    slave['state'] = 'GROUND'

        # ---------------------------------------------------------------------
        # LOOP 2: Aktivasi slave (TERPISAH dari publish loop)
        # Stagger by activate_delay supaya tidak ARM 2 drone sekaligus
        # ---------------------------------------------------------------------
        if is_master_armed and is_master_flying:
            for slave in self.slaves:
                if slave['state'] == 'GROUND' and self.flying_counter >= slave['activate_delay']:
                    print(f">>> ACTIVATING {slave['id']} (after {self.flying_counter} ticks)")
                    self.set_mode(slave, "OFFBOARD")
                    self.set_mode(slave, "ARM")
                    slave['state'] = 'FLYING'

        self.print_counter += 1

    # =========================================================================
    # Helpers
    # =========================================================================
    def publish_offboard_heartbeat(self, slave):
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp    = int(self.get_clock().now().nanoseconds / 1000)
        offboard_msg.position     = True
        offboard_msg.velocity     = False
        offboard_msg.acceleration = False
        slave['pub_offboard'].publish(offboard_msg)

    def set_mode(self, slave, mode):
        command = 0
        param1  = 0.0
        param2  = 0.0

        if mode == "OFFBOARD":
            command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
            param1  = 1.0
            param2  = 6.0
        elif mode == "ARM":
            command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
            param1  = 1.0
        elif mode == "DISARM":
            command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
            param1  = 0.0

        self.send_command(slave, command, param1, param2)

    def send_command(self, slave, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.param1    = param1
        msg.param2    = param2
        msg.command   = command
        if   slave['id'] == 'px4_2': msg.target_system = 2
        elif slave['id'] == 'px4_3': msg.target_system = 3
        msg.target_component = 1
        msg.source_system    = 1
        msg.source_component = 1
        msg.from_external    = True
        slave['pub_cmd'].publish(msg)

    def slave_foxglove_callback(self, msg, slave_id):
        # Cari data slave yang sesuai
        slave = next((s for s in self.slaves if s['id'] == slave_id), None)
        if not slave:
            return

        # Terjemahkan ke PoseStamped untuk Foxglove 3D
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.position.x = float(msg.x)
        pose_msg.pose.position.y = float(msg.y)
        pose_msg.pose.position.z = float(-msg.z) # Z dibalik

        slave['pose_pub'].publish(pose_msg)

        # Buat garis lintasan (Path)
        slave['path_msg'].header = pose_msg.header
        slave['path_msg'].poses.append(pose_msg)
        if len(slave['path_msg'].poses) > 1000:
            slave['path_msg'].poses.pop(0)
                
        slave['path_pub'].publish(slave['path_msg'])
        
def main(args=None):
    rclpy.init(args=args)
    node = SwarmManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
