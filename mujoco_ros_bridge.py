import math
import time
import mujoco
import mujoco.viewer
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState


class MujocoLegBridge(Node):
    def __init__(self):
        super().__init__('mujoco_leg_bridge')
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        self.model = mujoco.MjModel.from_xml_path('leg.xml')
        self.data = mujoco.MjData(self.model)

        self.next_imu = 0.0
        self.next_joint = 0.0

    def publish_imu(self):
        accel = self.data.sensor('imu_accel').data
        gyro = self.data.sensor('imu_gyro').data
        quat = self.data.sensor('imu_quat').data  # MuJoCo order: [w, x, y, z]

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'shin_link'
        msg.orientation.w = float(quat[0])
        msg.orientation.x = float(quat[1])
        msg.orientation.y = float(quat[2])
        msg.orientation.z = float(quat[3])
        msg.linear_acceleration.x = float(accel[0])
        msg.linear_acceleration.y = float(accel[1])
        msg.linear_acceleration.z = float(accel[2])
        msg.angular_velocity.x = float(gyro[0])
        msg.angular_velocity.y = float(gyro[1])
        msg.angular_velocity.z = float(gyro[2])
        self.imu_pub.publish(msg)

    def publish_joints(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['hip_joint', 'knee_joint']
        msg.position = [float(self.data.qpos[0]), float(self.data.qpos[1])]
        msg.velocity = [float(self.data.qvel[0]), float(self.data.qvel[1])]
        self.joint_pub.publish(msg)


def main():
    rclpy.init()
    node = MujocoLegBridge()

    try:
        with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
            while viewer.is_running() and rclpy.ok():
                step_start = time.time()
                t = node.data.time

                # Same PD walking-like swing targets
                node.data.ctrl[0] = 0.6 * math.sin(2.0 * t)
                node.data.ctrl[1] = 0.5 * (1.0 - math.cos(2.0 * t))

                mujoco.mj_step(node.model, node.data)

                if node.data.time >= node.next_imu:
                    node.publish_imu()
                    node.next_imu += 0.01  # 100 Hz

                if node.data.time >= node.next_joint:
                    node.publish_joints()
                    node.next_joint += 0.02  # 50 Hz

                viewer.sync()
                rclpy.spin_once(node, timeout_sec=0.0)

                time_left = node.model.opt.timestep - (time.time() - step_start)
                if time_left > 0:
                    time.sleep(time_left)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
