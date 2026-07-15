#!/usr/bin/env python3
"""
Bridge ROS1 bag to ROS2 topics using rosbags AnyReader.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
from rosbags.interfaces import Nodetype

from sensor_msgs.msg import Imu, Image
from livox_msgs.msg import CustomMsg, CustomPoint
from std_msgs.msg import Header

import sys
import threading
import time
from pathlib import Path


class BagBridgeNode(Node):
    def __init__(self, bag_path: str):
        super().__init__('bag_bridge')
        self.bag_path = Path(bag_path)

        # Setup QoS matching sensor data
        sensor_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.pub_imu = self.create_publisher(Imu, '/livox/imu', sensor_qos)
        self.pub_lidar = self.create_publisher(CustomMsg, '/livox/lidar', sensor_qos)
        self.pub_img = self.create_publisher(Image, '/left_camera/image', sensor_qos)

        # Setup typestore with custom types for ROS1 bag deserialization
        self.typestore = get_typestore(Stores.ROS1_NOETIC)
        self.typestore.register({
            'livox_ros_driver/CustomPoint': ([], [
                ('offset_time', (Nodetype.BASE, ('uint32', 0))),
                ('x', (Nodetype.BASE, ('float32', 0))),
                ('y', (Nodetype.BASE, ('float32', 0))),
                ('z', (Nodetype.BASE, ('float32', 0))),
                ('reflectivity', (Nodetype.BASE, ('uint8', 0))),
                ('tag', (Nodetype.BASE, ('uint8', 0))),
                ('line', (Nodetype.BASE, ('uint8', 0))),
            ]),
            'livox_ros_driver/CustomMsg': ([], [
                ('header', (Nodetype.NAME, 'std_msgs/Header')),
                ('timebase', (Nodetype.BASE, ('uint64', 0))),
                ('point_num', (Nodetype.BASE, ('uint32', 0))),
                ('lidar_id', (Nodetype.BASE, ('uint8', 0))),
                ('rsvd', (Nodetype.ARRAY, ((Nodetype.BASE, ('uint8', 0)), 3))),
                ('points', (Nodetype.ARRAY, ((Nodetype.NAME, 'livox_ros_driver/CustomPoint'), 0))),
            ]),
        })

        self.counts = {'imu': 0, 'lidar': 0, 'image': 0}
        self.running = True
        self.thread = threading.Thread(target=self.play_bag, daemon=True)

    def start(self):
        self.thread.start()

    def play_bag(self):
        self.get_logger().info(f'Opening bag: {self.bag_path}')

        reader = AnyReader([self.bag_path], default_typestore=self.typestore)
        reader.open()

        total_msgs = sum(r.message_count for r in reader.readers)

        self.get_logger().info(f'Total messages: {total_msgs}')
        self.get_logger().info(f'Topics: {[c.topic for c in reader.connections]}')

        count = 0
        start_time = time.time()

        for conn, timestamp, rawdata in reader.messages():
            if not self.running:
                break
            try:
                msg = reader.deserialize(rawdata, conn.msgtype)

                if conn.topic == '/livox/imu':
                    ros2_msg = self.convert_imu(msg)
                    self.pub_imu.publish(ros2_msg)
                    self.counts['imu'] += 1
                elif conn.topic == '/livox/lidar':
                    ros2_msg = self.convert_lidar(msg)
                    self.pub_lidar.publish(ros2_msg)
                    self.counts['lidar'] += 1
                elif conn.topic == '/left_camera/image':
                    ros2_msg = self.convert_image(msg)
                    self.pub_img.publish(ros2_msg)
                    self.counts['image'] += 1

                count += 1
                if count % 1000 == 0:
                    elapsed = time.time() - start_time
                    pct = 100.0 * count / total_msgs
                    self.get_logger().info(
                        f'Progress: {count}/{total_msgs} ({pct:.1f}%), '
                        f'imu={self.counts["imu"]}, lidar={self.counts["lidar"]}, img={self.counts["image"]}'
                    )
            except Exception as e:
                self.get_logger().error(f'Error on {conn.topic}: {e}')

        elapsed = time.time() - start_time
        self.get_logger().info(
            f'Done: {count} msgs in {elapsed:.1f}s '
            f'(imu={self.counts["imu"]}, lidar={self.counts["lidar"]}, img={self.counts["image"]})'
        )
        reader.close()
        self.running = False

    def convert_imu(self, msg) -> Imu:
        ros2_msg = Imu()
        ros2_msg.header.stamp.sec = msg.header.stamp.sec
        ros2_msg.header.stamp.nanosec = msg.header.stamp.nanosec
        ros2_msg.header.frame_id = msg.header.frame_id

        ros2_msg.orientation.x = msg.orientation.x
        ros2_msg.orientation.y = msg.orientation.y
        ros2_msg.orientation.z = msg.orientation.z
        ros2_msg.orientation.w = msg.orientation.w

        ros2_msg.angular_velocity.x = msg.angular_velocity.x
        ros2_msg.angular_velocity.y = msg.angular_velocity.y
        ros2_msg.angular_velocity.z = msg.angular_velocity.z

        ros2_msg.linear_acceleration.x = msg.linear_acceleration.x
        ros2_msg.linear_acceleration.y = msg.linear_acceleration.y
        ros2_msg.linear_acceleration.z = msg.linear_acceleration.z

        for i in range(9):
            ros2_msg.orientation_covariance[i] = msg.orientation_covariance[i]
            ros2_msg.angular_velocity_covariance[i] = msg.angular_velocity_covariance[i]
            ros2_msg.linear_acceleration_covariance[i] = msg.linear_acceleration_covariance[i]

        return ros2_msg

    def convert_image(self, msg) -> Image:
        ros2_msg = Image()
        ros2_msg.header.stamp.sec = msg.header.stamp.sec
        ros2_msg.header.stamp.nanosec = msg.header.stamp.nanosec
        ros2_msg.header.frame_id = msg.header.frame_id
        ros2_msg.height = msg.height
        ros2_msg.width = msg.width
        ros2_msg.encoding = msg.encoding
        ros2_msg.is_bigendian = msg.is_bigendian
        ros2_msg.step = msg.step
        import numpy as np
        ros2_msg.data = msg.data.tolist() if isinstance(msg.data, np.ndarray) else list(msg.data)
        return ros2_msg

    def convert_lidar(self, msg) -> CustomMsg:
        """Convert ROS1 livox_ros_driver/CustomMsg to ROS2 livox_msgs/CustomMsg.

        Key differences:
        - timebase: ROS1 uint64 (ns full timestamp) → ROS2 uint32
          We use the lower 32 bits as a relative timebase
        - ROS1 has lidar_id (uint8) and rsvd (uint8[3]) which ROS2 doesn't have
        """
        ros2_msg = CustomMsg()
        ros2_msg.header.stamp.sec = msg.header.stamp.sec
        ros2_msg.header.stamp.nanosec = msg.header.stamp.nanosec
        ros2_msg.header.frame_id = msg.header.frame_id

        # ROS1 timebase is uint64 full nanosecond timestamp
        # ROS2 timebase is uint32
        # The point offset_time values are relative to timebase
        # Use bottom 32 bits to preserve the relative offsets within a scan (~4.3s range)
        ros2_msg.timebase = msg.timebase & 0xFFFFFFFF

        ros2_msg.point_num = msg.point_num

        for p in msg.points:
            cp = CustomPoint()
            cp.offset_time = p.offset_time
            cp.x = p.x
            cp.y = p.y
            cp.z = p.z
            cp.reflectivity = p.reflectivity
            cp.tag = p.tag
            cp.line = p.line
            ros2_msg.points.append(cp)

        return ros2_msg


def main():
    rclpy.init(args=sys.argv)

    if len(sys.argv) < 2:
        print(f"Usage: {sys.argv[0]} <path_to_ros1_bag>")
        sys.exit(1)

    bag_path = sys.argv[1]

    node = BagBridgeNode(bag_path)
    node.start()

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        node.running = False
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
