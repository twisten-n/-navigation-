# -*- coding: utf-8 -*-
"""任务二：TF 过滤网关。

只把 RSP 发布的非核心 TF 过滤掉（不碰 map->odom、odom->base_footprint、
gimbal_yaw->gimbal_yaw_fake 这些导航核心变换）。

工作方式（配合 task2_filtered_tf.launch.py）：
  robot_state_publisher 的输出重映射到 tf_raw / tf_static_raw
  tf_filter 订阅 tf_raw，按白名单保留需要用于导航的 link，再发布到 tf / tf_static
  其他节点（small_gicp、sensor_scan_generation、fake_vel_transform）仍直接发布到 tf / tf_static，不受过滤

参数：
  keep_child_frames: 保留的 child frame 列表；空列表表示全部保留
  drop_child_frames: 额外要丢弃的 child frame 列表（黑名单，优先级更高）
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class TfFilter(Node):
    def __init__(self):
        super().__init__("tf_filter")
        self.declare_parameter("keep_child_frames", [
            "base_footprint", "chassis", "front_mid360",
            "gimbal_yaw_odom", "gimbal_pitch_odom", "gimbal_yaw",
        ])
        self.declare_parameter("drop_child_frames", [])
        self.declare_parameter("log_hz", 1.0)

        keep = list(self.get_parameter("keep_child_frames").value or [])
        drop = set(self.get_parameter("drop_child_frames").value or [])
        self.keep = None if len(keep) == 0 else set(keep)
        self.drop = drop

        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        qos_static = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.pub_tf = self.create_publisher(TFMessage, "tf", qos)
        self.pub_tf_static = self.create_publisher(TFMessage, "tf_static", qos_static)
        self.create_subscription(TFMessage, "tf_raw", self.on_tf, qos)
        self.create_subscription(TFMessage, "tf_static_raw", self.on_static, qos_static)

        self.dropped = 0
        self.kept = 0
        self.timer = self.create_timer(
            1.0 / max(float(self.get_parameter("log_hz").value), 0.1), self.log_stats)

    def allowed(self, child):
        if child in self.drop:
            return False
        if self.keep is None:
            return True
        return child in self.keep

    def on_tf(self, msg):
        out = TFMessage()
        for t in msg.transforms:
            if self.allowed(t.child_frame_id):
                out.transforms.append(t)
                self.kept += 1
            else:
                self.dropped += 1
        if out.transforms:
            self.pub_tf.publish(out)

    def on_static(self, msg):
        out = TFMessage()
        for t in msg.transforms:
            if self.allowed(t.child_frame_id):
                out.transforms.append(t)
                self.kept += 1
            else:
                self.dropped += 1
        if out.transforms:
            self.pub_tf_static.publish(out)

    def log_stats(self):
        if self.dropped or self.kept:
            self.get_logger().info(
                "tf_filter: kept=%d dropped=%d keep=%s drop=%s" %
                (self.kept, self.dropped, sorted(self.keep) if self.keep else "ALL", sorted(self.drop)))


def main():
    rclpy.init()
    node = TfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
