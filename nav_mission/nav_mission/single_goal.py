# -*- coding: utf-8 -*-
"""任务一：向 Nav2 发送单个目标点并记录结果。

用法（仿真导航栈已在运行）：
  ros2 run nav_mission single_goal --ros-args \
    -p namespace:=/red_standard_robot1 \
    -p goal_x:=2.0 -p goal_y:=0.0 -p goal_yaw:=0.0 \
    -p record_file:=task1_result.json
"""
import json
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.utilities import remove_ros_args

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


def yaw_to_quat(yaw):
    return math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)


def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class SingleGoal(Node):
    def __init__(self):
        super().__init__("single_goal")
        self.declare_parameter("namespace", "/red_standard_robot1")
        self.declare_parameter("goal_x", 2.0)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("goal_yaw", 0.0)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("robot_frame", "gimbal_yaw_fake")
        self.declare_parameter("timeout_sec", 120.0)
        self.declare_parameter("action_timeout_sec", 30.0)
        self.declare_parameter("acceptance_xy_tolerance", 0.15)
        self.declare_parameter("acceptance_yaw_tolerance", 6.28)
        self.declare_parameter("record_file", "task1_result.json")

        ns = str(self.get_parameter("namespace").value).rstrip("/")
        self.ns = ns
        self.frame_id = self.get_parameter("frame_id").value
        self.robot_frame = self.get_parameter("robot_frame").value
        self.cmd_pub = self.create_publisher(Twist, ns + "/cmd_vel", 10)
        self.nav_cmd_pub = self.create_publisher(Twist, ns + "/cmd_vel_nav2_result", 10)
        self.tf_buffer = Buffer()
        # SMBU 导航栈的 TF 发布在 namespace 下（/<ns>/tf、/<ns>/tf_static），
        # 默认 TransformListener 只订阅根话题 /tf、/tf_static，这里按实际话题订阅。
        self.create_subscription(TFMessage, ns + "/tf", self._on_tf, QoSProfile(depth=100))
        self.create_subscription(
            TFMessage, ns + "/tf_static", self._on_tf_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.nav_client = ActionClient(self, NavigateToPose, ns + "/navigate_to_pose")

    def _on_tf(self, msg):
        for t in msg.transforms:
            self.tf_buffer.set_transform(t, "default_authority")

    def _on_tf_static(self, msg):
        for t in msg.transforms:
            self.tf_buffer.set_transform_static(t, "default_authority")

    def current_pose(self, wait_sec=10.0):
        """返回机器人底盘在 map 下的 (x, y, yaw)，等待 TF 数据到达"""
        deadline = time.time() + wait_sec
        last_exc = None
        while True:
            try:
                t = self.tf_buffer.lookup_transform(
                    self.frame_id, self.robot_frame, Time()
                )
                p = t.transform.translation
                q = t.transform.rotation
                return float(p.x), float(p.y), float(quat_to_yaw(q))
            except Exception as exc:  # tf2 throws several exception types
                last_exc = exc
            if time.time() >= deadline:
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().error("TF lookup failed: %s" % last_exc)
        return None

    def stop_robot(self):
        """取消后把速度置零，确保机器人停在失败位置"""
        zero = Twist()
        for _ in range(20):
            self.cmd_pub.publish(zero)
            self.nav_cmd_pub.publish(zero)
            rclpy.spin_once(self, timeout_sec=0.05)

    def write_record(self, record):
        path = self.get_parameter("record_file").value
        path = os.path.abspath(os.path.expanduser(path))
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(record, f, ensure_ascii=False, indent=2)
        print(json.dumps(record, ensure_ascii=False, indent=2))
        print("记录已保存：" + path)

    def spin_until(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.done()

    def spin_until_sim_timeout(self, future, timeout_sec):
        """按 ROS 时钟（仿真时钟）等待 future，返回是否在超时前完成。"""
        start = self.get_clock().now()
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
            if elapsed > timeout_sec:
                return False
        return future.done()

    def run(self):
        gx = float(self.get_parameter("goal_x").value)
        gy = float(self.get_parameter("goal_y").value)
        gyaw = float(self.get_parameter("goal_yaw").value)
        timeout = float(self.get_parameter("timeout_sec").value)
        action_timeout = float(self.get_parameter("action_timeout_sec").value)
        xy_tol = float(self.get_parameter("acceptance_xy_tolerance").value)
        yaw_tol = float(self.get_parameter("acceptance_yaw_tolerance").value)

        record = {
            "task": "task1_single_goal",
            "namespace": self.ns,
            "goal": {"x": gx, "y": gy, "yaw": gyaw, "frame_id": self.frame_id},
            "robot_frame": self.robot_frame,
            "acceptance": {"xy_tolerance_m": xy_tol, "yaw_tolerance_rad": yaw_tol},
            "single_goal_timeout_sec": timeout,
        }

        start_pose = self.current_pose()
        record["start_pose"] = (
            None if start_pose is None else {"x": start_pose[0], "y": start_pose[1], "yaw": start_pose[2]}
        )

        if not self.nav_client.wait_for_server(timeout_sec=action_timeout):
            record.update(action_result="failure", reason="navigate_to_pose action server unavailable")
            self.write_record(record)
            return 1

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.position.z = 0.0
        qw, qx, qy, qz = yaw_to_quat(gyaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        start_time = self.get_clock().now()
        send_future = self.nav_client.send_goal_async(goal)
        if not self.spin_until(send_future, action_timeout):
            record.update(action_result="failure", reason="send_goal timeout")
            self.write_record(record)
            return 1
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            record.update(action_result="failure", reason="goal rejected")
            self.write_record(record)
            return 1

        result_future = goal_handle.get_result_async()
        timed_out = not self.spin_until_sim_timeout(result_future, timeout)

        if timed_out:
            self.get_logger().error("单点导航超时 %.1f 秒，正在取消并停车" % timeout)
            cancel_future = goal_handle.cancel_goal_async()
            self.spin_until(cancel_future, 5.0)
            self.stop_robot()
            status = GoalStatus.STATUS_CANCELED
            action_result = "timeout_canceled"
        else:
            wrapped = result_future.result()
            status = wrapped.status
            if status == GoalStatus.STATUS_SUCCEEDED:
                action_result = "success"
            elif status == GoalStatus.STATUS_CANCELED:
                action_result = "canceled"
            else:
                action_result = "failure"
                self.stop_robot()

        elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
        stop_pose = self.current_pose()
        record.update(action_result=action_result, status_code=int(status), elapsed_sec=round(elapsed, 3))

        if stop_pose is not None:
            pos_err = math.hypot(stop_pose[0] - gx, stop_pose[1] - gy)
            yaw_err = abs(wrap_angle(stop_pose[2] - gyaw))
            record.update(
                stop_pose={"x": stop_pose[0], "y": stop_pose[1], "yaw": stop_pose[2]},
                position_error_m=round(pos_err, 4),
                yaw_error_rad=round(yaw_err, 4),
                within_xy_tolerance=pos_err <= xy_tol,
                within_yaw_tolerance=yaw_err <= yaw_tol,
            )
            accepted = (
                action_result == "success"
                and pos_err <= xy_tol
                and yaw_err <= yaw_tol
            )
            record["accepted"] = accepted
            if action_result == "success" and not accepted:
                record["note"] = "动作返回成功，但实测误差超出容差，请检查 TF/时钟/初始位姿"
        else:
            record["accepted"] = False
            record["note"] = "无法通过 TF 读取停止位姿，请检查 " + self.frame_id + " -> " + self.robot_frame

        self.write_record(record)
        return 0 if record.get("accepted", False) else 1


def main():
    rclpy.init()
    node = SingleGoal()
    code = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
