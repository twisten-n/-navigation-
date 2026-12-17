# -*- coding: utf-8 -*-
"""任务三：使用 SMBU 自带的 nav2_waypoint_follower 按顺序到达路点。

说明：
- 直接调用上游 waypoint_follower 的 FollowWaypoints 动作（不是自己循环 NavigateToPose），
  满足“使用 SMBU 自带的路点导航”要求。
- 启动前通过参数服务把 waypoint_follower 的 stop_on_failure 设为 true，
  保证某一站失败/超时后机器人停车、结束本次任务。
- 每个路点记录：动作结果、位置误差、朝向误差、耗时；整条路线记录完成情况。

用法：
  ros2 run nav_mission waypoint_mission --ros-args \
    -p namespace:=/red_standard_robot1 \
    -p waypoints_file:=waypoints.yaml \
    -p per_waypoint_timeout_sec:=60.0 \
    -p record_file:=task3_result.json
"""
import json
import math
import os
import time

import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowWaypoints
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
from ament_index_python.packages import get_package_share_directory


def yaw_to_quat(yaw):
    return math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)


def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class WaypointMission(Node):
    def __init__(self):
        super().__init__("waypoint_mission")
        self.declare_parameter("namespace", "/red_standard_robot1")
        self.declare_parameter("waypoints_file", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("robot_frame", "gimbal_yaw_fake")
        self.declare_parameter("per_waypoint_timeout_sec", 60.0)
        self.declare_parameter("total_timeout_sec", 600.0)
        self.declare_parameter("acceptance_xy_tolerance", 0.15)
        self.declare_parameter("acceptance_yaw_tolerance", 6.28)
        self.declare_parameter("record_file", "task3_result.json")
        self.declare_parameter("waypoint_follower_node", "waypoint_follower")

        self.ns = str(self.get_parameter("namespace").value).rstrip("/")
        self.frame_id = self.get_parameter("frame_id").value
        self.robot_frame = self.get_parameter("robot_frame").value
        self.tf_buffer = Buffer()
        # 订阅 namespace 下的 TF 话题（/<ns>/tf、/<ns>/tf_static）
        self.create_subscription(TFMessage, self.ns + "/tf", self._on_tf, QoSProfile(depth=100))
        self.create_subscription(
            TFMessage, self.ns + "/tf_static", self._on_tf_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd_pub = self.create_publisher(Twist, self.ns + "/cmd_vel", 10)
        self.nav_cmd_pub = self.create_publisher(Twist, self.ns + "/cmd_vel_nav2_result", 10)
        self.client = ActionClient(self, FollowWaypoints, self.ns + "/follow_waypoints")

        self.waypoints = self.load_waypoints()
        self.current_index = None
        self.last_progress = None
        self.step_start_time = None
        self.entries = []
        for i, w in enumerate(self.waypoints):
            self.entries.append({
                "index": i,
                "goal": {"x": w["x"], "y": w["y"], "yaw": w.get("yaw", 0.0), "frame_id": self.frame_id},
                "action_result": "not_reached",
                "stop_pose": None,
                "position_error_m": None,
                "yaw_error_rad": None,
                "elapsed_sec": None,
            })

    def load_waypoints(self):
        path = self.get_parameter("waypoints_file").value
        if not path:
            path = os.path.join(get_package_share_directory("nav_mission"), "config", "waypoints.yaml")
        path = os.path.abspath(os.path.expanduser(path))
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)
        if isinstance(data, dict):
            data = data.get("waypoints", [])
        if not isinstance(data, list) or len(data) < 4:
            raise ValueError("waypoints_file 至少需要 4 个路点（任务三要求）")
        out = []
        for w in data:
            out.append({"x": float(w["x"]), "y": float(w["y"]), "yaw": float(w.get("yaw", 0.0))})
        return out

    def _on_tf(self, msg):
        for t in msg.transforms:
            self.tf_buffer.set_transform(t, "default_authority")

    def _on_tf_static(self, msg):
        for t in msg.transforms:
            self.tf_buffer.set_transform_static(t, "default_authority")

    def current_pose(self, wait_sec=10.0):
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
            except Exception as exc:
                last_exc = exc
            if time.time() >= deadline:
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().error("TF lookup failed: %s" % last_exc)
        return None

    def finish_waypoint(self, index, result, when):
        """把某个路点标记为完成/失败，并记录当时位姿与误差"""
        if index is None or index < 0 or index >= len(self.entries):
            return
        if self.entries[index]["action_result"] != "not_reached":
            return
        entry = self.entries[index]
        pose = self.current_pose()
        goal = entry["goal"]
        if pose is not None:
            pos_err = math.hypot(pose[0] - goal["x"], pose[1] - goal["y"])
            yaw_err = abs(wrap_angle(pose[2] - goal["yaw"]))
            entry.update(
                stop_pose={"x": pose[0], "y": pose[1], "yaw": pose[2]},
                position_error_m=round(pos_err, 4),
                yaw_error_rad=round(yaw_err, 4),
                within_xy_tolerance=pos_err <= float(self.get_parameter("acceptance_xy_tolerance").value),
                within_yaw_tolerance=yaw_err <= float(self.get_parameter("acceptance_yaw_tolerance").value),
            )
        entry["action_result"] = result
        if self.step_start_time is not None:
            entry["elapsed_sec"] = round((when - self.step_start_time).nanoseconds / 1e9, 3)

    def stop_robot(self):
        zero = Twist()
        for _ in range(20):
            self.cmd_pub.publish(zero)
            self.nav_cmd_pub.publish(zero)
            rclpy.spin_once(self, timeout_sec=0.05)

    def progress_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        idx = int(fb.current_waypoint)
        now = self.get_clock().now()
        if idx != self.current_index:
            if self.current_index is not None:
                self.finish_waypoint(self.current_index, "success", now)
            self.current_index = idx
            self.step_start_time = now
        self.last_progress = now

    def set_stop_on_failure(self):
        """把上游 waypoint_follower 的 stop_on_failure 改成 true"""
        svc_name = "%s/%s/set_parameters" % (self.ns, self.get_parameter("waypoint_follower_node").value)
        cli = self.create_client(SetParameters, svc_name)
        if not cli.wait_for_service(timeout_sec=10.0):
            self.get_logger().warn("未找到 %s，无法设置 stop_on_failure（请确认上游 waypoint_follower 已启动）" % svc_name)
            return False
        req = SetParameters.Request()
        p = Parameter()
        p.name = "stop_on_failure"
        p.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True)
        req.parameters = [p]
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        if fut.done() and fut.result() is not None:
            ok = all(r.successful for r in fut.result().results)
            self.get_logger().info("stop_on_failure=true 设置结果: %s" % ok)
            return ok
        self.get_logger().warn("设置 stop_on_failure 超时")
        return False

    def save(self, record):
        path = os.path.abspath(os.path.expanduser(self.get_parameter("record_file").value))
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(record, f, ensure_ascii=False, indent=2)
        print(json.dumps(record, ensure_ascii=False, indent=2))
        print("记录已保存：" + path)

    def run(self):
        timeout_per = float(self.get_parameter("per_waypoint_timeout_sec").value)
        total_timeout = float(self.get_parameter("total_timeout_sec").value)

        record = {
            "task": "task3_waypoints",
            "namespace": self.ns,
            "frame_id": self.frame_id,
            "robot_frame": self.robot_frame,
            "per_waypoint_timeout_sec": timeout_per,
            "total_timeout_sec": total_timeout,
            "waypoints": self.entries,
            "route_completed": False,
        }
        start_pose = self.current_pose()
        record["start_pose"] = None if start_pose is None else {
            "x": start_pose[0], "y": start_pose[1], "yaw": start_pose[2]}

        if not self.client.wait_for_server(timeout_sec=30.0):
            record["failure_reason"] = "follow_waypoints action server unavailable"
            self.save(record)
            return 1

        self.set_stop_on_failure()

        goal = FollowWaypoints.Goal()
        for w in self.waypoints:
            ps = PoseStamped()
            ps.header.frame_id = self.frame_id
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x = w["x"]
            ps.pose.position.y = w["y"]
            qw, qx, qy, qz = yaw_to_quat(w.get("yaw", 0.0))
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            goal.poses.append(ps)

        start_time = self.get_clock().now()
        self.step_start_time = start_time
        self.last_progress = start_time
        send_future = self.client.send_goal_async(goal, feedback_callback=self.progress_cb)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=30.0)
        if not send_future.done():
            record["failure_reason"] = "send_goal timeout"
            self.save(record)
            return 1
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            record["failure_reason"] = "goal rejected"
            self.save(record)
            return 1

        result_future = goal_handle.get_result_async()
        aborted_reason = None
        while rclpy.ok() and not result_future.done():
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=0.1)
            now = self.get_clock().now()
            if self.last_progress is None:
                self.last_progress = now
            step_elapsed = (now - self.step_start_time).nanoseconds / 1e9 if self.step_start_time is not None else 0.0
            total_elapsed = (now - start_time).nanoseconds / 1e9
            if step_elapsed > timeout_per or total_elapsed > total_timeout:
                aborted_reason = "per_waypoint_timeout" if step_elapsed > timeout_per else "total_timeout"
                break

        if aborted_reason:
            self.get_logger().error("路点导航超时(%s)，取消动作并停车" % aborted_reason)
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=5.0)
            self.stop_robot()
            current = self.current_index if self.current_index is not None else 0
            self.finish_waypoint(current, "timeout", self.get_clock().now())
            missed = [current]
            status = GoalStatus.STATUS_CANCELED
            overall = "failure_timeout"
        else:
            wrapped = result_future.result()
            status = wrapped.status
            result_msg = wrapped.result
            missed = [int(i) for i in getattr(result_msg, "missed_waypoints", [])]
            if status == GoalStatus.STATUS_SUCCEEDED and not missed:
                overall = "success"
            elif status == GoalStatus.STATUS_CANCELED:
                overall = "canceled"
            else:
                overall = "failure"
            if missed:
                failed = missed[0]
                # 首个未到达路点记为失败；后面的路点未执行
                idx_now = self.current_index if self.current_index is not None else failed
                self.finish_waypoint(idx_now, "failure", self.get_clock().now())
                for i in range(len(self.entries)):
                    if self.entries[i]["action_result"] == "not_reached":
                        if i == failed:
                            self.finish_waypoint(i, "failure", self.get_clock().now())
            else:
                if overall == "success":
                    for i in range(len(self.entries)):
                        if self.entries[i]["action_result"] == "not_reached":
                            self.finish_waypoint(i, "success", self.get_clock().now())

        if overall != "success":
            self.stop_robot()

        record.update(
            action_result=overall,
            status_code=int(status),
            missed_waypoints=missed,
            route_completed=(overall == "success"),
            total_elapsed_sec=round((self.get_clock().now() - start_time).nanoseconds / 1e9, 3),
        )
        if aborted_reason:
            record["failure_reason"] = aborted_reason
        self.save(record)
        return 0 if overall == "success" else 1


def main():
    rclpy.init()
    node = WaypointMission()
    code = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
