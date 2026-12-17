# -*- coding: utf-8 -*-
"""把 robot_state_publisher 的 robot_description 参数保存成 URDF 文件。

用法:
  python3 tools/save_robot_description.py /red_standard_robot1/robot_state_publisher ~/robot_description.urdf
"""
import sys

import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters


def main():
    target = sys.argv[1] if len(sys.argv) > 1 else "/red_standard_robot1/robot_state_publisher"
    out = sys.argv[2] if len(sys.argv) > 2 else "robot_description.urdf"

    rclpy.init()
    node = Node("save_robot_description")
    cli = node.create_client(GetParameters, target + "/get_parameters")
    if not cli.wait_for_service(timeout_sec=10.0):
        print("找不到服务 " + target + "/get_parameters")
        rclpy.shutdown()
        raise SystemExit(1)
    req = GetParameters.Request()
    req.names = ["robot_description"]
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
    if not fut.done() or fut.result() is None:
        print("读取参数超时")
        rclpy.shutdown()
        raise SystemExit(1)
    vals = fut.result().values
    if not vals or not vals[0].string_value:
        print("robot_description 为空")
        rclpy.shutdown()
        raise SystemExit(1)
    with open(out, "w", encoding="utf-8") as f:
        f.write(vals[0].string_value)
    print("已保存：" + out)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
