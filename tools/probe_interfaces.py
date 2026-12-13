#!/usr/bin/env python3
"""Assert live MoveIt and controller rejection behavior while the workcell is idle."""

import json

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.srv import GetStateValidity
import rclpy
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint


def wait(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=6)
    if not future.done() or future.result() is None:
        raise RuntimeError("Timed out on ROS interface probe")
    return future.result()


def main():
    rclpy.init()
    node = rclpy.create_node("probe_workcell_interfaces")
    try:
        client = node.create_client(GetStateValidity, "/check_state_validity")
        if not client.wait_for_service(timeout_sec=6):
            raise RuntimeError("MoveIt state check is unavailable")
        report = {}
        for name, q in [
            ("home", [0., -.9, 1.7, 0., -.8, 0.]),
            ("table_intersection", [0., .8, 0., 0., 0., 0.]),
        ]:
            request = GetStateValidity.Request(group_name="arm")
            request.robot_state.joint_state.name = [f"joint_{i}" for i in range(1, 7)]
            request.robot_state.joint_state.position = q
            request.robot_state.is_diff = True
            state = wait(node, client.call_async(request))
            report[name] = {"valid": state.valid, "contacts": [
                [contact.contact_body_1, contact.contact_body_2] for contact in state.contacts
            ]}
        controller = ActionClient(
            node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory",
        )
        if not controller.wait_for_server(timeout_sec=6):
            raise RuntimeError("Arm action server is unavailable")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["not_an_arm_joint"]
        goal.trajectory.points = [
            JointTrajectoryPoint(positions=[0.0], time_from_start=Duration(nanosec=250_000_000))
        ]
        handle = wait(node, controller.send_goal_async(goal))
        report["invalid_joint_accepted"] = handle.accepted
        print(json.dumps(report, indent=2))
        if (
            not report["home"]["valid"]
            or report["table_intersection"]["valid"]
            or not any("table" in pair for pair in report["table_intersection"]["contacts"])
            or report["invalid_joint_accepted"]
        ):
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
