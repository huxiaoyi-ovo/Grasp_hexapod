"""Render ROS 2 BtStateArray snapshots in a terminal."""

import sys

import rclpy
from grasp_hexapod_runtime.runner import node_session
from grasp_hexapod_msgs.msg import BtStateArray
from . import hexapod_bt


def snapshot_from_msg(msg):
    """把 BtStateArray msg 转成与 hexapod_bt.snapshot_tree 相同的 dict。"""
    return {
        "tree_name": msg.tree_name,
        "root_status": msg.root_status,
        "mission_status": msg.mission_status,
        "active_phase": msg.active_phase,
        "active_feedback": msg.active_feedback,
        "nodes": [{"name": n.name, "status": n.status, "feedback": n.feedback,
                   "depth": n.depth, "is_leaf": n.is_leaf} for n in msg.nodes],
    }


def render_full(snapshot):
    """头部摘要 + 彩色状态树。"""
    mission = snapshot["mission_status"] or "\u2014"
    lines = [
        "=" * 72,
        "行为树状态  树={}  根={}  任务结果={}".format(
            snapshot["tree_name"], snapshot["root_status"], mission),
        "当前阶段: {}".format(snapshot["active_phase"] or "\u2014"),
    ]
    if snapshot["active_phase"] and snapshot["active_feedback"]:
        lines.append("阶段反馈: {}".format(snapshot["active_feedback"]))
    lines.append("-" * 72)
    lines.append(hexapod_bt.render_ascii_tree(snapshot, colored=True))
    return "\n".join(lines)


def main():
    previous = ""

    def show(msg):
        nonlocal previous
        text = render_full(snapshot_from_msg(msg))
        if text != previous:
            if sys.stdout.isatty():
                sys.stdout.write("\033[2J\033[H")
            print(text, flush=True)
            previous = text

    topic = "grasp_hexapod/bt_state"
    def create():
        return rclpy.create_node("bt_monitor", namespace="/hexapod_sim")

    with node_session(create) as (node, spin):
        node.create_subscription(BtStateArray, topic, show, 5)
        node.get_logger().info("等待 " + node.resolve_topic_name(topic))
        spin()
