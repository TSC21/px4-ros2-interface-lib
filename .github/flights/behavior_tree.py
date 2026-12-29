# apt: ros-jazzy-py-trees-ros
"""A behavior tree (py_trees_ros) flies with the actions: takeoff, go_to, land. A second tree cancels a go_to"""
from common import *
import py_trees, py_trees_ros
from px4_ros2_sdk_interfaces.action import GoTo, Land, Takeoff

rclpy.init(); px, server = Px4(), Server(); pilot("mode ext1"); time.sleep(1)
def leaf(kind, name, **goal): return py_trees_ros.action_clients.FromConstant(name=name, action_type=kind, action_name=name, action_goal=kind.Goal(**goal))
def run(root, seconds, stop=lambda: False):
    """Ticks the tree 10 times per second until it is done"""
    global node; node = rclpy.create_node("tree" + str(int(time.time()))); tree = py_trees_ros.trees.BehaviourTree(root); tree.setup(node=node, timeout=15.0); t = time.time()
    while time.time() - t < seconds:
        tree.tick(); rclpy.spin_once(node, timeout_sec=0.1)
        if root.status != py_trees.common.Status.RUNNING or stop(): break
    log(f"      tree {root.name}: {root.status} after {time.time() - t:.1f} s at {px.pos}"); s = root.status; return s, tree

s, _ = run(py_trees.composites.Sequence("fly", True, [leaf(Takeoff, "takeoff", height=4.0), leaf(GoTo, "go_to", north=8.0, up=5.0)]), 60)
check("takeoff and go_to", s == py_trees.common.Status.SUCCESS and abs(px.pos[0] - 8) < 1, str(px.pos))
s, tree = run(leaf(GoTo, "go_to", north=100.0, up=5.0), 60, lambda: px.pos[0] > 15); tree.interrupt(); tree.root.stop(py_trees.common.Status.INVALID)
for _ in range(60): rclpy.spin_once(node, timeout_sec=0.1)
check("a tree that is interrupted cancels the goal", px.speed < 0.3 and px.pos[0] < 60 and px.mode == "EXTERNAL1", f"{px.pos} {px.speed:.2f} m/s")
s, _ = run(leaf(Land, "land"), 60); check("land", s == py_trees.common.Status.SUCCESS and not px.armed)
finish()
