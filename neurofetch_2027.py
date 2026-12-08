mkdir -p ~/neurofetch-ros2-vla-cbf

cat << 'EOF' > ~/neurofetch-ros2-vla-cbf/neurofetch_2027.py
import math
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

class NeuroFetch2027(Node):
    def __init__(self):
        super().__init__('neurofetch_2027_node')
        self.viz_pub = self.create_publisher(MarkerArray, '/neurofetch_viz', 10)
        self.cmd_sub = self.create_subscription(String, '/mission_cmd', self.on_command, 10)

        self.rx, self.ry, self.ryaw = -6.0, -6.0, 0.5
        self.arm_lift = 0.2
        self.arm_reach = 0.4
        self.gripper_open = True
        self.held_item = None

        self.objects = {
            "red":    {"name": "red sample",   "pos": np.array([5.5,  5.0]), "color": (0.95, 0.15, 0.15)},
            "blue":   {"name": "blue battery", "pos": np.array([-5.0, 5.5]), "color": (0.15, 0.45, 0.95)},
            "yellow": {"name": "yellow core",  "pos": np.array([6.0, -4.5]), "color": (0.95, 0.85, 0.10)},
        }
        self.zones = {
            "drop":   {"name": "drop zone",     "pos": np.array([0.0,  0.0]),  "color": (0.15, 0.90, 0.35)},
            "charge": {"name": "charging dock", "pos": np.array([-6.5, -6.5]), "color": (0.20, 0.80, 0.95)},
        }
        self.humans = [
            {"pos": np.array([1.0,  3.0]),  "vel": np.array([0.0, -1.3]), "limit": 5.5},
            {"pos": np.array([-2.5, -2.0]), "vel": np.array([1.4,  0.0]), "limit": 5.5},
        ]

        self.mission_queue = [("fetch", "red"), ("deliver", "drop")]
        self.current_thought = "VLA Planner Active: Fetching red sample"
        self.cbf_active = False
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("SUCCESS: NeuroFetch 2027 is LIVE on /neurofetch_viz!")

    def on_command(self, msg):
        text = msg.data.lower()
        target_obj = next((k for k in self.objects if k in text), None)
        target_zone = next((k for k in self.zones if k in text), "drop")
        if "charge" in text or "dock" in text:
            self.mission_queue = [("goto", "charge")]
            self.current_thought = "Mission: Go to Charging Dock"
        elif target_obj:
            self.mission_queue = [("fetch", target_obj), ("deliver", target_zone)]
            self.current_thought = f"Mission: Fetch {target_obj} -> {target_zone}"

    def cbf_safety_filter(self, robot_pos, desired_vel):
        safe_vel = desired_vel.copy()
        self.cbf_active = False
        safe_radius = 1.85
        for h in self.humans:
            diff = robot_pos - h["pos"]
            dist = np.linalg.norm(diff)
            if dist < safe_radius + 1.2:
                normal = diff / (dist + 1e-5)
                approach_speed = -np.dot(safe_vel, normal)
                barrier_margin = dist - safe_radius
                if approach_speed > barrier_margin * 1.5:
                    self.cbf_active = True
                    tangent = np.array([-normal[1], normal[0]])
                    safe_vel = normal * (-barrier_margin * 1.2) + tangent * 1.8
        return safe_vel

    def control_loop(self):
        dt = 0.05
        for h in self.humans:
            h["pos"] += h["vel"] * dt
            if np.linalg.norm(h["pos"]) > h["limit"]:
                h["vel"] *= -1.0

        robot_pos = np.array([self.rx, self.ry])
        desired_vel = np.array([0.0, 0.0])

        if self.mission_queue:
            action, target_key = self.mission_queue[0]
            target_pos = self.objects[target_key]["pos"] if action == "fetch" else self.zones[target_key]["pos"]
            to_target = target_pos - robot_pos
            dist = np.linalg.norm(to_target)

            if dist > 0.85:
                desired_vel = (to_target / dist) * 2.4
                self.arm_lift += (0.25 - self.arm_lift) * 0.1
                self.arm_reach += (0.4 - self.arm_reach) * 0.1
            else:
                if action == "fetch":
                    self.arm_lift += (-0.35 - self.arm_lift) * 0.15
                    self.arm_reach += (0.95 - self.arm_reach) * 0.15
                    if abs(self.arm_reach - 0.95) < 0.08:
                        self.gripper_open = False
                        self.held_item = target_key
                        self.current_thought = f"Grasped {self.objects[target_key]['name']}!"
                        self.mission_queue.pop(0)
                elif action == "deliver":
                    self.arm_lift += (-0.25 - self.arm_lift) * 0.15
                    if self.held_item:
                        self.objects[self.held_item]["pos"] = target_pos + np.random.uniform(-0.4, 0.4, 2)
                        self.held_item = None
                    self.gripper_open = True
                    self.current_thought = "Delivered! Ready for /mission_cmd"
                    self.mission_queue.pop(0)
                elif action == "goto":
                    self.current_thought = "Docked & Charging"
                    self.mission_queue.pop(0)

        safe_vel = self.cbf_safety_filter(robot_pos, desired_vel)
        if np.linalg.norm(safe_vel) > 0.05:
            self.rx += safe_vel[0] * dt
            self.ry += safe_vel[1] * dt
            target_yaw = math.atan2(safe_vel[1], safe_vel[0])
            yaw_diff = (target_yaw - self.ryaw + math.pi) % (2 * math.pi) - math.pi
            self.ryaw += yaw_diff * 0.2

        if self.held_item:
            tip_dist = 0.75 + 0.45 * math.sin(self.arm_reach)
            self.objects[self.held_item]["pos"] = np.array([
                self.rx + math.cos(self.ryaw) * tip_dist,
                self.ry + math.sin(self.ryaw) * tip_dist
            ])
        self.publish_scene()

    def make_marker(self, ns, mid, mtype, pos, yaw, scale, color, text=""):
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, pos)
        m.pose.orientation.z = math.sin(yaw * 0.5)
        m.pose.orientation.w = math.cos(yaw * 0.5)
        m.scale.x, m.scale.y, m.scale.z = map(float, scale)
        m.color.r, m.color.g, m.color.b, m.color.a = map(float, color)
        m.text = text
        return m

    def publish_scene(self):
        arr = MarkerArray()
        cy, sy = math.cos(self.ryaw), math.sin(self.ryaw)

        for i, (k, z) in enumerate(self.zones.items()):
            arr.markers.append(self.make_marker("zones", i, Marker.CYLINDER, (z["pos"][0], z["pos"][1], 0.02), 0, (2.2, 2.2, 0.04), (*z["color"], 0.45)))
            arr.markers.append(self.make_marker("zone_lbl", i, Marker.TEXT_VIEW_FACING, (z["pos"][0], z["pos"][1], 0.4), 0, (0.45, 0.45, 0.45), (1, 1, 1, 0.9), z["name"].upper()))

        for i, (k, obj) in enumerate(self.objects.items()):
            zh = (0.65 + self.arm_lift * 0.4) if self.held_item == k else 0.25
            arr.markers.append(self.make_marker("objects", i, Marker.CUBE, (obj["pos"][0], obj["pos"][1], zh), 0, (0.42, 0.42, 0.42), (*obj["color"], 1.0)))
            arr.markers.append(self.make_marker("obj_lbl", i, Marker.TEXT_VIEW_FACING, (obj["pos"][0], obj["pos"][1], zh + 0.55), 0, (0.35, 0.35, 0.35), (1, 1, 1, 0.85), obj["name"]))

        for i, h in enumerate(self.humans):
            arr.markers.append(self.make_marker("humans", i, Marker.CYLINDER, (h["pos"][0], h["pos"][1], 0.85), 0, (0.55, 0.55, 1.7), (0.95, 0.55, 0.15, 0.95)))
            arr.markers.append(self.make_marker("human_lbl", i, Marker.TEXT_VIEW_FACING, (h["pos"][0], h["pos"][1], 2.0), 0, (0.35, 0.35, 0.35), (1.0, 0.7, 0.3, 0.95), "HUMAN"))

        arr.markers.append(self.make_marker("robot", 0, Marker.CUBE, (self.rx, self.ry, 0.25), self.ryaw, (1.1, 0.8, 0.35), (0.18, 0.20, 0.24, 1.0)))
        shield_color = (1.0, 0.15, 0.25, 0.55) if self.cbf_active else (0.15, 0.85, 0.95, 0.25)
        arr.markers.append(self.make_marker("shield", 1, Marker.CYLINDER, (self.rx, self.ry, 0.05), 0, (2.2, 2.2, 0.03), shield_color))

        bx, by, bz = self.rx + cy*0.25, self.ry + sy*0.25, 0.55
        ex, ey, ez = bx + cy*0.45*math.cos(self.arm_lift), by + sy*0.45*math.cos(self.arm_lift), bz + 0.45*math.sin(self.arm_lift) + 0.25
        arr.markers.append(self.make_marker("arm", 2, Marker.SPHERE, (bx, by, bz), 0, (0.25, 0.25, 0.25), (0.8, 0.8, 0.85, 1.0)))
        arr.markers.append(self.make_marker("arm", 3, Marker.SPHERE, (ex, ey, ez), 0, (0.20, 0.20, 0.20), (0.2, 0.7, 0.95, 1.0)))

        td = 0.75 + 0.45 * math.sin(self.arm_reach)
        tx, ty, tz = self.rx + cy*td, self.ry + sy*td, 0.65 + self.arm_lift*0.4
        gc = (0.2, 0.95, 0.4, 1.0) if self.gripper_open else (0.95, 0.2, 0.3, 1.0)
        arr.markers.append(self.make_marker("arm", 4, Marker.CUBE, (tx, ty, tz), self.ryaw, (0.22, 0.35 if self.gripper_open else 0.18, 0.15), gc))

        hud = f"[CBF SHIELD ACTIVE]\n{self.current_thought}" if self.cbf_active else self.current_thought
        arr.markers.append(self.make_marker("hud", 5, Marker.TEXT_VIEW_FACING, (self.rx, self.ry, 1.65), 0, (0.38, 0.38, 0.38), (0.4, 1.0, 0.6, 1.0), hud))
        self.viz_pub.publish(arr)

def main():
    rclpy.init()
    node = NeuroFetch2027()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
EOF

cat << 'EOF' > ~/neurofetch-ros2-vla-cbf/start_2027.sh
#!/bin/bash
ROS_VER=$(ls /opt/ros | head -n 1)
source /opt/ros/$ROS_VER/setup.bash

export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb

python3 "$(dirname "$0")/neurofetch_2027.py" &
AI_PID=$!
sleep 2

rviz2 -f map
kill $AI_PID 2>/dev/null
EOF

cat << 'EOF' > ~/neurofetch-ros2-vla-cbf/README.md
# NeuroFetch: Embodied AI Mobile Manipulator with Control Barrier Functions (ROS 2)

