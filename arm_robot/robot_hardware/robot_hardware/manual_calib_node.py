#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import tkinter as tk
import math

class ManualCalibNode(Node):
    def __init__(self):
        super().__init__('manual_calib_node')
        self.br = TransformBroadcaster(self)
        
        # Giá trị khởi tạo
        self.params = {
            'x': 0.5, 'y': 0.0, 'z': 0.5,
            'R': 0.0, 'P': 0.5, 'Y': 3.14
        }

        self.root = tk.Tk()
        self.root.title("Camera Manual Calibration")
        self.root.geometry("400x450")

        # Tạo thanh trượt
        self.create_slider("X (m)", 'x', -2.0, 2.0)
        self.create_slider("Y (m)", 'y', -2.0, 2.0)
        self.create_slider("Z (m)", 'z', -2.0, 2.0)
        self.create_slider("Roll (rad)", 'R', -3.14, 3.14)
        self.create_slider("Pitch (rad)", 'P', -3.14, 3.14)
        self.create_slider("Yaw (rad)", 'Y', -3.14, 3.14)

        tk.Button(self.root, text="In tọa độ để copy vào URDF", command=self.print_params, bg="#2ecc71").pack(pady=20)

        self.timer = self.create_timer(0.05, self.broadcast_timer_callback)
        
    def create_slider(self, label, param_name, min_v, max_v):
        frame = tk.Frame(self.root)
        frame.pack(fill="x", padx=20, pady=2)
        tk.Label(frame, text=label, width=10).pack(side="left")
        s = tk.Scale(frame, from_=min_v, to=max_v, resolution=0.001, orient="horizontal",
                     command=lambda v: self.update_param(param_name, v))
        s.set(self.params[param_name])
        s.pack(side="right", expand=True, fill="x")

    def update_param(self, name, value):
        self.params[name] = float(value)

    def print_params(self):
        p = self.params
        msg = f'\n<origin xyz="{p["x"]:.4f} {p["y"]:.4f} {p["z"]:.4f}" rpy="{p["R"]:.4f} {p["P"]:.4f} {p["Y"]:.4f}"/>'
        print("-" * 50 + msg + "\n" + "-" * 50)

    def euler_to_quat(self, roll, pitch, yaw):
        """Hàm tự viết để thay thế tf_transformations"""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = [0] * 4
        q[0] = sr * cp * cy - cr * sp * sy
        q[1] = cr * sp * cy + sr * cp * sy
        q[2] = cr * cp * sy - sr * sp * cy
        q[3] = cr * cp * cy + sr * sp * sy
        return q

    def broadcast_timer_callback(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'robot'
        t.child_frame_id = 'camera_link'

        t.transform.translation.x = self.params['x']
        t.transform.translation.y = self.params['y']
        t.transform.translation.z = self.params['z']

        q = self.euler_to_quat(self.params['R'], self.params['P'], self.params['Y'])
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        self.br.sendTransform(t)
        try:
            self.root.update()
        except:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = ManualCalibNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()