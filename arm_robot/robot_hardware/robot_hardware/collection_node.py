#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Image
import math
import numpy as np
import time
import cv2
import json
import os
import tkinter as tk
from tkinter import messagebox
from datetime import datetime
from scipy.optimize import minimize
from cv_bridge import CvBridge
import threading
import queue

# --- BỘ GIẢI IK ---
class VerticalIKSolver:
    def __init__(self):
        self.Z_BASE = 77.0
        self.L_UPPER = 85.0
        self.OFFSET_Z = 35.0
        self.OFFSET_X = 82.0
        self.L_GRIP = 32.0
        
    def forward_kinematics(self, q0, q1, q2, calib_offset=0):
        q3 = q1 + q2 - 90 + calib_offset
        t = np.radians([q0, q1, q2, q3])
        theta0, theta1, theta2, theta3 = t[0], t[1], t[2], t[3]
        theta12 = theta1 + theta2
        theta123 = theta1 + theta2 - theta3
        r2 = self.L_UPPER * np.sin(theta1)
        z2 = self.Z_BASE + self.L_UPPER * np.cos(theta1)
        r3 = r2 + self.OFFSET_Z * np.sin(theta12) + self.OFFSET_X * np.cos(theta12)
        z3 = z2 + self.OFFSET_Z * np.cos(theta12) - self.OFFSET_X * np.sin(theta12)
        r_end = r3 + self.L_GRIP * np.cos(theta123)
        z_end = z3 - self.L_GRIP * np.sin(theta123)
        return np.array([r_end * np.cos(theta0), r_end * np.sin(theta0), z_end]), q3

    def inverse_kinematics(self, target_xyz, current_q, calib_offset=0):
        def objective(q_vars):
            pos, q3 = self.forward_kinematics(q_vars[0], q_vars[1], q_vars[2], calib_offset)
            dist = np.linalg.norm(pos - np.array(target_xyz))
            penalty = 0
            if q3 > 90: penalty = (q3 - 90)**2 * 100
            elif q3 < -90: penalty = (-90 - q3)**2 * 100
            return dist + penalty
        bounds = [(-90, 90), (-90, 90), (-90, 90)]
        res = minimize(objective, current_q[:3], bounds=bounds, method='SLSQP', tol=1e-3)
        if res.success or res.fun < 3.0:
            best_q = np.round(res.x).astype(int)
            _, best_q3 = self.forward_kinematics(best_q[0], best_q[1], best_q[2], calib_offset)
            return [best_q[0], best_q[1], best_q[2], int(np.round(best_q3))], res.fun
        return None, res.fun

class CollectionNode(Node):
    def __init__(self):
        super().__init__('collection_node')
        
        self.GRIPPER_SAFE_OPEN = 50 
        self.GRIPPER_CLOSED = 0     
        
        self.declare_parameter('dataset_dir', 'dataset')
        self.dataset_path = self.get_parameter('dataset_dir').get_parameter_value().string_value
        os.makedirs(self.dataset_path, exist_ok=True)

        self.ik = VerticalIKSolver()
        self.bridge = CvBridge()
        self.latest_frame = None
        
        self.cmd_pub = self.create_publisher(JointState, 'joint_commands', 10)
        self.image_sub = self.create_subscription(Image, '/camera/camera/color/image_raw', self.image_callback, 10)
        
        self.current_angles = [0, 0, 0, 0, self.GRIPPER_CLOSED] 
        self.is_recording = False
        self.episode_data = []
        self.video_writer = None

        self.ui_queue = queue.Queue()

        self.setup_ui()

    def setup_ui(self):
        self.root = tk.Tk()
        self.root.title("Data Collection - Auto Pipeline")
        self.root.geometry("450x700")

        tk.Label(self.root, text="Task Prompt:", font=('Arial', 10, 'bold')).pack(pady=(10, 0))
        self.ent_prompt = tk.Entry(self.root, width=50)
        self.ent_prompt.insert(0, "Pick up the object and place it to destination")
        self.ent_prompt.pack(pady=5)

        # TARGET
        f_target = tk.LabelFrame(self.root, text="TARGET (Điểm Gắp - mm)", padx=10, pady=5)
        f_target.pack(fill="x", padx=20, pady=5)
        self.t_x = tk.Entry(f_target, width=8); self.t_x.insert(0, "120"); self.t_x.pack(side="left", padx=5)
        self.t_y = tk.Entry(f_target, width=8); self.t_y.insert(0, "0"); self.t_y.pack(side="left", padx=5)
        self.t_z = tk.Entry(f_target, width=8); self.t_z.insert(0, "20"); self.t_z.pack(side="left", padx=5)

        # DESTINATION
        f_dest = tk.LabelFrame(self.root, text="DESTINATION (Điểm Thả - mm)", padx=10, pady=5)
        f_dest.pack(fill="x", padx=20, pady=5)
        self.d_x = tk.Entry(f_dest, width=8); self.d_x.insert(0, "80"); self.d_x.pack(side="left", padx=5)
        self.d_y = tk.Entry(f_dest, width=8); self.d_y.insert(0, "-100"); self.d_y.pack(side="left", padx=5)
        self.d_z = tk.Entry(f_dest, width=8); self.d_z.insert(0, "20"); self.d_z.pack(side="left", padx=5)

        # SETTINGS
        f_set = tk.Frame(self.root)
        f_set.pack(fill="x", padx=20, pady=5)
        tk.Label(f_set, text="Z-Offset (Nâng lên mm):").pack(side="left")
        self.ent_offset = tk.Entry(f_set, width=10); self.ent_offset.insert(0, "50")
        self.ent_offset.pack(side="left", padx=10)

        # PIPELINE CONTROLS
        f_rec = tk.LabelFrame(self.root, text="AUTO PIPELINE", padx=10, pady=10, fg="blue")
        f_rec.pack(fill="x", padx=20, pady=10)
        self.lbl_status = tk.Label(f_rec, text="Trạng thái: SẴN SÀNG", font=('Arial', 10, 'bold'))
        self.lbl_status.pack(pady=5)
        
        tk.Button(f_rec, text="▶ BẮT ĐẦU AUTO EPISODE", command=self.start_auto_thread, bg="#e74c3c", fg="white", font=('Arial', 12, 'bold'), height=2).pack(fill="x", pady=5)
        tk.Button(self.root, text="🏠 VỀ ĐIỂM 0 (HOME)", command=self.start_home_thread, bg="#f39c12", fg="white", font=('Arial', 10, 'bold')).pack(fill="x", padx=20, pady=5)

        self.process_ui_queue()

    def process_ui_queue(self):
        """Xử lý queue an toàn trong Main Thread"""
        try:
            while True:
                msg = self.ui_queue.get_nowait()
                if msg.get('action') == 'ask_save':
                    self.ask_save_episode()
                else:
                    self.lbl_status.config(text=msg['text'], fg=msg['color'])
        except queue.Empty:
            pass
        finally:
            self.root.after(100, self.process_ui_queue)

    def update_ui_status(self, text, color):
        self.ui_queue.put({'text': text, 'color': color})

    def get_xyz(self, ex, ey, ez):
        return [float(ex.get()), float(ey.get()), float(ez.get())]

    def image_callback(self, msg):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except: pass

    def record_step(self, next_angles, prompt_text):
        if not self.is_recording or self.latest_frame is None: return
        if self.video_writer: self.video_writer.write(self.latest_frame)
        
        self.episode_data.append({
            "prompt": prompt_text,
            "state": {str(k): int(v) for k, v in enumerate(self.current_angles)},
            "action": {str(k): int(next_angles.get(k, self.current_angles[k])) for k in range(5)}
        })

    def send_cmd(self, angles_dict):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint0', 'joint1', 'joint2', 'joint3', 'left_finger']
        
        q = [0.0] * 5
        q[0] = math.radians(angles_dict.get(0, self.current_angles[0]))
        q[1] = math.radians(angles_dict.get(1, self.current_angles[1])) 
        q[2] = math.radians(angles_dict.get(2, self.current_angles[2])) 
        q[3] = math.radians(angles_dict.get(3, self.current_angles[3]))
        
        grip = angles_dict.get(4, self.current_angles[4])
        q[4] = ((grip - 60) / 60.0) * 0.01 
        
        msg.position = q
        self.cmd_pub.publish(msg)

    def move_to_xyz(self, xyz, prompt_text=""):
        angles, _ = self.ik.inverse_kinematics(xyz, self.current_angles[:4])
        if angles is None: 
            self.get_logger().warn(f"Lỗi giải IK tại: {xyz}")
            return False
        
        steps = 40  
        start_q = list(self.current_angles[:4])
        for s in range(1, steps + 1):
            interp = {i: int(start_q[i] + (angles[i] - start_q[i]) * (s/steps)) for i in range(4)}
            interp[4] = self.current_angles[4]
            self.record_step(interp, prompt_text)
            self.send_cmd(interp)
            for i in range(4): self.current_angles[i] = interp[i]
            time.sleep(0.05)
        return True

    def set_gripper(self, closed, prompt_text=""):
        target = self.GRIPPER_CLOSED if closed else self.GRIPPER_SAFE_OPEN
        start = self.current_angles[4]
        steps = 15
        for s in range(1, steps + 1):
            val = int(start + (target - start) * (s/steps))
            cmd = {4: val}
            self.record_step(cmd, prompt_text)
            self.send_cmd(cmd)
            self.current_angles[4] = val
            time.sleep(0.05)
        return True

    def start_home_thread(self):
        threading.Thread(target=self.go_home_task, daemon=True).start()

    def go_home_task(self):
        self.update_ui_status("ĐANG VỀ ĐIỂM 0...", "#f39c12")
        target_angles = {0: 0, 1: 0, 2: 0, 3: 0, 4: self.GRIPPER_CLOSED}
        steps = 40 
        start_q = list(self.current_angles)
        for s in range(1, steps + 1):
            interp = {i: int(start_q[i] + (target_angles[i] - start_q[i]) * (s/steps)) for i in range(5)}
            self.send_cmd(interp)
            for i in range(5): self.current_angles[i] = interp[i]
            time.sleep(0.05)
        self.update_ui_status("ĐÃ VỀ HOME", "green")

    def start_auto_thread(self):
        if self.latest_frame is None:
            self.lbl_status.config(text="LỖI: Chưa có ảnh Camera!", fg="red")
            return

        try:
            tx, ty, tz = self.get_xyz(self.t_x, self.t_y, self.t_z)
            dx, dy, dz = self.get_xyz(self.d_x, self.d_y, self.d_z)
            offset = float(self.ent_offset.get())
            prompt_text = self.ent_prompt.get()
        except ValueError:
            self.lbl_status.config(text="LỖI: Tọa độ nhập sai!", fg="red")
            return

        threading.Thread(target=self.run_auto_episode, args=(tx, ty, tz, dx, dy, dz, offset, prompt_text), daemon=True).start()

    def run_auto_episode(self, tx, ty, tz, dx, dy, dz, offset, prompt_text):
        # 1. INIT TEMP RECORDING
        self.is_recording = True
        self.episode_data = []
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        
        self.temp_v_path = f"{self.dataset_path}/temp_vid.mp4"
        self.final_v_path = f"{self.dataset_path}/episode_{ts}.mp4"
        self.final_j_path = f"{self.dataset_path}/episode_{ts}.json"
        
        h, w = self.latest_frame.shape[:2]
        self.video_writer = cv2.VideoWriter(self.temp_v_path, cv2.VideoWriter_fourcc(*'mp4v'), 20.0, (w, h))
        self.update_ui_status("ĐANG THU THẬP DỮ LIỆU...", "red")

        # 2. PIPELINE PICK & PLACE
        self.move_to_xyz([tx, ty, tz + offset], prompt_text)
        self.set_gripper(False, prompt_text)
        self.move_to_xyz([tx, ty, tz], prompt_text)
        self.set_gripper(True, prompt_text)
        self.move_to_xyz([tx, ty, tz + offset], prompt_text)
        
        self.move_to_xyz([dx, dy, dz + offset], prompt_text)
        self.move_to_xyz([dx, dy, dz], prompt_text)
        self.set_gripper(False, prompt_text)
        self.move_to_xyz([dx, dy, dz + offset], prompt_text)
        
        # 3. KẾT THÚC PIPELINE VÀ DỪNG QUAY
        self.is_recording = False
        if self.video_writer: self.video_writer.release()
        
        # Yêu cầu gọi Popup từ Main Thread thông qua Queue an toàn
        self.ui_queue.put({'action': 'ask_save'})

    def ask_save_episode(self):
        """Hàm xử lý popup trên Main Thread do process_ui_queue kích hoạt"""
        result = messagebox.askyesno("Xác nhận lưu", "Quy trình đã hoàn tất.\nBạn có muốn LƯU episode này không?")
        
        if result:
            os.rename(self.temp_v_path, self.final_v_path)
            with open(self.final_j_path, "w") as f: 
                json.dump(self.episode_data, f, indent=4)
            self.lbl_status.config(text=f"ĐÃ LƯU: {len(self.episode_data)} frames", fg="green")
        else:
            if os.path.exists(self.temp_v_path):
                os.remove(self.temp_v_path)
            self.lbl_status.config(text="ĐÃ HỦY BỎ EPISODE", fg="red")
            
        self.start_home_thread()

def main(args=None):
    rclpy.init(args=args)
    node = CollectionNode()
    try:
        while rclpy.ok():
            try:
                node.root.update()
            except tk.TclError:
                break # Thoát vòng lặp khi cửa sổ Tkinter bị đóng
            rclpy.spin_once(node, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): # Kiểm tra an toàn chống shutdown 2 lần
            rclpy.shutdown()

if __name__ == '__main__':
    main()