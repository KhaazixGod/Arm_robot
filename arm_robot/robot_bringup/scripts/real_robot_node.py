#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import serial
import serial.tools.list_ports
import time
import os
import platform
import traceback

class RealRobotNode(Node):
    def __init__(self):
        super().__init__('real_robot_node')
        
        # --- CẤU HÌNH SERIAL (Tối ưu từ ArmController) ---
        self.baudrate = 115200
        self.timeout = 2.0
        self.serial_conn = None
        self.cache_file = "arm_port.txt"
        self.handshake_req = b"WHO_ARE_YOU\n"
        self.handshake_ack = "I_AM_ESP32_ARM"
        
        # Trạng thái robot (độ): 0,1,2,3 là xoay, 4 là kẹp (60=Mở)
        self.current_angles = {0: 0, 1: 0, 2: 0, 3: 0, 4: 60}
        self.is_connected = False

        # --- KHỞI TẠO KẾT NỐI ---
        self.get_logger().info("Đang quét tìm robot tại các cổng Serial...")
        self.is_connected = self.scan_and_connect()
        
        if not self.is_connected:
            self.get_logger().error("KHÔNG TÌM THẤY ROBOT! Kiểm tra cáp, cổng /dev/ttyACM0 hoặc handshake.")
        
        # --- ROS INTERFACE ---
        self.state_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.cmd_sub = self.create_subscription(JointState, 'joint_commands', self.cmd_callback, 10)
        self.timer = self.create_timer(0.05, self.publish_state) # 20Hz
        
        self.get_logger().info("Node Robot thực đã sẵn sàng.")

    # --- LOGIC ĐIỀU KHIỂN SERIAL (GỘP TỪ ARM_CONTROLLER) ---
    def _test_port(self, port_name):
        try:
            conn = serial.Serial(port_name, self.baudrate, timeout=self.timeout)
            time.sleep(1.5) # Chờ ESP32 reboot
            conn.reset_input_buffer()
            conn.write(self.handshake_req)
            conn.flush()
            response = conn.readline().decode('utf-8', errors='ignore').strip()
            if response == self.handshake_ack:
                self.serial_conn = conn
                return True
            conn.close()
        except Exception as e:
            self.get_logger().warn(f"Cổng {port_name} không phản hồi: {e}")
        return False

    def scan_and_connect(self):
        # 1. Thử cổng cũ trong cache
        if os.path.exists(self.cache_file):
            with open(self.cache_file, "r") as f:
                cached_port = f.read().strip()
            if cached_port and self._test_port(cached_port):
                self.get_logger().info(f"Đã kết nối lại cổng cũ: {cached_port}")
                return True

        # 2. Quét toàn bộ các cổng USB/ACM
        all_ports = serial.tools.list_ports.comports()
        os_name = platform.system()
        for p in all_ports:
            # Lọc cổng theo OS
            is_valid = ("COM" in p.device.upper()) if os_name == "Windows" else ("USB" in p.device or "ACM" in p.device)
            if is_valid:
                self.get_logger().info(f"Đang kiểm tra: {p.device}...")
                if self._test_port(p.device):
                    with open(self.cache_file, "w") as f:
                        f.write(p.device)
                    self.get_logger().info(f"Đã tìm thấy robot tại: {p.device}")
                    return True
        return False

    def move_servos(self, duration_ms, servos):
        if not self.serial_conn or not self.serial_conn.is_open:
            return
        
        # Build command: M <duration> <id>:<angle> ...
        cmd_parts = [f"M {duration_ms}"]
        for s_id, angle in servos.items():
            angle = max(-90, min(90, angle)) # Clamp an toàn
            cmd_parts.append(f"{s_id}:{angle}")
            
        cmd = " ".join(cmd_parts) + "\n"
        try:
            self.serial_conn.write(cmd.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f"Lỗi gửi Serial: {e}")
            self.is_connected = False

    # --- ROS CALLBACKS ---
    def cmd_callback(self, msg):
        if not self.is_connected:
            return
            
        target_angles = {}
        for i, name in enumerate(msg.name):
            pos = msg.position[i]
            if name == 'joint0': target_angles[0] = int(math.degrees(pos))
            elif name == 'joint1': target_angles[1] = int(math.degrees(pos))
            elif name == 'joint2': target_angles[2] = int(math.degrees(pos))
            elif name == 'joint3': target_angles[3] = int(math.degrees(pos))
            elif name == 'left_finger': 
                # Mở (0m) -> 60 độ | Đóng (-0.01m) -> 0 độ
                target_angles[4] = max(0, min(60, int(60 + (pos / 0.01) * 60)))
        
        if target_angles:
            self.move_servos(100, target_angles)
            self.current_angles.update(target_angles)

    def publish_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['joint0', 'joint1', 'joint2', 'joint3', 'left_finger', 'right_finger']
        
        # Độ -> Radian
        j = [math.radians(self.current_angles.get(i, 0)) for i in range(4)]
        # Góc Servo -> Vị trí URDF (60 deg -> 0m | 0 deg -> -0.01m)
        finger_pos = ((self.current_angles.get(4, 60) - 60) / 60.0) * 0.01
        
        msg.position = j + [finger_pos, -finger_pos]
        self.state_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RealRobotNode()
        rclpy.spin(node)
    except Exception:
        traceback.print_exc()
    finally:
        if node and node.serial_conn:
            node.serial_conn.close()
        if node:
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()