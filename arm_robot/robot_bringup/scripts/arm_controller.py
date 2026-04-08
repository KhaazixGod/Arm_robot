import serial
import serial.tools.list_ports
import time
import sys
import os
import platform

class ArmController:
    def __init__(self, baudrate=115200, timeout=2.0):
        self.baudrate = baudrate
        self.timeout = timeout
        self.serial_conn = None
        self.cache_file = "arm_port.txt"
        
        # Handshake tokens
        self.handshake_req = b"WHO_ARE_YOU\n"
        self.handshake_ack = "I_AM_ESP32_ARM"

    def _test_port(self, port_name: str) -> bool:
        """Attempts to open a port and perform the handshake."""
        try:
            conn = serial.Serial(port_name, self.baudrate, timeout=self.timeout, write_timeout=self.timeout)
            time.sleep(1.5)  # Wait for ESP32 boot/reset
            conn.reset_input_buffer()
            
            conn.write(self.handshake_req)
            conn.flush()
            
            response = conn.readline().decode('utf-8', errors='ignore').strip()
            
            if response == self.handshake_ack:
                self.serial_conn = conn
                return True
            else:
                conn.close()
                return False
        except Exception as e:
            self._check_permission_error(e, port_name)
            return False

    def scan_and_connect(self) -> bool:
        """
        1. Tries the cached port from file.
        2. If fails, scans specific COM/USB ports, handshakes, and saves the new port.
        """
        # Try cached port first
        if os.path.exists(self.cache_file):
            with open(self.cache_file, "r") as f:
                cached_port = f.read().strip()
            if cached_port:
                print(f"[INFO] Trying cached port: {cached_port}")
                if self._test_port(cached_port):
                    print(f"[SUCCESS] Connected to Arm on {cached_port} (Cached)")
                    return True
                else:
                    print(f"[WARN] Cached port {cached_port} failed or disconnected. Scanning again...")

        # Fallback to scanning
        all_ports = serial.tools.list_ports.comports()
        ports = []
        os_name = platform.system()
        
        for p in all_ports:
            if os_name == "Windows" and "COM" in p.device.upper():
                ports.append(p)
            elif os_name == "Linux" and ("USB" in p.device or "ACM" in p.device):
                ports.append(p)

        if not ports:
            print("[ERROR] No valid USB/COM serial ports found.")
            return False

        print(f"[INFO] Scanning {len(ports)} port(s) for ESP32 Arm...")
        
        for port in ports:
            print(f"  -> Testing {port.device}...")
            if self._test_port(port.device):
                print(f"[SUCCESS] Connected to Arm on {port.device}")
                # Save to cache
                with open(self.cache_file, "w") as f:
                    f.write(port.device)
                return True

        print("[FAILED] ESP32 Arm not found. Please check connection.")
        return False

    def _check_permission_error(self, error: Exception, port: str):
        """Detects and alerts about Ubuntu/Linux dialout permission issues."""
        error_msg = str(error)
        if "Permission denied" in error_msg and platform.system() == "Linux":
            print(f"\n[PERMISSION ERROR] Cannot access {port}.")
            print("To fix this on Ubuntu/Linux, run the following command in your terminal:")
            print("    sudo usermod -a -G dialout $USER")
            print("Then LOG OUT and LOG IN again to apply changes.\n")
            sys.exit(1)

    def move_servos(self, duration_ms: int, servos: dict, wait_for_reply: bool = True) -> str:
        """
        Sends move command.
        Set wait_for_reply=False for continuous streaming/teleop mode.
        """
        if not self.serial_conn or not self.serial_conn.is_open:
            return "ERR: Not connected"
        
        # Build command: M <duration> <id>:<angle> ...
        cmd_parts = [f"M {duration_ms}"]
        for servo_id, angle in servos.items():
            # Hard limit clamp
            angle = max(-90, min(90, angle))
            cmd_parts.append(f"{servo_id}:{angle}")
            
        cmd = " ".join(cmd_parts) + "\n"
        self.serial_conn.write(cmd.encode('utf-8'))
        
        if wait_for_reply:
            return self.serial_conn.readline().decode('utf-8').strip()
        return "SENT"

    def clear_buffer(self):
        """Clears pending serial data (useful after continuous streaming)."""
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.reset_input_buffer()

    def wait_until_done(self):
        """Blocks execution until the arm finishes moving and replies 'DONE'."""
        if not self.serial_conn or not self.serial_conn.is_open:
            return
            
        while True:
            res = self.serial_conn.readline().decode('utf-8').strip()
            if res == "DONE":
                break
            elif res.startswith("ERR"):
                print(f"[WARN] Arm reported error during movement: {res}")
                break

    def get_status(self) -> str:
        """Queries the current PWM microsecond values of the servos."""
        if not self.serial_conn or not self.serial_conn.is_open:
            return "ERR: Not connected"
            
        self.serial_conn.write(b"Q\n")
        return self.serial_conn.readline().decode('utf-8').strip()

    def disconnect(self):
        """Closes the serial connection safely."""
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
            print("[INFO] Disconnected from Arm.")