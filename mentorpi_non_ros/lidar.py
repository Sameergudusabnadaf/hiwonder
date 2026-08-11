import serial
import threading
import time
from config import LIDAR_SERIAL_PORT, LIDAR_BAUDRATE, CANDIDATE_PORTS

class LidarScanner:
    """
    360° LiDAR Driver for MentorPi A1 (Without ROS).
    Parses serial data from the LiDAR and splits readings into 6 spatial sectors.
    Supports automatic serial port and baudrate detection.
    """
    def __init__(self, port=LIDAR_SERIAL_PORT, baudrate=LIDAR_BAUDRATE):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.is_running = False
        self.lock = threading.Lock()
        
        # Scan data dictionary: {angle_degree: distance_mm}
        self.scan_data = {}
        self.thread = None

    def start(self):
        # Create a list of ports starting with self.port followed by candidates
        ports_to_try = [self.port] + [p for p in CANDIDATE_PORTS if p != self.port]
        
        print("[LiDAR] Attempting connection to LiDAR scanner...")
        for p in ports_to_try:
            # Check standard LiDAR baudrates: 230400 (MS200/LD19) and 115200 (RPLiDAR)
            for br in [230400, 115200]:
                try:
                    ser_test = serial.Serial(p, br, timeout=0.1)
                    # Allow buffer to fill slightly
                    time.sleep(0.1)
                    if ser_test.in_waiting >= 47:
                        buffer = ser_test.read(100)
                        # Check for LD19 packet headers: 0x54 followed by 0x2c
                        for i in range(len(buffer) - 1):
                            if buffer[i] == 0x54 and buffer[i+1] == 0x2c:
                                self.ser = ser_test
                                self.port = p
                                self.baudrate = br
                                self.is_running = True
                                self.thread = threading.Thread(target=self._parser_loop, daemon=True)
                                self.thread.start()
                                print(f"[LiDAR] AUTO-DETECTED LiDAR scanner on port: {p} at {br} baud.")
                                return True
                    ser_test.close()
                except Exception:
                    pass

        # Fallback to simulation mode if none respond
        print("[LiDAR Warning] LiDAR scanner not detected on any serial port.")
        print("[LiDAR Warning] Entering SIMULATION mode.")
        self.is_running = False
        return False

    def _parser_loop(self):
        """Reads raw bytes and decodes packets (designed for standard LD19 / RPLiDAR frame packages)."""
        # LD19 packets start with 0x54, 0x2C (packet length). We can decode standard messages.
        while self.is_running and self.ser:
            try:
                # Basic sync and packet parsing
                if self.ser.in_waiting >= 47:
                    header = self.ser.read(1)
                    if header == b'\x54':
                        ver_len = self.ser.read(1)
                        if ver_len == b'\x2c':
                            packet = self.ser.read(45)
                            # Byte structure of standard LD19 LiDAR point frame
                            start_angle = (packet[2] << 8 | packet[1]) / 100.0
                            end_angle = (packet[22] << 8 | packet[21]) / 100.0
                            
                            # Parse 12 data points in this sub-frame packet
                            for i in range(12):
                                offset = 3 + i * 3
                                distance = packet[offset+1] << 8 | packet[offset]
                                # Keep valid distances
                                if distance > 0:
                                    # Linear interpolation of angles across the 12 parsed points
                                    diff = end_angle - start_angle
                                    if diff < 0:
                                        diff += 360
                                    angle = start_angle + (diff / 11) * i
                                    angle = int(angle) % 360
                                    
                                    with self.lock:
                                        self.scan_data[angle] = distance
            except Exception:
                time.sleep(0.01)

    def get_scan(self):
        """Returns snapshot copy of current 360 degree scan dataset."""
        with self.lock:
            return dict(self.scan_data)

    def get_sector_distances(self):
        """
        Divides the 360° scan array into six sectors:
        - Front (335° to 25°)
        - Front-Left (295° to 335°)
        - Front-Right (25° to 65°)
        - Left (245° to 295°)
        - Right (65° to 115°)
        - Rear (115° to 245°)
        Returns dictionary of minimum distance (mm) in each sector.
        """
        scans = self.get_scan()
        sectors = {
            "front": [],
            "front_left": [],
            "front_right": [],
            "left": [],
            "right": [],
            "rear": []
        }

        # Classify each point into its spatial sector
        for angle, distance in scans.items():
            if angle >= 335 or angle < 25:
                sectors["front"].append(distance)
            elif 295 <= angle < 335:
                sectors["front_left"].append(distance)
            elif 25 <= angle < 65:
                sectors["front_right"].append(distance)
            elif 245 <= angle < 295:
                sectors["left"].append(distance)
            elif 65 <= angle < 115:
                sectors["right"].append(distance)
            else:
                sectors["rear"].append(distance)

        # Output min distance for each sector (defaulting to inf if no scan data)
        return {
            sec: min(d_list) if d_list else float('inf')
            for sec, d_list in sectors.items()
        }

    def stop(self):
        self.is_running = False
        if self.thread:
            self.thread.join(timeout=1.0)
        if self.ser:
            self.ser.close()
        print("[LiDAR] Scanner stopped and connection closed.")

if __name__ == "__main__":
    print("[Test] Starting LiDAR Scanner Test...")
    lidar = LidarScanner()
    if lidar.start():
        try:
            for _ in range(15):
                time.sleep(0.5)
                sec_dists = lidar.get_sector_distances()
                print(f"Sectors Min Distance: {sec_dists}")
        finally:
            lidar.stop()
