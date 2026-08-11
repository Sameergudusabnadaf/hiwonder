from config import SAFE_DISTANCE_FRONT, SAFE_DISTANCE_SIDE, SAFE_DISTANCE_REAR
from lidar import LidarScanner

class ObstacleAvoidanceManager:
    """
    Obstacle Avoidance and Path Selection Engine.
    Uses LiDAR sector ranges to handle safety overrides and choose navigation angles.
    """
    def __init__(self, lidar_scanner: LidarScanner):
        self.lidar = lidar_scanner
        
        # Configurable safety parameters
        self.safe_front = SAFE_DISTANCE_FRONT
        self.safe_side = SAFE_DISTANCE_SIDE
        self.safe_rear = SAFE_DISTANCE_REAR

    def check_safety(self):
        """
        Polls LiDAR sectors and evaluates path safety conditions.
        Returns:
          - is_safe: bool (False if emergency braking is needed)
          - sector_states: dict (True if sector is blocked)
        """
        sec_dists = self.lidar.get_sector_distances()
        
        # Determine blocking states
        states = {
            "front": sec_dists["front"] < self.safe_front,
            "front_left": sec_dists["front_left"] < self.safe_side,
            "front_right": sec_dists["front_right"] < self.safe_side,
            "left": sec_dists["left"] < self.safe_side,
            "right": sec_dists["right"] < self.safe_side,
            "rear": sec_dists["rear"] < self.safe_rear
        }
        
        # Safety brake trigger (Front, Front-Left or Front-Right blocked)
        is_safe = not (states["front"] or states["front_left"] or states["front_right"])
        
        return is_safe, states

    def calculate_avoidance_steering(self):
        """
        Determines a safe escape direction when blocked ahead.
        Scans left/right sectors and returns a target steering angle.
        """
        sec_dists = self.lidar.get_sector_distances()
        
        left_space = min(sec_dists["left"], sec_dists["front_left"])
        right_space = min(sec_dists["right"], sec_dists["front_right"])

        if left_space == float('inf') and right_space == float('inf'):
            # Clear on both sides -> Steer right by default
            return 25
            
        if left_space > right_space:
            # More space on the left -> Steer left (-25 degrees)
            print(f"[Avoidance] Obstacle ahead! Steering left (Space: {left_space:.0f}mm vs {right_space:.0f}mm)")
            return -25
        else:
            # More space on the right -> Steer right (+25 degrees)
            print(f"[Avoidance] Obstacle ahead! Steering right (Space: {right_space:.0f}mm vs {left_space:.0f}mm)")
            return 25

if __name__ == "__main__":
    print("[Test] Obstacle Avoidance Self-Test...")
    lidar = LidarScanner()
    lidar.start()
    avoid = ObstacleAvoidanceManager(lidar)
    try:
        for _ in range(10):
            time_to_wait = 0.5
            safe, states = avoid.check_safety()
            print(f"Safety OK: {safe} | Sector States: {states}")
            time.sleep(time_to_wait)
    finally:
        lidar.stop()
