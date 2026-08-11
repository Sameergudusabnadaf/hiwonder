import cv2
import numpy as np
from config import LANE_HSV_LOWER, LANE_HSV_UPPER, ROI_START_Y, ROI_END_Y, CAMERA_WIDTH, CAMERA_HEIGHT

class LaneDetector:
    """
    OpenCV Lane and Track Detection Module.
    Extracts lane center offsets and projects visual trajectory lines.
    """
    def __init__(self, lower_hsv=LANE_HSV_LOWER, upper_hsv=LANE_HSV_UPPER):
        self.lower_hsv = np.array(lower_hsv, dtype=np.uint8)
        self.upper_hsv = np.array(upper_hsv, dtype=np.uint8)
        
        self.frame_width = CAMERA_WIDTH
        self.frame_height = CAMERA_HEIGHT
        self.center_x = self.frame_width // 2

    def process_frame(self, frame):
        """
        Analyzes a single camera frame to calculate steering offset.
        Returns:
          - error_px: int (Pixel deviation from center, negative = left, positive = right)
          - output_frame: image (annotated frame for user display)
        """
        if frame is None:
            return 0, None

        # Resize to standard analysis resolution
        frame = cv2.resize(frame, (self.frame_width, self.frame_height))
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Color Threshold Masking
        mask = cv2.inRange(hsv, self.lower_hsv, self.upper_hsv)
        
        # Apply Region of Interest (ROI) mask
        roi_mask = np.zeros_like(mask)
        y_start = int(self.frame_height * ROI_START_Y)
        y_end = int(self.frame_height * ROI_END_Y)
        roi_mask[y_start:y_end, :] = 255
        
        masked_image = cv2.bitwise_and(mask, roi_mask)

        # Clean noise via erosion/dilation
        kernel = np.ones((5, 5), np.uint8)
        cleaned = cv2.morphologyEx(masked_image, cv2.MORPH_OPEN, kernel)

        # Find Contours of the lane/line
        contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        error_px = 0
        annotated_frame = frame.copy()

        # Draw ROI Boundary lines
        cv2.line(annotated_frame, (0, y_start), (self.frame_width, y_start), (255, 255, 0), 1)
        cv2.line(annotated_frame, (0, y_end), (self.frame_width, y_end), (255, 255, 0), 1)

        if contours:
            # Select largest contour (the lane line)
            largest_contour = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest_contour) > 200:
                M = cv2.moments(largest_contour)
                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    
                    # Calculate tracking offset error
                    error_px = cx - self.center_x
                    
                    # Draw target markers
                    cv2.circle(annotated_frame, (cx, cy), 8, (0, 0, 255), -1)
                    cv2.line(annotated_frame, (self.center_x, cy), (cx, cy), (0, 255, 0), 2)
                    cv2.putText(annotated_frame, f"Error: {error_px}px", (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        else:
            # No lane detected
            cv2.putText(annotated_frame, "LANE LOST", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # Draw vehicle center line reference
        cv2.line(annotated_frame, (self.center_x, 0), (self.center_x, self.frame_height), (255, 0, 0), 1)

        return error_px, annotated_frame

if __name__ == "__main__":
    from camera import ThreadedCamera
    import time
    
    print("[Test] Starting Lane Detector Visual Test...")
    cam = ThreadedCamera()
    detector = LaneDetector()
    
    if cam.start():
        try:
            while True:
                frame = cam.get_frame()
                if frame is not None:
                    err, out = detector.process_frame(frame)
                    cv2.imshow("Lane Detection View", out)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        break
                time.sleep(0.03)
        finally:
            cam.stop()
            cv2.destroyAllWindows()
