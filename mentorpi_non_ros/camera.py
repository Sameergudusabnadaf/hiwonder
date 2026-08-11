import cv2
import threading
import time
from config import CAMERA_INDEX, CAMERA_WIDTH, CAMERA_HEIGHT

class ThreadedCamera:
    """
    Threaded OpenCV Camera reader to optimize processing performance.
    Grabs the latest frame asynchronously to avoid buffer lag.
    """
    def __init__(self, camera_idx=CAMERA_INDEX, width=CAMERA_WIDTH, height=CAMERA_HEIGHT):
        self.camera_idx = camera_idx
        self.width = width
        self.height = height
        
        self.cap = None
        self.frame = None
        self.is_running = False
        self.lock = threading.Lock()
        self.thread = None

    def start(self):
        self.cap = cv2.VideoCapture(self.camera_idx)
        if not self.cap.isOpened():
            print(f"[Camera Error] Cannot open camera index {self.camera_idx}")
            return False

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        
        # Warmup frame
        ret, self.frame = self.cap.read()
        self.is_running = True
        
        self.thread = threading.Thread(target=self._update_frame, daemon=True)
        self.thread.start()
        print(f"[Camera] Threaded stream started at index {self.camera_idx}")
        return True

    def _update_frame(self):
        while self.is_running:
            ret, frame = self.cap.read()
            if ret:
                with self.lock:
                    self.frame = frame
            time.sleep(0.01)

    def get_frame(self):
        """Returns the latest frame captured by the thread."""
        with self.lock:
            if self.frame is not None:
                return self.frame.copy()
            return None

    def stop(self):
        self.is_running = False
        if self.thread:
            self.thread.join(timeout=1.0)
        if self.cap:
            self.cap.release()
        print("[Camera] Stream stopped and released.")

if __name__ == "__main__":
    print("[Test] Starting Camera Test...")
    cam = ThreadedCamera()
    if cam.start():
        try:
            for _ in range(50):
                frame = cam.get_frame()
                if frame is not None:
                    print(f"Captured frame shape: {frame.shape}")
                time.sleep(0.1)
        finally:
            cam.stop()
