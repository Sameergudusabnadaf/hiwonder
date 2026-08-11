import cv2

def scan_camera_indices(max_to_check=5):
    print("=" * 60)
    print("        OPENCV CAMERA INDEX SCANNER        ")
    print("=" * 60)
    print(f"Checking camera indices from 0 to {max_to_check}...\n")
    
    working_indices = []
    
    for idx in range(max_to_check + 1):
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            width = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
            height = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
            print(f"[FOUND] Index {idx} is WORKING! Default Resolution: {int(width)}x{int(height)}")
            working_indices.append(idx)
            cap.release()
        else:
            print(f"[INFO] Index {idx} is not available.")
            
    print("\n" + "=" * 60)
    if working_indices:
        print(f"Working camera indices: {working_indices}")
        print("Please update CAMERA_INDEX in config.py with your external USB camera index.")
    else:
        print("No working cameras detected! Verify USB cables and drivers.")
    print("=" * 60)

if __name__ == "__main__":
    scan_camera_indices()
