import torchvision.transforms as T
from typing import Tuple
import pyrealsense2 as rs
import numpy as np
import cv2
import cv2.aruco as aruco
import matplotlib.pyplot as plt

# [INFO] Camera Intrinsics: fx=596.930908203125, fy=596.930908203125, ppx=317.256103515625, ppy=231.46055603027344

pipe = None

def init_camera():
    global pipe
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    pipe.start(cfg)
    
    # Warm-up frames
    for _ in range(30):
        pipe.wait_for_frames()
    #print("[INFO] Camera initialized and warmed up.")

def stop_camera():
    """Stop the RealSense pipeline and release resources."""
    global pipe
    if pipe is not None:
        try:
            pipe.stop()
        except Exception as e:
            print(f"[WARNING] Error stopping camera: {e}")
        finally:
            pipe = None

def capture_color_frame():
    global pipe
    if pipe is None:
        raise RuntimeError("Camera not initialized. Call init_camera() first.")

    frames = pipe.wait_for_frames()
    color_frame = frames.get_color_frame()
    if not color_frame:
        raise RuntimeError("No color frame received.")

    color_image = np.asanyarray(color_frame.get_data())  
    #print("[INFO] Color picture captured.")
    return color_image

def capture_depth_frame():
    global pipe
    if pipe is None:
        raise RuntimeError("Camera not initialized. Call init_camera() first.")

    frames = pipe.wait_for_frames()
    depth_frame = frames.get_depth_frame()

    if not depth_frame:
        raise RuntimeError("No depth frame received.")

    depth_image = np.asanyarray(depth_frame.get_data())  
    #print("[INFO] Depth picture captured.")
    return depth_image

def capture_aligned_frames():
    global pipe, align
    if pipe is None:
        raise RuntimeError("Camera not initialized. Call init_camera() first.")

    frames = pipe.wait_for_frames()
    aligned_frames = align.process(frames)
    color_frame = aligned_frames.get_color_frame()
    depth_frame = aligned_frames.get_depth_frame()

    color_image = np.asanyarray(color_frame.get_data())
    depth_image = np.asanyarray(depth_frame.get_data())
    return color_image, depth_image

def get_camera_intrinsics():
    global pipe
    profile = pipe.get_active_profile()
    depth_stream = profile.get_stream(rs.stream.depth)
    intrinsics = depth_stream.as_video_stream_profile().get_intrinsics()
    #print(f"[INFO] Camera Intrinsics: fx={intrinsics.fx}, fy={intrinsics.fy}, ppx={intrinsics.ppx}, ppy={intrinsics.ppy}")
    return intrinsics

#depth_intrinsics = depth_frame.profile.as_video_stream_profile().intrinsics
#depth_point = rs.rs2_deproject_pixel_to_point(depth_intrinsics, [x, y], depth_mm / 1000.0)  # in meters


def get_depth_at_pixel(x, y):
    depth_image = capture_depth_frame()
    if y >= depth_image.shape[0] or x >= depth_image.shape[1]:
        raise ValueError(f"Pixel ({x}, {y}) out of bounds: image shape {depth_image.shape}")
    
    depth_mm = depth_image[y, x]  # Note: y is row, x is column
    return depth_mm # In millimeters

def pixel_to_camera_coords(x: int, y: int, depth_mm: int, intrinsics) -> Tuple[float, float, float]:
    """
    Convert pixel (x, y) and depth (mm) to camera coordinate system (meters).
    """
    if depth_mm == 0:
        # Depth 0 means invalid measurement
        return None

    X = (x - intrinsics.ppx) * depth_mm / intrinsics.fx
    Y = (y - intrinsics.ppy) * depth_mm / intrinsics.fy
    Z = depth_mm
    print(f"Camera coords at {X},{Y},{Z}")
    # Convert mm to meters
    return (-X / 1000.0, Y / 1000.0, Z / 1000.0)

def get_T_camera_to_tcp() -> np.ndarray:
    camera_translation_tcp = [0.08855, 0.035, 0.0145]  # X, Y, Z in TCP frame (meters)

    # Translation of camera in TCP frame
    translation = np.array(camera_translation_tcp).reshape(3, 1)

    # Rotation of camera wrt TCP
    rotation = np.array([
        [ 0.0,  0.0, -1.0],
        [ 1.0,  0.0,  0.0],
        [ 0.0, -1.0,  0.0],
    ])

    # Homogeneous 4x4 matrix
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = translation[:, 0]

    return T

def camera_to_tcp(x_cam, y_cam, z_cam):
    T = get_T_camera_to_tcp()
    p_cam = np.array([x_cam, y_cam, z_cam, 1.0])
    p_tcp = T @ p_cam
    return p_tcp[:3]

def quat_to_rot(quat):
    """
    Convert quaternion [x, y, z, w] to a 3x3 rotation matrix.
    """
    x, y, z, w = quat
    xx, yy, zz = x*x, y*y, z*z
    xy, xz, yz = x*y, x*z, y*z
    wx, wy, wz = w*x, w*y, w*z

    R = np.array([
        [1 - 2*(yy + zz),     2*(xy - wz),       2*(xz + wy)],
        [2*(xy + wz),         1 - 2*(xx + zz),   2*(yz - wx)],
        [2*(xz - wy),         2*(yz + wx),       1 - 2*(xx + yy)]
    ])
    return R

def tcp_to_base(x_tcp, y_tcp, z_tcp, tcp_pose_base):
    """
    Transform a 3D point in TCP frame to base frame using the given TCP pose (position + quaternion).
    tcp_pose_base: [x, y, z, q_w, q_x, q_y, q_z]
    """
    pos = tcp_pose_base[:3]
    w, x, y, z = tcp_pose_base[3], tcp_pose_base[4], tcp_pose_base[5], tcp_pose_base[6]
    quat = [x, y, z, w]  # reorder to [x, y, z, w]

    # Build transform matrix from TCP to base
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(quat)
    T[:3, 3] = pos

    # Convert point to homogeneous
    p_tcp = np.array([x_tcp, y_tcp, z_tcp, 1.0])
    p_base = T @ p_tcp
    return p_base[:3]

def pixel_to_robot_coords(x, y, intrinsics, tcp_pose_base):
    depth_mm = get_depth_at_pixel(x, y)
    if depth_mm == 0:
        return None

    print(f"Depth = {depth_mm} mm")

    x_cam, y_cam, z_cam = pixel_to_camera_coords(x, y, depth_mm, intrinsics)
    x_tcp, y_tcp, z_tcp = camera_to_tcp(x_cam, y_cam, z_cam)
    x_base, y_base, z_base = tcp_to_base(x_tcp, y_tcp, z_tcp, tcp_pose_base)
    return [x_base, y_base, z_base]
    
def detect_aruco_marker(image, marker_id=0, dictionary=aruco.DICT_4X4_50):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    aruco_dict = aruco.getPredefinedDictionary(dictionary)
    parameters = aruco.DetectorParameters()
    detector = aruco.ArucoDetector(aruco_dict, parameters)

    corners, ids, _ = detector.detectMarkers(gray)

    if ids is not None and marker_id in ids:
        index = np.where(ids == marker_id)[0][0]
        marker_corners = corners[index][0]  # shape (4, 2)

        # Get center pixel (average of 4 corners)
        center = marker_corners.mean(axis=0)
        x_center = int(center[0])
        y_center = int(center[1])
        return x_center, y_center, marker_corners
    else:
        print("[WARN] ArUco marker not found.")
        return None, None, None

def debug_show_aligned(color_image, depth_image):
    depth_colormap = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET)
    blended = cv2.addWeighted(color_image, 0.6, depth_colormap, 0.4, 0)

    plt.figure(figsize=(12,7))
    # OpenCV uses BGR, matplotlib uses RGB
    plt.imshow(cv2.cvtColor(blended, cv2.COLOR_BGR2RGB))
    plt.title("Aligned RGB + Depth")
    plt.axis('off')
    plt.show()

def test_aruco_to_robot_coords(marker_id=0):
    color_image, depth_image = capture_aligned_frames()
    intrinsics = get_camera_intrinsics()
    tcp_pose_base = [-0.169, 0.362, -0.032, 0.002, 0.910, -0.415, 0.000]

    debug_show_aligned(color_image=color_image,depth_image=depth_image)

    # Detect ArUco marker
    x, y, corners = detect_aruco_marker(color_image, marker_id)
    if x is None:
        print("[ERROR] ArUco not detected.")
        return

    print(f"[INFO] ArUco {marker_id} center at pixel ({x}, {y})")

    # Check bounds against depth image shape
    if y >= depth_image.shape[0] or x >= depth_image.shape[1]:
        print(f"[ERROR] Pixel ({x}, {y}) is out of bounds for depth image of shape {depth_image.shape}")
        return

    coords = pixel_to_robot_coords(x, y, intrinsics, tcp_pose_base)
    print(f"[RESULT] ArUco marker {marker_id} in robot base frame: {coords}")

def main():
    init_camera()
    test_aruco_to_robot_coords()

def test_known_transform_case():
    print("=== [STEP TEST] Known Transform Test ===")

    # Dummy input — center pixel with 1 meter depth
    u = 317  # center x pixel
    v = 231  # center y pixel
    depth_mm = 1000  # 1m depth

    # Dummy intrinsics — matches your RealSense intrinsics
    class DummyIntrinsics:
        fx = 596.9309
        fy = 596.9309
        ppx = 317.2561
        ppy = 231.4606

    intr = DummyIntrinsics()

    # STEP 1: pixel → camera coords
    cam_xyz = pixel_to_camera_coords(u, v, depth_mm, intr)
    print("[STEP 1] Camera coords:", cam_xyz)

    # STEP 2: camera → TCP using your actual transform
    tcp_xyz = camera_to_tcp(*cam_xyz)
    print("[STEP 2] TCP coords:", tcp_xyz)

    # STEP 3: TCP → Base 
    #tcp_pose_base = [0.377, -0.429, 0.164, 0.030, 0.713, 0.700, -0.015]
    #tcp_pose_base = [0.725, -0.088, 0.525, 0.717, -0.008, 0.696, 0.030]
    tcp_pose_base = [0.681, -0.109, 0.281, -0.006, -0.001, 1.000, -0.000]
    base_xyz = tcp_to_base(*tcp_xyz, tcp_pose_base)
    print("[STEP 3] Base coords:", base_xyz)

if __name__ == "__main__":
    main()
