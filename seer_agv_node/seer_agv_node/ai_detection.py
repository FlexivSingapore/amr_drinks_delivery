import sys
import time
import cv2
import numpy as np
import matplotlib.pyplot as plt
from PIL import Image
from ultralytics import YOLO

from seer_agv_node import db_orders, camera_transform 

CLASS_NAMES = ["__background__", "100_plus", "sprite", "ice_water", "ayataka", "coke", "ice_lemon"]

DRINK_CODE_TO_AI_NAME = {
    "100 Plus": "100_plus",
    "Sprite": "sprite",
    "Ice Mountain Water": "ice_water",
    "Ayatak Green Tea": "ayataka",
    "Coca Cola": "coke",
    "Ice Lemon Tea": "ice_lemon",
}

def map_items_to_ai_names(items):
    return [DRINK_CODE_TO_AI_NAME.get(item, item) for item in items]

model_yolo = YOLO("/home/flexiv_intern/Desktop/fridge_detection/runs/yolov8m-seg-custom/weights/best.pt")

def run_inference_yolo(img):
    """
    Runs YOLOv8 segmentation model on the input image and extracts object detections
    with label, confidence, pixel centroid (from mask), and mask itself.
    """
    start_time = time.time()

    results = model_yolo.predict(source=img, conf=0.5, verbose=False)[0]  # single image
    class_names = model_yolo.names
    detected_items = []

    boxes = results.boxes
    masks = results.masks

    for i, box in enumerate(boxes):
        cls = int(box.cls[0])
        conf = float(box.conf[0])
        label_text = class_names[cls]

        # If masks are available, compute centroid from mask
        if masks is not None:
            mask = masks.data[i].cpu().numpy()  # shape: (H, W)
            ys, xs = np.where(mask)
            if len(xs) == 0 or len(ys) == 0:
                continue  # Skip empty mask
            x_mid = int(xs.mean())
            y_mid = int(ys.mean())
        else:
            # Fall back to bounding box center
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            x_mid = (x1 + x2) // 2
            y_mid = (y1 + y2) // 2
            mask = None

        item = {
            "label": label_text,
            "pixel_midpoint": [x_mid, y_mid],
            "score": conf,
            "mask": mask,
        }

        detected_items.append(item)

    detected_items.sort(key=lambda x: x["score"], reverse=True)
    end_time = time.time()
    print(f"[INFO] YOLO inference complete. Detected {len(detected_items)} items in {end_time - start_time:.3f} s")
    return detected_items

def plot_masks_with_centers(img_np, detected_items):
    plt.figure(figsize=(10, 8))
    img_rgb = cv2.cvtColor(img_np, cv2.COLOR_BGR2RGB)
    plt.imshow(img_rgb)

    # Overlay masks with transparency and colors
    for idx, item in enumerate(detected_items):
        mask = item["mask"]
        if mask is not None:
            # Random color for each mask
            color = np.random.rand(3)
            colored_mask = np.zeros((*mask.shape, 4))  # RGBA
            colored_mask[..., :3] = color
            colored_mask[..., 3] = mask * 0.5  # alpha channel (transparency)
            plt.imshow(colored_mask)

        # Plot center point
        x_mid, y_mid = item["pixel_midpoint"]
        plt.plot(x_mid, y_mid, "ro")  # red dot

        # Label text near center
        plt.text(x_mid + 5, y_mid, f"{item['label']}", color="white", fontsize=9, weight='bold',
                 bbox=dict(facecolor='red', alpha=0.5, pad=1, edgecolor='none'))

    plt.axis("off")
    plt.tight_layout()
    plt.show()

def process_detected_items(detected_items, intrinsics):
    structured = []

    for item in detected_items:
        x_mid, y_mid = item["pixel_midpoint"]
        depth_mm = camera_transform.get_depth_at_pixel(x_mid, y_mid)
        if depth_mm == 0:
            continue

        cam_coords = camera_transform.pixel_to_camera_coords(x_mid, y_mid, depth_mm, intrinsics)

        structured.append({
            "label": item["label"],
            "pixel_midpoint": [x_mid, y_mid],
            "depth": depth_mm / 1000.0,  # meters
            "camera_coords": cam_coords,
            "mask": item.get("mask"),
            "blocking": [],
            "blocked_by": [],
            "is_matched": False,  # initially unmatched
            "score": item["score"],
        })

    return structured

def match_structured_to_orders(structured_items, pending_orders, max_items=5):
    used = set()
    
    for order in pending_orders:
        for item_name in map_items_to_ai_names(order["items"]):
            candidates = [
                (i, item) for i, item in enumerate(structured_items)
                if item["label"] == item_name and not item["is_matched"]
            ]

            if not candidates:
                continue

            # SORT BY CENTER PRIORITY (x closest to 0)
            candidates.sort(key=lambda x: abs(x[1]["depth"]))

            # Step 1: Prefer unblocked
            for i, item in candidates:
                if not item["blocked_by"]:
                    structured_items[i]["is_matched"] = True
                    structured_items[i]["order_id"] = order["id"]
                    structured_items[i]["destination"] = order["destination"]
                    used.add(i)
                    break
            else:
                # Step 2: Prefer blocked by same label matched item
                for i, item in candidates:
                    blocking_matches = [
                        b for b in item["blocked_by"]
                        if any(
                            s["pixel_midpoint"] == b and s["label"] == item_name and s["is_matched"]
                            for s in structured_items
                        )
                    ]
                    if blocking_matches:
                        structured_items[i]["is_matched"] = True
                        structured_items[i]["order_id"] = order["id"]
                        structured_items[i]["destination"] = order["destination"]
                        used.add(i)
                        break
                else:
                    # Step 3: Pick any blocked item if nothing else
                    if candidates:
                        i, item = candidates[0]
                        structured_items[i]["is_matched"] = True
                        structured_items[i]["order_id"] = order["id"]
                        structured_items[i]["destination"] = order["destination"]
                        used.add(i)

            if len(used) >= max_items:
                break
        if len(used) >= max_items:
            break

def detect_occlusions_by_3d_proximity(structured_items, xy_dist_thresh=0.04, z_thresh=0.07):
    matched_items = [item for item in structured_items if item["is_matched"]]

    for i, a in enumerate(matched_items):
        x_a, y_a, z_a = a["camera_coords"]

        for j, b in enumerate(matched_items):
            if i == j:
                continue

            x_b, y_b, z_b = b["camera_coords"]

            xy_dist = np.sqrt((x_a - x_b)**2 + (y_a - y_b)**2)
            if xy_dist > xy_dist_thresh:
                continue

            if z_a + z_thresh < z_b:
                a["blocking"].append(b["pixel_midpoint"])
                b["blocked_by"].append(a["pixel_midpoint"])
            elif z_b + z_thresh < z_a:
                b["blocking"].append(a["pixel_midpoint"])
                a["blocked_by"].append(b["pixel_midpoint"])


def determine_next_pick(structured_items):
    """
    Decide the next can to pick:
    Priority:
    1. Unblocked matched drinks (earliest orders first)
    2. Blocked matched drinks (earliest orders first)
    3. Unmatched blockers that block matched drinks (closest blockers first)
    
    Returns the best pick item (dict) or None if nothing found.
    """

    matched = [item for item in structured_items if item.get("is_matched")]
    unmatched = [item for item in structured_items if not item.get("is_matched")]

    # Group matched items by order_id (assumed increasing order)
    order_groups = {}
    for item in matched:
        oid = item.get("order_id")
        if oid not in order_groups:
            order_groups[oid] = []
        order_groups[oid].append(item)
    sorted_order_ids = sorted(order_groups.keys())

    # 1) Try unblocked matched items by order time
    for oid in sorted_order_ids:
        unblocked = [i for i in order_groups[oid] if not i["blocked_by"]]
        if unblocked:
            # Return first unblocked matched item in earliest order and of highest confidence
            unblocked.sort(key=lambda x: x.get("score", 0), reverse=True)
            return unblocked[0]

    # 2) Try blocked matched items by order time
    for oid in sorted_order_ids:
        blocked = [i for i in order_groups[oid] if i["blocked_by"]]
        if blocked:
            blocked.sort(key=lambda x: x.get("score", 0), reverse=True)
            return blocked[0]

    # 3) No matched drinks available (or all blocked), try to pick unmatched blockers that block matched
    # Find unmatched items blocking any matched items
    blockers = []
    for um in unmatched:
        # Check if this unmatched blocks any matched
        blocks_any_matched = False
        for m in matched:
            if um["pixel_midpoint"] in m["blocked_by"]:
                blocks_any_matched = True
                break
        if blocks_any_matched:
            blockers.append(um)

    if blockers:
        # Sort blockers by depth (closest first) to pick easiest to move
        blockers.sort(key=lambda x: x["depth"])
        return blockers[0]

    # Nothing available to pick
    return None

def run_full_detection_and_get_pick(intrinsics, tcp_pose_base, order_id):
    # Capture image and run YOLO
    color_img = camera_transform.capture_color_frame()
    detected_items = run_inference_yolo(color_img)

    # Get pending orders (needed for matching)
    session = db_orders.SessionLocal()
    pending_orders = db_orders.get_pending_orders(session)
    session.close()

    if not pending_orders:
        print("[INFO] No pending orders found.")
        return None

    # Process detections into structured format
    structured_items = process_detected_items(detected_items, intrinsics)

    # Match items to orders
    match_structured_to_orders(structured_items, pending_orders)

    # Filter items matched to the requested order_id
    matched_for_order = [
        item for item in structured_items 
        if item.get("is_matched") and item.get("order_id") == order_id
    ]

    if not matched_for_order:
        print(f"[INFO] No detected item matched order {order_id}")
        return None

    # Pick the one closest to the center (X = 0)
    matched_for_order.sort(key=lambda item: abs(item["camera_coords"][0]))
    pick = matched_for_order[0]

    # Convert pixel to robot coordinates
    robot_coords = camera_transform.pixel_to_robot_coords(
        pick['pixel_midpoint'][0],
        pick['pixel_midpoint'][1],
        intrinsics,
        tcp_pose_base
    )

    print(f"[INFO] Picked item for order {order_id}: {pick['label']} at robot coords {robot_coords}")
    return robot_coords
        
def test_program(intrinsics, tcp_pose_base):
    img = camera_transform.capture_color_frame()
    detected_items = run_inference_yolo(img=img)
    #plot_masks_with_centers(img, detected_items)
    structured_items = process_detected_items(detected_items, intrinsics)
    pick = structured_items[0]
    robot_coords = camera_transform.pixel_to_robot_coords(pick['pixel_midpoint'][0], 
                                             pick['pixel_midpoint'][1], 
                                             intrinsics, 
                                             tcp_pose_base)
    print(f"Pick coords at {robot_coords}")
    return robot_coords

def main():
    camera_transform.init_camera()
    intrinsics = camera_transform.get_camera_intrinsics()
    tcp_pose_base = [-0.169, 0.362, -0.032, 0.002, 0.910, -0.415, 0.000]
    test_program(intrinsics=intrinsics, tcp_pose_base=tcp_pose_base)

if __name__ == "__main__":
    main()