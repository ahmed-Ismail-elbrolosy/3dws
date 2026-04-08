import cv2
import cv2.aruco as aruco
import os
import shutil
from datetime import datetime
from glob import glob

# ==========================================
# CONFIGURATION
# ==========================================
BASE_DATASET_DIR = r"/home/som3a-station/prjs/ROV/3d_ws/rtab/StereoCamTest"
VALIDATED_DIR = os.path.join(BASE_DATASET_DIR, "validated")
CALIBRATION_OUTPUT_DIR = BASE_DATASET_DIR
SOURCE_FRAMES_DIRS = [
    os.path.join(BASE_DATASET_DIR, "WIN_20251220_20_07_41_Pro", "frames"),
    os.path.join(BASE_DATASET_DIR, "WIN_20251220_20_38_17_Pro", "frames"),
    os.path.join(BASE_DATASET_DIR, "WIN_20251220_20_44_45_Pro", "frames"),
]

# Board dimensions from our previous setup
SQUARES_X = 9
SQUARES_Y = 6
CHECKER_SIZE_M = 0.040  # 40mm
MARKER_SIZE_M = 0.030   # 30mm

# Detection and stereo settings
MIN_CHARUCO_CORNERS = 6
STEREO_SIDE_FOR_CALIBRATION = "left"  # "left" or "right"
ASK_BEFORE_CALIBRATION = True
VERBOSE_FRAME_LOG = True
DETECTION_IMAGE_MODE = "auto"  # "auto", "color", "gray", "green"

# ==========================================

def get_charuco_setup():
    """Sets up the ChArUco board and detector using the 4x4 dictionary."""
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
    
    board = aruco.CharucoBoard(
        (SQUARES_X, SQUARES_Y), 
        CHECKER_SIZE_M, 
        MARKER_SIZE_M, 
        dictionary
    )
    board.setLegacyPattern(True)
    # Optional: We can add the subpixel refinement parameters here if needed,
    # but the default CharucoDetector is usually highly accurate.
    detector = aruco.CharucoDetector(board)
    return board, detector

def find_frames_directories(frames_dirs):
    """Returns only existing, explicitly configured frames directories."""
    valid_dirs = []
    for frames_dir in frames_dirs:
        if os.path.isdir(frames_dir):
            valid_dirs.append(frames_dir)
        else:
            print(f"Skipping missing frames directory: {frames_dir}")
    return valid_dirs


def extract_calibration_view(img, stereo_side):
    """Returns one camera image from an SBS frame by splitting exactly at width/2."""
    _, width = img.shape[:2]
    half = width // 2
    if stereo_side == "left":
        return img[:, :half]
    return img[:, half:]


def unique_target_path(target_path):
    """Avoids overwriting by adding an incrementing suffix when needed."""
    if not os.path.exists(target_path):
        return target_path

    base, ext = os.path.splitext(target_path)
    index = 1
    while True:
        candidate = f"{base}_{index}{ext}"
        if not os.path.exists(candidate):
            return candidate
        index += 1


def get_detection_candidates(view):
    """Builds candidate inputs for board detection based on configured mode."""
    gray = cv2.cvtColor(view, cv2.COLOR_BGR2GRAY)
    green = view[:, :, 1]

    if DETECTION_IMAGE_MODE == "color":
        return [("color", view)]
    if DETECTION_IMAGE_MODE == "gray":
        return [("gray", gray)]
    if DETECTION_IMAGE_MODE == "green":
        return [("green", green)]

    # auto mode
    return [("color", view), ("gray", gray), ("green", green)]


def detect_best_charuco(view, detector):
    """Runs detection on candidate images and returns the best result."""
    best_result = None
    best_key = (-1, -1)

    for mode_name, candidate in get_detection_candidates(view):
        charuco_corners, charuco_ids, marker_corners, marker_ids = detector.detectBoard(candidate)
        marker_count = 0 if marker_ids is None else len(marker_ids)
        charuco_count = 0 if charuco_ids is None else len(charuco_ids)
        score_key = (charuco_count, marker_count)

        if score_key > best_key:
            best_key = score_key
            best_result = {
                "mode": mode_name,
                "charuco_corners": charuco_corners,
                "charuco_ids": charuco_ids,
                "marker_corners": marker_corners,
                "marker_ids": marker_ids,
                "charuco_count": charuco_count,
                "marker_count": marker_count,
            }

    return best_result


def evaluate_charuco_frame(view, detector):
    """Returns accept flag, reason string, counts, best mode and best detection payload."""
    detection = detect_best_charuco(view, detector)

    charuco_count = detection["charuco_count"]
    marker_count = detection["marker_count"]
    mode_name = detection["mode"]

    if marker_count == 0:
        return False, "no_aruco_markers", charuco_count, marker_count, mode_name, detection
    if marker_count < 2 and charuco_count == 0:
        return False, "too_few_markers_for_charuco", charuco_count, marker_count, mode_name, detection
    if charuco_count == 0:
        return False, "no_charuco_corners", charuco_count, marker_count, mode_name, detection
    if charuco_count < MIN_CHARUCO_CORNERS:
        return False, f"too_few_charuco_corners({charuco_count}<{MIN_CHARUCO_CORNERS})", charuco_count, marker_count, mode_name, detection

    return True, "accepted", charuco_count, marker_count, mode_name, detection


def collect_and_move_valid_frames(frames_dirs, detector):
    """Scans all frames folders, keeps suitable PNG frames, and moves them to validated."""
    os.makedirs(VALIDATED_DIR, exist_ok=True)

    moved_count = 0
    rejected_count = 0
    unreadable_count = 0
    total_count = 0
    reason_counts = {}

    for frames_dir in frames_dirs:
        png_paths = sorted(glob(os.path.join(frames_dir, "*.png")))
        print(f"\nScanning {frames_dir} ({len(png_paths)} .png files)")

        session_name = os.path.basename(os.path.dirname(frames_dir))

        for src_path in png_paths:
            file_name = os.path.basename(src_path)
            total_count += 1
            img = cv2.imread(src_path)
            if img is None:
                unreadable_count += 1
                reason_counts["unreadable_image"] = reason_counts.get("unreadable_image", 0) + 1
                if VERBOSE_FRAME_LOG:
                    print(f"[REJECT] {file_name} | reason=unreadable_image")
                continue

            view = extract_calibration_view(img, STEREO_SIDE_FOR_CALIBRATION)
            accepted, reason, charuco_count, marker_count, mode_name, _ = evaluate_charuco_frame(view, detector)

            if not accepted:
                rejected_count += 1
                reason_counts[reason] = reason_counts.get(reason, 0) + 1
                if VERBOSE_FRAME_LOG:
                    print(
                        f"[REJECT] {file_name} | reason={reason} "
                        f"| mode={mode_name} markers={marker_count} charuco={charuco_count}"
                    )
                continue

            dst_name = f"{session_name}_{os.path.basename(src_path)}"
            dst_path = unique_target_path(os.path.join(VALIDATED_DIR, dst_name))
            shutil.move(src_path, dst_path)
            moved_count += 1
            reason_counts["accepted"] = reason_counts.get("accepted", 0) + 1
            if VERBOSE_FRAME_LOG:
                print(
                    f"[ACCEPT] {file_name} | mode={mode_name} markers={marker_count} "
                    f"charuco={charuco_count} -> moved to validated"
                )

    print("\n=== FRAME FILTERING SUMMARY ===")
    print(f"Total PNG frames scanned: {total_count}")
    print(f"Moved to validated: {moved_count}")
    print(f"Rejected (insufficient corners): {rejected_count}")
    print(f"Unreadable files: {unreadable_count}")
    print("\nReason breakdown:")
    for reason, count in sorted(reason_counts.items(), key=lambda item: item[0]):
        print(f" - {reason}: {count}")


def calibrate_camera_from_validated(board, detector):
    """Runs calibration from validated PNGs and returns results tuple or None."""
    image_paths = sorted(glob(os.path.join(VALIDATED_DIR, "*.png")))

    print(f"\nValidated directory: {VALIDATED_DIR}")
    print(f"Found {len(image_paths)} validated PNG files.")

    all_charuco_corners = []
    all_charuco_ids = []
    image_size = None

    valid_images_count = 0

    for path in image_paths:
        img = cv2.imread(path)
        if img is None:
            continue

        view = extract_calibration_view(img, STEREO_SIDE_FOR_CALIBRATION)

        # Record the image resolution (required for calibration later)
        if image_size is None:
            image_size = (view.shape[1], view.shape[0])  # (Width, Height)

        detection = detect_best_charuco(view, detector)
        charuco_corners = detection["charuco_corners"]
        charuco_ids = detection["charuco_ids"]

        # Collect data from useful frames only
        if charuco_ids is not None and len(charuco_ids) >= MIN_CHARUCO_CORNERS:
            all_charuco_corners.append(charuco_corners)
            all_charuco_ids.append(charuco_ids)
            valid_images_count += 1

    print(f"Successfully extracted ChArUco corners from {valid_images_count} validated images.")

    if valid_images_count == 0 or image_size is None:
        print("Failed to calibrate: Not enough valid ChArUco corners found in validated frames.")
        return None

    print("Running calibration math... this might take a moment.")

    ret, camera_matrix, dist_coeffs, rvecs, tvecs = aruco.calibrateCameraCharuco(
        charucoCorners=all_charuco_corners,
        charucoIds=all_charuco_ids,
        board=board,
        imageSize=image_size,
        cameraMatrix=None,
        distCoeffs=None
    )

    print("\n=== CALIBRATION RESULTS ===")
    print(f"Reprojection Error: {ret:.4f} pixels (Lower is better, ideally < 1.0)")
    print("\nCamera Matrix (Intrinsics):")
    print(camera_matrix)
    print("\nDistortion Coefficients:")
    print(dist_coeffs)

    return ret, camera_matrix, dist_coeffs, valid_images_count


def save_calibration_yaml(ret, camera_matrix, dist_coeffs, used_image_count):
    """Saves calibration data into a YAML file."""
    os.makedirs(CALIBRATION_OUTPUT_DIR, exist_ok=True)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_path = os.path.join(CALIBRATION_OUTPUT_DIR, f"camera_calibration_{timestamp}.yaml")

    fs = cv2.FileStorage(output_path, cv2.FILE_STORAGE_WRITE)
    fs.write("reprojection_error", float(ret))
    fs.write("camera_matrix", camera_matrix)
    fs.write("distortion_coefficients", dist_coeffs)
    fs.write("used_image_count", int(used_image_count))
    fs.write("stereo_side", STEREO_SIDE_FOR_CALIBRATION)
    fs.release()

    print(f"\nSaved calibration file: {output_path}")


def main():
    print("=== ChArUco Frame Filtering + Camera Calibration ===")
    print(f"Dataset base: {BASE_DATASET_DIR}")
    print(f"Validated output: {VALIDATED_DIR}")
    print(f"Stereo side used for calibration: {STEREO_SIDE_FOR_CALIBRATION}")

    board, detector = get_charuco_setup()

    frames_dirs = find_frames_directories(SOURCE_FRAMES_DIRS)
    if not frames_dirs:
        print("No valid frames directories found in SOURCE_FRAMES_DIRS.")
        return

    print("\nFrames directories discovered:")
    for directory in frames_dirs:
        print(f" - {directory}")

    collect_and_move_valid_frames(frames_dirs, detector)

    if ASK_BEFORE_CALIBRATION:
        response = input("\nProceed with calibration on all files in validated/? [y/N]: ").strip().lower()
        if response not in ("y", "yes"):
            print("Calibration cancelled by user.")
            return

    results = calibrate_camera_from_validated(board, detector)
    if results is None:
        return

    ret, camera_matrix, dist_coeffs, used_image_count = results
    save_calibration_yaml(ret, camera_matrix, dist_coeffs, used_image_count)

if __name__ == "__main__":
    main()