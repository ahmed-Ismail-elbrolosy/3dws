import argparse
import os
import random
from datetime import datetime
from glob import glob

import cv2
import cv2.aruco as aruco
import numpy as np


# Board dimensions from our previous setup
SQUARES_X = 9
SQUARES_Y = 6
CHECKER_SIZE_M = 0.040  # 40mm
MARKER_SIZE_M = 0.030   # 30mm

MIN_CHARUCO_CORNERS_PER_VIEW = 6
MIN_COMMON_CORNERS_PER_FRAME = 12
MIN_SPREAD_RATIO = 0.15
FRAME_STEP = 5
MAX_CANDIDATE_FRAMES = 1000
MAX_ACCEPTED_FRAMES = 200
RANDOM_SEED = 42

DEFAULT_VALIDATED_DIR = "/home/som3a-station/prjs/ROV/3d_ws/rtab/StereoCamTest/validated"
DEFAULT_OUTPUT_DIR = "/home/som3a-station/prjs/ROV/3d_ws/rtab/StereoCamTest"


def build_charuco_detector():
    """Creates the ChArUco board and detector for DICT_4X4_250."""
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
    board = aruco.CharucoBoard((SQUARES_X, SQUARES_Y), CHECKER_SIZE_M, MARKER_SIZE_M, dictionary)
    board.setLegacyPattern(True)
    detector = aruco.CharucoDetector(board)
    return board, detector


def split_sbs(frame):
    """Splits a side-by-side stereo frame into left and right images at width/2."""
    h, w = frame.shape[:2]
    half = w // 2
    left = frame[:, :half]
    right = frame[:, half:]
    return left, right, (half, h)


def _detection_candidates(view):
    """Returns color and grayscale candidates to improve robustness underwater."""
    gray = cv2.cvtColor(view, cv2.COLOR_BGR2GRAY)
    return [view, gray]


def detect_best_charuco(view, detector):
    """Runs board detection on multiple image candidates and returns the best hit."""
    best = None
    best_key = (-1, -1)

    for candidate in _detection_candidates(view):
        cc, ci, mc, mi = detector.detectBoard(candidate)
        marker_count = 0 if mi is None else len(mi)
        charuco_count = 0 if ci is None else len(ci)
        key = (charuco_count, marker_count)
        if key > best_key:
            best_key = key
            best = (cc, ci, marker_count, charuco_count)

    return best


def ids_and_corners_to_dict(charuco_ids, charuco_corners):
    """Builds id->2D point map from Charuco detection outputs."""
    result = {}
    if charuco_ids is None or charuco_corners is None:
        return result

    for idx, cid in enumerate(charuco_ids.flatten()):
        result[int(cid)] = charuco_corners[idx, 0]
    return result


def has_good_spread(points_2d, width, height, min_ratio):
    """Checks that points cover a meaningful area in both x and y."""
    if len(points_2d) == 0:
        return False

    xs = points_2d[:, 0]
    ys = points_2d[:, 1]

    span_x = float(xs.max() - xs.min())
    span_y = float(ys.max() - ys.min())

    return (span_x / float(width) >= min_ratio) and (span_y / float(height) >= min_ratio)


def pick_candidate_paths(image_paths, frame_step, max_candidates, rng):
    """Subsamples by step then shuffles and limits candidate frames."""
    stepped = image_paths[::max(1, frame_step)]
    if not stepped:
        return []

    if max_candidates > 0 and len(stepped) > max_candidates:
        return rng.sample(stepped, max_candidates)

    rng.shuffle(stepped)
    return stepped


def gather_calibration_data(
    validated_dir,
    board,
    detector,
    min_charuco_per_view,
    min_common_corners,
    min_spread_ratio,
    frame_step,
    max_candidate_frames,
    max_accepted_frames,
    random_seed,
):
    """Extracts mono and stereo correspondences from validated SBS frames."""
    image_paths = sorted(glob(os.path.join(validated_dir, "*.png")))
    if not image_paths:
        image_paths = sorted(glob(os.path.join(validated_dir, "*.jpg")))

    if not image_paths:
        raise FileNotFoundError(f"No PNG/JPG frames found in: {validated_dir}")

    rng = random.Random(random_seed)
    candidate_paths = pick_candidate_paths(image_paths, frame_step, max_candidate_frames, rng)

    stereo_obj_points = []
    stereo_img_points_left = []
    stereo_img_points_right = []
    accepted_paths = []

    image_size = None
    board_points = board.getChessboardCorners()

    used_frames = 0
    for path in candidate_paths:
        frame = cv2.imread(path)
        if frame is None:
            print(f"[SKIP] unreadable: {os.path.basename(path)}")
            continue

        left, right, current_size = split_sbs(frame)
        if image_size is None:
            image_size = current_size

        left_cc, left_ci, left_markers, left_charuco = detect_best_charuco(left, detector)
        right_cc, right_ci, right_markers, right_charuco = detect_best_charuco(right, detector)

        if (
            left_ci is None
            or right_ci is None
            or left_charuco < min_charuco_per_view
            or right_charuco < min_charuco_per_view
        ):
            print(
                f"[SKIP] {os.path.basename(path)} | "
                f"left(c={left_charuco},m={left_markers}) right(c={right_charuco},m={right_markers})"
            )
            continue

        left_map = ids_and_corners_to_dict(left_ci, left_cc)
        right_map = ids_and_corners_to_dict(right_ci, right_cc)
        common_ids = sorted(set(left_map.keys()).intersection(right_map.keys()))

        if len(common_ids) < min_common_corners:
            print(f"[SKIP] {os.path.basename(path)} | common_charuco={len(common_ids)}")
            continue

        obj_pts = np.array([board_points[i] for i in common_ids], dtype=np.float32).reshape(-1, 1, 3)
        left_pts = np.array([left_map[i] for i in common_ids], dtype=np.float32).reshape(-1, 1, 2)
        right_pts = np.array([right_map[i] for i in common_ids], dtype=np.float32).reshape(-1, 1, 2)

        left_pts_2d = left_pts.reshape(-1, 2)
        right_pts_2d = right_pts.reshape(-1, 2)
        width, height = current_size
        left_ok = has_good_spread(left_pts_2d, width, height, min_spread_ratio)
        right_ok = has_good_spread(right_pts_2d, width, height, min_spread_ratio)
        if not (left_ok and right_ok):
            print(
                f"[SKIP] {os.path.basename(path)} | poor_spread "
                f"(left_ok={left_ok}, right_ok={right_ok})"
            )
            continue

        stereo_obj_points.append(obj_pts)
        stereo_img_points_left.append(left_pts)
        stereo_img_points_right.append(right_pts)
        accepted_paths.append(path)

        used_frames += 1
        print(f"[OK] {os.path.basename(path)} | common_charuco={len(common_ids)}")

    if used_frames == 0 or image_size is None:
        raise RuntimeError("No usable stereo pairs were found for calibration.")

    if max_accepted_frames > 0 and used_frames > max_accepted_frames:
        selected_indices = rng.sample(range(used_frames), max_accepted_frames)
        selected_indices_set = set(selected_indices)

        stereo_obj_points = [v for i, v in enumerate(stereo_obj_points) if i in selected_indices_set]
        stereo_img_points_left = [v for i, v in enumerate(stereo_img_points_left) if i in selected_indices_set]
        stereo_img_points_right = [v for i, v in enumerate(stereo_img_points_right) if i in selected_indices_set]
        accepted_paths = [v for i, v in enumerate(accepted_paths) if i in selected_indices_set]
        used_frames = max_accepted_frames

    accepted_names_preview = ", ".join(os.path.basename(p) for p in accepted_paths[:10])
    if accepted_names_preview:
        print(f"Selected accepted frame sample: {accepted_names_preview}")

    return {
        "image_size": image_size,
        "stereo_obj_points": stereo_obj_points,
        "stereo_img_points_left": stereo_img_points_left,
        "stereo_img_points_right": stereo_img_points_right,
        "accepted_paths": accepted_paths,
        "used_frames": used_frames,
        "total_frames": len(image_paths),
        "candidate_frames": len(candidate_paths),
    }


def run_stereo_calibration(board, data):
    """Computes mono intrinsics then stereo extrinsics using fixed intrinsics."""
    image_size = data["image_size"]

    # Use robust point-based calibration from already-matched ChArUco IDs.
    # This avoids occasional OpenCV Charuco initializer assertions on large, noisy sets.
    fx_guess = 0.9 * image_size[0]
    fy_guess = 0.9 * image_size[0]
    cx_guess = image_size[0] / 2.0
    cy_guess = image_size[1] / 2.0

    k_guess = np.array(
        [[fx_guess, 0.0, cx_guess], [0.0, fy_guess, cy_guess], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    d_guess = np.zeros((8, 1), dtype=np.float64)

    mono_flags = cv2.CALIB_USE_INTRINSIC_GUESS
    mono_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-7)

    ret_l, k1, d1, _, _ = cv2.calibrateCamera(
        data["stereo_obj_points"],
        data["stereo_img_points_left"],
        image_size,
        k_guess.copy(),
        d_guess.copy(),
        flags=mono_flags,
        criteria=mono_criteria,
    )

    ret_r, k2, d2, _, _ = cv2.calibrateCamera(
        data["stereo_obj_points"],
        data["stereo_img_points_right"],
        image_size,
        k_guess.copy(),
        d_guess.copy(),
        flags=mono_flags,
        criteria=mono_criteria,
    )

    flags = cv2.CALIB_FIX_INTRINSIC
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)

    ret_stereo, k1, d1, k2, d2, r, t, e, f = cv2.stereoCalibrate(
        data["stereo_obj_points"],
        data["stereo_img_points_left"],
        data["stereo_img_points_right"],
        k1,
        d1,
        k2,
        d2,
        image_size,
        criteria=criteria,
        flags=flags,
    )

    r1, r2, p1, p2, q, _, _ = cv2.stereoRectify(k1, d1, k2, d2, image_size, r, t)

    return {
        "left_rms": float(ret_l),
        "right_rms": float(ret_r),
        "stereo_rms": float(ret_stereo),
        "K1": k1,
        "D1": d1,
        "K2": k2,
        "D2": d2,
        "R": r,
        "T": t,
        "E": e,
        "F": f,
        "R1": r1,
        "R2": r2,
        "P1": p1,
        "P2": p2,
        "Q": q,
    }


def save_yaml(output_path, data, results):
    """Writes stereo calibration parameters to an OpenCV YAML file."""
    fs = cv2.FileStorage(output_path, cv2.FILE_STORAGE_WRITE)
    fs.write("board_squares_x", int(SQUARES_X))
    fs.write("board_squares_y", int(SQUARES_Y))
    fs.write("checker_size_m", float(CHECKER_SIZE_M))
    fs.write("marker_size_m", float(MARKER_SIZE_M))
    fs.write("image_width", int(data["image_size"][0]))
    fs.write("image_height", int(data["image_size"][1]))
    fs.write("used_frames", int(data["used_frames"]))
    fs.write("total_frames", int(data["total_frames"]))
    fs.write("candidate_frames", int(data["candidate_frames"]))

    fs.write("left_rms", results["left_rms"])
    fs.write("right_rms", results["right_rms"])
    fs.write("stereo_rms", results["stereo_rms"])

    fs.write("K1", results["K1"])
    fs.write("D1", results["D1"])
    fs.write("K2", results["K2"])
    fs.write("D2", results["D2"])
    fs.write("R", results["R"])
    fs.write("T", results["T"])
    fs.write("E", results["E"])
    fs.write("F", results["F"])
    fs.write("R1", results["R1"])
    fs.write("R2", results["R2"])
    fs.write("P1", results["P1"])
    fs.write("P2", results["P2"])
    fs.write("Q", results["Q"])
    fs.release()


def make_output_path(output_dir):
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return os.path.join(output_dir, f"stereo_calibration_{timestamp}.yaml")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Generate stereo calibration parameters from validated SBS ChArUco frames."
    )
    parser.add_argument(
        "--validated-dir",
        default=DEFAULT_VALIDATED_DIR,
        help="Directory containing validated SBS calibration frames (.png/.jpg).",
    )
    parser.add_argument(
        "--output",
        default="",
        help="Optional output YAML path. If omitted, a timestamped file is created in --output-dir.",
    )
    parser.add_argument(
        "--output-dir",
        default=DEFAULT_OUTPUT_DIR,
        help="Directory for timestamped output file when --output is omitted.",
    )
    parser.add_argument(
        "--min-charuco-per-view",
        type=int,
        default=MIN_CHARUCO_CORNERS_PER_VIEW,
        help="Minimum ChArUco corners required in each view.",
    )
    parser.add_argument(
        "--min-common-corners",
        type=int,
        default=MIN_COMMON_CORNERS_PER_FRAME,
        help="Minimum common ChArUco corners required between left/right views.",
    )
    parser.add_argument(
        "--min-spread-ratio",
        type=float,
        default=MIN_SPREAD_RATIO,
        help="Minimum x and y point-span ratio relative to image size.",
    )
    parser.add_argument(
        "--frame-step",
        type=int,
        default=FRAME_STEP,
        help="Subsample stride before detection. Example: 5 keeps every 5th frame.",
    )
    parser.add_argument(
        "--max-candidate-frames",
        type=int,
        default=MAX_CANDIDATE_FRAMES,
        help="Maximum randomly selected candidate frames after stride subsampling.",
    )
    parser.add_argument(
        "--max-accepted-frames",
        type=int,
        default=MAX_ACCEPTED_FRAMES,
        help="Maximum accepted frames used for calibration (sampled without repeats).",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=RANDOM_SEED,
        help="Random seed for candidate/accepted frame sampling.",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    os.makedirs(args.output_dir, exist_ok=True)

    output_path = args.output if args.output else make_output_path(args.output_dir)

    print("=== Stereo Calibration From Validated SBS Frames ===")
    print(f"Validated frames dir: {args.validated_dir}")
    print(f"Output file: {output_path}")
    print(
        "Board config: "
        f"SQUARES_X={SQUARES_X}, SQUARES_Y={SQUARES_Y}, "
        f"CHECKER_SIZE_M={CHECKER_SIZE_M}, MARKER_SIZE_M={MARKER_SIZE_M}"
    )

    board, detector = build_charuco_detector()
    data = gather_calibration_data(
        args.validated_dir,
        board,
        detector,
        min_charuco_per_view=args.min_charuco_per_view,
        min_common_corners=args.min_common_corners,
        min_spread_ratio=args.min_spread_ratio,
        frame_step=args.frame_step,
        max_candidate_frames=args.max_candidate_frames,
        max_accepted_frames=args.max_accepted_frames,
        random_seed=args.seed,
    )

    print(
        f"Using {data['used_frames']} accepted / {data['candidate_frames']} candidates "
        f"(from {data['total_frames']} total) for calibration "
        f"at image size {data['image_size'][0]}x{data['image_size'][1]}."
    )

    results = run_stereo_calibration(board, data)

    print("\n=== RMS Errors (pixels) ===")
    print(f"Left:   {results['left_rms']:.4f}")
    print(f"Right:  {results['right_rms']:.4f}")
    print(f"Stereo: {results['stereo_rms']:.4f}")

    save_yaml(output_path, data, results)
    print(f"\nSaved stereo calibration parameters to: {output_path}")


if __name__ == "__main__":
    main()