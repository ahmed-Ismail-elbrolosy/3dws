import cv2
import numpy as np
import os
import glob

def calibrate_sbs_charuco_from_dir(image_dir, output_filename="stereo_calibration.yaml", image_format="*.png"):
    """
    Reads SBS images from a directory, detects a ChArUco board, and performs stereo calibration.
    """
    print(f"Scanning directory '{image_dir}' for {image_format} images...")
    
    # Grab all image paths matching the format in the directory
    search_path = os.path.join(image_dir, image_format)
    image_paths = glob.glob(search_path)
    
    # If no PNGs are found, try JPGs just in case
    if not image_paths and image_format == "*.png":
        print("No PNGs found, checking for JPGs...")
        image_paths = glob.glob(os.path.join(image_dir, "*.jpg"))
        
    if not image_paths:
        print(f"Error: No images found in {image_dir}. Please check the path and format.")
        return

    # 1. Define the ChArUco Board Parameters (9x6, 40mm/30mm, 4x4_250)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    board = cv2.aruco.CharucoBoard((9, 6), 0.04, 0.03, dictionary)
    charuco_detector = cv2.aruco.CharucoDetector(board)

    # Storage for the matched points
    all_obj_points = []
    all_img_points_left = []
    all_img_points_right = []
    
    image_size = None 
    success_count = 0

    # 2. Process Each Image in the Directory
    for image_path in image_paths:
        sbs_frame = cv2.imread(image_path)
        
        if sbs_frame is None:
            print(f"Warning: Could not read {image_path}. Skipping.")
            continue
            
        # Split SBS into Left and Right
        height, width, _ = sbs_frame.shape
        half_width = width // 2
        img_left = sbs_frame[:, :half_width]
        img_right = sbs_frame[:, half_width:]
        
        if image_size is None:
            image_size = (half_width, height) # (width, height) for calibration functions

        gray_left = cv2.cvtColor(img_left, cv2.COLOR_BGR2GRAY)
        gray_right = cv2.cvtColor(img_right, cv2.COLOR_BGR2GRAY)

        # 3. Detect ChArUco corners
        charuco_corners_left, charuco_ids_left, _, _ = charuco_detector.detectBoard(gray_left)
        charuco_corners_right, charuco_ids_right, _, _ = charuco_detector.detectBoard(gray_right)

        # 4. Filter for Stereo Matches
        # Ensure both cameras saw enough of the board (at least 6 corners)
        if (charuco_ids_left is not None and len(charuco_ids_left) > 5 and 
            charuco_ids_right is not None and len(charuco_ids_right) > 5):
            
            # Find common corners seen by BOTH cameras in this specific image
            common_ids = np.intersect1d(charuco_ids_left, charuco_ids_right)
            
            if len(common_ids) > 5:
                # Extract the 3D physical points based on the common IDs
                obj_pts = board.getChessboardCorners()
                frame_obj_pts = np.array([obj_pts[id[0]] for id in common_ids.reshape(-1, 1)])
                
                # Extract the matching 2D pixel coordinates for left and right
                idx_left = [np.where(charuco_ids_left == cid)[0][0] for cid in common_ids]
                idx_right = [np.where(charuco_ids_right == cid)[0][0] for cid in common_ids]
                
                frame_img_pts_left = charuco_corners_left[idx_left]
                frame_img_pts_right = charuco_corners_right[idx_right]
                
                all_obj_points.append(frame_obj_pts)
                all_img_points_left.append(frame_img_pts_left)
                all_img_points_right.append(frame_img_pts_right)
                
                success_count += 1
                print(f"Success: {os.path.basename(image_path)} - Found {len(common_ids)} matching corners.")
            else:
                print(f"Skipped: {os.path.basename(image_path)} - Not enough matching corners.")
        else:
            print(f"Skipped: {os.path.basename(image_path)} - Board not fully detected in both views.")

    print(f"\nFinished processing. Found {success_count} matching stereo frames out of {len(image_paths)} total images.")

    if success_count < 10:
        print("Warning: Not enough valid frames found for accurate calibration (we recommend at least 10-15 good frames).")
        return

    # 5. Calibrate and Save
    print("\nCalibrating Left Camera...")
    ret_l, mtx_l, dist_l, _, _ = cv2.calibrateCamera(all_obj_points, all_img_points_left, image_size, None, None)
    
    print("Calibrating Right Camera...")
    ret_r, mtx_r, dist_r, _, _ = cv2.calibrateCamera(all_obj_points, all_img_points_right, image_size, None, None)

    print("Running Stereo Calibration...")
    # Fix the intrinsic parameters so it only solves for the R and T relationship between cameras
    flags = cv2.CALIB_FIX_INTRINSIC
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-5)

    ret_stereo, C1, D1, C2, D2, R, T, E, F = cv2.stereoCalibrate(
        all_obj_points, all_img_points_left, all_img_points_right,
        mtx_l, dist_l, mtx_r, dist_r,
        image_size, criteria=criteria, flags=flags
    )

    print(f"\n--- Calibration Complete ---")
    print(f"Stereo Calibration RMS Error: {ret_stereo:.4f} pixels")
    print("(An RMS error under 1.0 is good, under 0.5 is excellent)")

    # Save to file
    cv_file = cv2.FileStorage(output_filename, cv2.FILE_STORAGE_WRITE)
    cv_file.write("K1", C1)
    cv_file.write("D1", D1)
    cv_file.write("K2", C2)
    cv_file.write("D2", D2)
    cv_file.write("R", R)
    cv_file.write("T", T)
    cv_file.write("E", E)
    cv_file.write("F", F)
    cv_file.release()
    
    print(f"Calibration data successfully saved to '{output_filename}'")

# --- How to run the code ---
# 1. Put this script in the same folder as your 'calibration_frames' folder, or provide the full path.
# 2. Make sure your images are .png (or change the image_format argument to "*.jpg")
# 
# Example usage:
# calibrate_sbs_charuco_from_dir('./my_calibration_frames', image_format="*.png")
def main():
    calibrate_sbs_charuco_from_dir("/home/som3a-station/prjs/ROV/3d_ws/rtab/StereoCamTest/validated")


if __name__ == "__main__":
    main()