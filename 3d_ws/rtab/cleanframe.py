import cv2
import cv2.aruco as aruco

def main():
    # 1. Setup the ArUco dictionary (calib.io's 4x4 dictionary)
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)

    # 2. Define the exact dimensions of your board
    squares_x = 6
    squares_y = 9
    
    # Measurements in meters (40mm and 30mm)
    actual_checker_size_m = 0.040 
    actual_marker_size_m = 0.030  

    # Create the ChArUco board object
    board = aruco.CharucoBoard(
        (squares_x, squares_y), 
        actual_checker_size_m, 
        actual_marker_size_m, 
        dictionary
    )

    # Initialize the ChArUco detector
    charuco_detector = aruco.CharucoDetector(board)

    # 3. Load your specific image
    image_path = 'rtab/StereoCamTest/WIN_20251220_20_07_41_Pro/frames/frame_0238.png'
    frame = cv2.imread(image_path)

    # Check if the image was loaded successfully
    if frame is None:
        print(f"Error: Could not load the image at '{image_path}'.")
        print("Please double-check that the file name and path are exactly correct.")
        return

    # 4. Detect the board in the single image
    charuco_corners, charuco_ids, marker_corners, marker_ids = charuco_detector.detectBoard(frame)

    # 5. Draw the results on the image
    if marker_ids is not None and len(marker_ids) > 0:
        print(f"Success! Detected {len(marker_ids)} markers.")
        aruco.drawDetectedMarkers(frame, marker_corners, marker_ids)

        if charuco_ids is not None and len(charuco_ids) > 0:
            cv2.drawChessboardCorners(
                frame, 
                (squares_x - 1, squares_y - 1), 
                charuco_corners, 
                True
            )
            print(f"Successfully interpolated {len(charuco_ids)} chessboard corners.")
    else:
        print("Could not detect any ArUco markers in the image.")

    # 6. Show the processed image
    cv2.imshow('ChArUco Board Detection - Static Image', frame)
    
    # Wait indefinitely until the user presses any key, then close the window
    print("Press any key on your keyboard to close the image window...")
    cv2.waitKey(0)
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()