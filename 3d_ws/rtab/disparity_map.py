import cv2
import numpy as np

# ==========================================
# CONFIGURATION
# ==========================================
IMAGE_PATH = "rtab/StereoCamTest/WIN_20251220_21_05_51_Pro.jpg"  # <-- Your Side-by-Side (SBS) stereo image
SCALE_FACTOR=1
# Global variable to store the vertical shift
y_offset = 0

def update_offset(val):
    global y_offset
    # Slider goes from 0 to 100, we shift it to be -50 to +50
    y_offset = val - 50

def main():
    img = cv2.imread(IMAGE_PATH)
    if img is None:
        print(f"Error: Could not load {IMAGE_PATH}")
        return

    midpoint = img.shape[1] // 2
    imgL = img[:, :midpoint]
    imgR = img[:, midpoint:]

    imgL = cv2.resize(imgL, None, fx=SCALE_FACTOR, fy=SCALE_FACTOR, interpolation=cv2.INTER_AREA)
    imgR = cv2.resize(imgR, None, fx=SCALE_FACTOR, fy=SCALE_FACTOR, interpolation=cv2.INTER_AREA)

    cv2.namedWindow("MANUAL ALIGNMENT: Shift until objects overlap vertically", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("MANUAL ALIGNMENT: Shift until objects overlap vertically", 1000, 600)
    
    # Create a slider centered at 50 (which means 0 shift)
    cv2.createTrackbar('Vertical Shift (Y)', "MANUAL ALIGNMENT: Shift until objects overlap vertically", 50, 100, update_offset)

    print("\n--- STEP 1: MANUAL ALIGNMENT ---")
    print("1. Look at a distinct object in the center of the screen.")
    print("2. Move the slider until the 'ghost' image aligns perfectly VERTICALLY with the solid image.")
    print("   (It's okay if they are horizontally apart, they MUST just be on the same horizontal plane).")
    print("3. Press ENTER when aligned.")

    while True:
        # Create a translation matrix to shift the right image up or down
        M = np.float32([[1, 0, 0], [0, 1, y_offset]])
        shifted_R = cv2.warpAffine(imgR, M, (imgR.shape[1], imgR.shape[0]))

        # Overlay the images at 50% opacity
        blended = cv2.addWeighted(imgL, 0.5, shifted_R, 0.5, 0)

        # Draw a horizontal green guide line in the middle to help your eyes
        h, w = blended.shape[:2]
        cv2.line(blended, (0, h//2), (w, h//2), (0, 255, 0), 1)

        cv2.imshow("MANUAL ALIGNMENT: Shift until objects overlap vertically", blended)
        
        key = cv2.waitKey(30) & 0xFF
        if key == 13: # ENTER KEY
            break
        elif key == 27: # ESC KEY
            print("Cancelled.")
            cv2.destroyAllWindows()
            return

    cv2.destroyWindow("MANUAL ALIGNMENT: Shift until objects overlap vertically")

    print(f"\nLocked in vertical shift: {y_offset} pixels.")
    print("--- STEP 2: GENERATING DEPTH MAP ---")

    # Apply the final shift to the grayscale images for SGBM
    grayL = cv2.cvtColor(imgL, cv2.COLOR_BGR2GRAY)
    grayR = cv2.cvtColor(imgR, cv2.COLOR_BGR2GRAY)
    shifted_grayR = cv2.warpAffine(grayR, M, (grayR.shape[1], grayR.shape[0]))

    # Using forgiving SGBM settings to handle uncalibrated data
    stereo = cv2.StereoSGBM_create(
        minDisparity=0,
        numDisparities=128,  # Wide search range
        blockSize=11,        # Large block size to smooth over remaining errors
        P1=8 * 3 * 11 ** 2,
        P2=32 * 3 * 11 ** 2,
        disp12MaxDiff=1,
        uniquenessRatio=10,
        speckleWindowSize=150,
        speckleRange=32,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY
    )

    disparity_16 = stereo.compute(grayL, shifted_grayR)
    disparity_visual = cv2.normalize(disparity_16, None, alpha=0, beta=255, norm_type=cv2.NORM_MINMAX, dtype=cv2.CV_8U)
    colormap = cv2.applyColorMap(disparity_visual, cv2.COLORMAP_JET)

    final_output = np.hstack((imgL, colormap))
    
    cv2.namedWindow("Final Disparity", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Final Disparity", 1200, 600)
    cv2.imshow("Final Disparity", final_output)
    
    print("Done! Press any key to exit.")
    cv2.waitKey(0)
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()