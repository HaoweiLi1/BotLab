#!/usr/bin/env python
"""Fit camera intrinsics and lens distortion from checkerboard images in images/."""

import numpy as np
import cv2
import glob
import os

# Inner corner counts along each axis. Square spacing is in millimetres.
CHECKERBOARD = (6, 8)
square_size = 25  # mm

objpoints = []
imgpoints = []

# Pair the same planar board coordinates with each accepted image.
objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
objp[:, :2] = np.mgrid[0 : CHECKERBOARD[0], 0 : CHECKERBOARD[1]].T.reshape(-1, 2) * square_size

criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

images = glob.glob("./images/*.jpg")
for fname in images:
    print("Reading " + str(fname))
    img = cv2.imread(fname)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ret, corners = cv2.findChessboardCorners(gray, CHECKERBOARD, None)

    if ret == True:
        objpoints.append(objp)
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        imgpoints.append(corners2)
    else:
        print("Cannot detect corners: " + fname)

ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
    objpoints, imgpoints, gray.shape[::-1], None, None
)

print("Camera Calibration Completed!")

total_error = 0
for i in range(len(objpoints)):
    imgpoints2, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], mtx, dist)
    error = cv2.norm(imgpoints[i], imgpoints2, cv2.NORM_L2) / len(imgpoints2)
    total_error += error

mean_error = total_error / len(objpoints)
print(f"Mean reprojection error: {mean_error} (ideally < 0.5)")


np.savez("cam_calibration_data.npz", camera_matrix=mtx, dist_coeffs=dist)


print("Result saved in cam_calibration_data.npz!")
