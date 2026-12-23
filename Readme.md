Print the [chessboard original](https://github.com/opencv/opencv/blob/4.x/doc/pattern.png) or [same local](pics/pattern.png). This is actually a 9 x 6 square chess board but when printed will have 10 x 7 squares. The reason it is called a 9 x 6 is because it will have an internal grid of 9 x 6 squares (count the corners) as shown in the pic below. This chessboard when printed came out to be 21 mm as the side length

<img style="float: left;" title="chessboard" src="pics/chessboard.png" alt="chessboard" width="400" height="400"/>

## Install openCV
`sudo apt-get install -y libopencv-dev`

## Testing the overall workflow from the very beginning
* Enable `-DBUILD_CAMERA_CHECK=ON` in `build.sh` and then run  `./build.sh`
* To test if the 

    **camera opening:** `./install/open_camera/open_camera`. This should open a live view of the camera stream. Press `Esc` to cancel.

    **chessboard detection:** `./install/detect_chessboard/detect_chessboard`. Place the chessboard infront of the camera and visualize the detected corners

## Build and Run
* `chmod +x build.sh`
* `./build.sh`
This executable will be installed in the `install` folder under their respective names. To run it, just do `./install/NAME/NAME`.
* The `camera_intrinsics` executable supports two modes:
    * chessboard from a directory (`./install/camera_intrinsics/camera_intrinsics --images ./pics/calibration --config ./config/calibration.yaml`)
    * live chessboard capture from camera (`./install/camera_intrinsics/camera_intrinsics --camera 0 --config ./config/calibration.yaml`) where `0` is the camera index


## Some Explanations
The chessboard is detected (`findChessboardCornersSB()`) in row-major order: left to right, then top to bottom. So it is important to generate the object points in the same way as given in [chessboard_geometry.cpp](src/chessboard_geometry.cpp).

<img style="float: left;" title="object_points" src="pics/object_points.png" alt="object_points" width="600" height="400"/>

The `cv::calibrateCamera()` is the function that solves for camera intrinsics through a non-linear optimization. 

The `cv::solvePnP()` solves for `R, t` when the intrinsics are known


