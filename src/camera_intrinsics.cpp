#include <calibration/chessboard_detector.hpp>
#include <calibration/chessboard_geometry.hpp>
#include <calibration/utils.hpp>
#include <cmath>
#include <algorithm>
#include <iostream>
#include <string>
#include <vector>

#if __has_include(<opencv2/opencv.hpp>)
#include <opencv2/opencv.hpp>
#elif __has_include(<opencv4/opencv2/opencv.hpp>)
#include <opencv4/opencv2/opencv.hpp>
#else
#error "OpenCV headers not found; configure the OpenCV include directories"
#endif


bool calibrateCamera(
    const std::vector<std::vector<cv::Point3f>>& all_object_points,
    const std::vector<std::vector<cv::Point2f>>& all_image_points,
    std::vector<std::string>& image_filenames,
    const cv::Size& image_size)
{
    if (all_object_points.size() < 5)
    {
        std::cerr << "Not enough calibration samples. "
                  << "Collect at least 5 views.\n";
        return false;
    }

    cv::Mat camera_matrix;
    cv::Mat distortion_coefficients;

    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;

    /* camera_matrix = (cv::Mat_<double>(3, 3) <<
        609.512, 0, 325.191,
        0, 609.365, 239.108,
        0, 0, 1
    );

    distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);

    int flags =
        cv::CALIB_USE_INTRINSIC_GUESS |
        cv::CALIB_FIX_FOCAL_LENGTH |
        cv::CALIB_FIX_PRINCIPAL_POINT |
        cv::CALIB_ZERO_TANGENT_DIST |
        cv::CALIB_FIX_K1 |
        cv::CALIB_FIX_K2 |
        cv::CALIB_FIX_K3; */

    // Perform camera calibration
    const double rms = cv::calibrateCamera(
        all_object_points,
        all_image_points,
        image_size,
        camera_matrix,
        distortion_coefficients,
        rvecs,
        tvecs,
        cv::CALIB_ZERO_TANGENT_DIST |
        cv::CALIB_FIX_K3
    );

    std::cout << "\nCamera calibration completed\n";

    std::cout << "RMS reprojection error: "
              << rms << " pixels\n";

    std::cout << "\nCamera matrix:\n"
              << camera_matrix << "\n";

    std::cout << "\nDistortion coefficients:\n"
              << distortion_coefficients << "\n";

    camera_intrinsics::getReprojectionError(all_object_points, 
        all_image_points, image_filenames,
        camera_matrix, distortion_coefficients,
        rvecs, tvecs);

    // Save calibration results
    cv::FileStorage fs(
        "calibration_result.yaml",
        cv::FileStorage::WRITE
    );

    if (!fs.isOpened())
    {
        std::cerr << "Could not save calibration results\n";
        return false;
    }

    fs << "image_width" << image_size.width;
    fs << "image_height" << image_size.height;
    fs << "camera_matrix" << camera_matrix;
    fs << "distortion_coefficients" << distortion_coefficients;
    fs << "rms_reprojection_error" << rms;

    fs.release();

    std::cout << "\nCalibration saved to calibration_result.yaml\n";

    return true;
}

int main(int argc, char** argv)
{
    if (argc < 5)
    {
        std::cout << "Usage:\n"
                  << "  " << argv[0]
                  << " --images <directory> --config <yaml>\n"
                  << "  " << argv[0]
                  << " --camera <camera_index> --config <yaml>\n";
        return 1;
    }
    cv::Size image_size;

    camera_intrinsics::CalibrationConfig config;

    if (std::string(argv[3]) != "--config" ||
        !loadCalibrationConfig(argv[4], config))
    {
        return 1;
    }

    const cv::Size board_size = config.board_size;
    const float square_size = config.square_size;

    std::cout << "Chessboard: "
              << board_size.width << " x "
              << board_size.height << " internal corners\n";

    std::cout << "Square size: "
              << square_size << " mm\n";

    camera_intrinsics::ChessboardDetector detector(board_size);

    const auto object_points =
        camera_intrinsics::generateChessboardObjectPoints(
            board_size, square_size);

    std::vector<std::vector<cv::Point3f>> all_object_points;
    std::vector<std::vector<cv::Point2f>> all_image_points;

    const std::string mode = argv[1];
    std::vector<std::string> image_filenames;

    if (mode == "--images")
    {
        camera_intrinsics::processDirectory(
            argv[2],
            detector,
            object_points,
            all_object_points,
            all_image_points,
            image_size,
            image_filenames
        );
        std::cout << "Image resolution: "
          << image_size.width << " x "
          << image_size.height << "\n";
    }
    else if (mode == "--camera")
    {
        const int camera_index = std::stoi(argv[2]);

        camera_intrinsics::processCamera(
            camera_index,
            config.camera_resolution,
            detector,
            object_points,
            all_object_points,
            all_image_points,
            image_size, 
            image_filenames
        );
        std::cout << "Image resolution: "
          << image_size.width << " x "
          << image_size.height << "\n";
    }
    else
    {
        std::cerr << "Unknown input mode: " << mode << "\n";
        return 1;
    }

    std::cout << "\nCalibration samples collected: "
              << all_image_points.size() << "\n";

    if (all_image_points.empty() || image_size.empty())
    {
        std::cerr << "No valid calibration data collected\n";
        return 1;
    }

    calibrateCamera(
        all_object_points,
        all_image_points,
        image_filenames,
        image_size
    );

    return 0;
}
