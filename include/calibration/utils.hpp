#pragma once

#include <calibration/chessboard_detector.hpp>
#include <calibration/chessboard_geometry.hpp>

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <iostream>
#include <string>
#include <vector>

namespace camera_intrinsics
{

struct CalibrationConfig
{
  cv::Size board_size;
  float square_size;
  cv::Size camera_resolution;  // empty = use the camera's default
};

bool loadYaml(const std::string& filename, cv::FileStorage& yml);

bool loadCalibrationConfig(const cv::FileStorage& fs, CalibrationConfig& config);

// ------------------------------------------------------------
// Process one image and collect calibration points
// ------------------------------------------------------------

bool processImage(const cv::Mat& image, camera_intrinsics::ChessboardDetector& detector,
                  const std::vector<cv::Point3f>& object_points,
                  std::vector<std::vector<cv::Point3f>>& all_object_points,
                  std::vector<std::vector<cv::Point2f>>& all_image_points);

// ------------------------------------------------------------
// Directory mode
// ------------------------------------------------------------

void processDirectory(const std::string& directory, camera_intrinsics::ChessboardDetector& detector,
                      const std::vector<cv::Point3f>& object_points,
                      std::vector<std::vector<cv::Point3f>>& all_object_points,
                      std::vector<std::vector<cv::Point2f>>& all_image_points, cv::Size& image_size,
                      std::vector<std::string>& image_filenames, 
                      const cv::Size& board_size);

// ------------------------------------------------------------
// Live camera mode
// ------------------------------------------------------------

void processCamera(int camera_index, const cv::Size& requested_resolution,
                   camera_intrinsics::ChessboardDetector& detector, const std::vector<cv::Point3f>& object_points,
                   std::vector<std::vector<cv::Point3f>>& all_object_points,
                   std::vector<std::vector<cv::Point2f>>& all_image_points, cv::Size& image_size,
                   std::vector<std::string>& image_filenames,
                   const cv::Size& board_size);

void getReprojectionError(const std::vector<std::vector<cv::Point3f>>& all_object_points,
                          const std::vector<std::vector<cv::Point2f>>& all_image_points,
                          const std::vector<std::string>& image_filenames, const cv::Mat& camera_matrix,
                          const cv::Mat& distortion_coefficients, const std::vector<cv::Mat>& rvecs,
                          const std::vector<cv::Mat>& tvecs);

bool loadCameraIntrinsicsFromYaml(const std::string& filepath, cv::Mat& camera_matrix, cv::Mat& distortion_coefficients,
                                  int& image_width, int& image_height);
}  // namespace camera_intrinsics
