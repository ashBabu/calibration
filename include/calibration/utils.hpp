#pragma once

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

struct CameraIntrinsics
{
  cv::Mat camera_matrix;
  cv::Mat distortion_coefficients;
};

bool loadYaml(const std::string& filename, cv::FileStorage& yml);

bool loadCalibrationConfig(const cv::FileStorage& fs, CalibrationConfig& config);

void getReprojectionError(const std::vector<std::vector<cv::Point3f>>& all_object_points,
                          const std::vector<std::vector<cv::Point2f>>& all_image_points,
                          const std::vector<std::string>& image_filenames, const cv::Mat& camera_matrix,
                          const cv::Mat& distortion_coefficients, const std::vector<cv::Mat>& rvecs,
                          const std::vector<cv::Mat>& tvecs);

bool loadCameraIntrinsicsFromYaml(cv::FileStorage& fs, CameraIntrinsics& cam_intrinsic, int& image_width,
                                  int& image_height);
}  // namespace camera_intrinsics
