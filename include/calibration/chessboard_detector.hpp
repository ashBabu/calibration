#pragma once

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>  // findChessboardCorners()
#include <opencv2/imgproc.hpp>  // cvtColor()
#include <opencv2/opencv.hpp>

#include <vector>
#include <memory>
#include <iostream>

namespace camera_intrinsics
{

class ChessboardDetector
{
public:
  using Ptr = std::unique_ptr<ChessboardDetector>;

  explicit ChessboardDetector(const cv::Size& board_size);

  ~ChessboardDetector() = default;

  bool detect(const cv::Mat& image,
              std::vector<cv::Point2f>& corners,  // in pixels
              const cv::Size& win_size = cv::Size(5, 5), const cv::Size& zero_zone = cv::Size(-1, -1),
              int max_iterations = 30, double epsilon = 0.001) const;

  // ------------------------------------------------------------
  // Process one image and collect calibration points
  // ------------------------------------------------------------

  bool processImage(const cv::Mat& image, const std::vector<cv::Point3f>& object_points,
                    std::vector<std::vector<cv::Point3f>>& all_object_points,
                    std::vector<std::vector<cv::Point2f>>& all_image_points);

  // ------------------------------------------------------------
  // Directory mode
  // ------------------------------------------------------------

  void processDirectory(const std::string& directory, const std::vector<cv::Point3f>& object_points,
                        std::vector<std::vector<cv::Point3f>>& all_object_points,
                        std::vector<std::vector<cv::Point2f>>& all_image_points, cv::Size& image_size,
                        std::vector<std::string>& image_filenames, const cv::Size& board_size);

  // ------------------------------------------------------------
  // Live camera mode
  // ------------------------------------------------------------

  void processCamera(int camera_index, const cv::Size& requested_resolution,
                     const std::vector<cv::Point3f>& object_points,
                     std::vector<std::vector<cv::Point3f>>& all_object_points,
                     std::vector<std::vector<cv::Point2f>>& all_image_points, cv::Size& image_size,
                     std::vector<std::string>& image_filenames, const cv::Size& board_size);

private:
  cv::Size board_size_;  // for example 9 x 6 (will have 10 x 7 outer squares. Refer readme)
};
}  // namespace camera_intrinsics