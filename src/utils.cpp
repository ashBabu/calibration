
#include <calibration/utils.hpp>
#include <iomanip>
#include <sstream>
#include <string>

namespace camera_intrinsics
{

bool loadYaml(const std::string& filename, cv::FileStorage& yml)
{
  yml.open(filename, cv::FileStorage::READ);

  if (!yml.isOpened())
    return false;
  return true;
}

bool loadCalibrationConfig(const cv::FileStorage& fs, CalibrationConfig& config)
{
  const cv::FileNode chessboard = fs["chessboard"];

  if (chessboard.empty())
  {
    std::cerr << "Missing 'chessboard' section in YAML\n";
    return false;
  }

  int corners_x = 0;
  int corners_y = 0;
  float square_size = 0.0f;

  chessboard["corners_x"] >> corners_x;
  chessboard["corners_y"] >> corners_y;
  chessboard["square_size"] >> square_size;

  if (corners_x <= 0 || corners_y <= 0 || square_size <= 0.0f)
  {
    std::cerr << "Invalid chessboard configuration\n";
    return false;
  }

  config.board_size = cv::Size(corners_x, corners_y);
  config.square_size = square_size;
  // Optional: resolution to request in live camera mode
  config.camera_resolution = cv::Size();

  const cv::FileNode camera = fs["camera"];

  if (!camera.empty())
  {
    const cv::FileNode width = camera["width"];
    const cv::FileNode height = camera["height"];

    if (!width.isInt() || !height.isInt() || static_cast<int>(width) <= 0 || static_cast<int>(height) <= 0)
    {
      std::cerr << "Invalid 'camera' section in YAML: " << "width and height must be positive integers\n";
      return false;
    }

    config.camera_resolution = cv::Size(static_cast<int>(width), static_cast<int>(height));
  }

  return true;
}

void getReprojectionError(const std::vector<std::vector<cv::Point3f>>& all_object_points,
                          const std::vector<std::vector<cv::Point2f>>& all_image_points,
                          const std::vector<std::string>& image_filenames, const cv::Mat& camera_matrix,
                          const cv::Mat& distortion_coefficients, const std::vector<cv::Mat>& rvecs,
                          const std::vector<cv::Mat>& tvecs)
{
  // Calculate reprojection error for each view
  double total_error = 0.0;
  size_t total_points = 0;

  for (size_t i = 0; i < all_object_points.size(); ++i)
  {
    std::vector<cv::Point2f> projected_points;

    cv::projectPoints(all_object_points[i], rvecs[i], tvecs[i], camera_matrix, distortion_coefficients,
                      projected_points);

    double view_error = 0.0;

    for (size_t j = 0; j < projected_points.size(); ++j)
    {
      const cv::Point2f difference = all_image_points[i][j] - projected_points[j];

      view_error += difference.dot(difference);
    }

    total_error += view_error;
    total_points += projected_points.size();

    const double view_rms = std::sqrt(view_error / projected_points.size());

    std::cout << "View " << i << " [" << image_filenames[i] << "]" << " reprojection RMS: " << view_rms << " pixels\n";
  }

  const double overall_error = std::sqrt(total_error / total_points);

  std::cout << "\nOverall reprojection RMS: " << overall_error << " pixels\n";
}

bool loadCameraIntrinsicsFromYaml(cv::FileStorage& fs, CameraIntrinsics& cam_intrinsic, int& image_width,
                                  int& image_height)
{
  fs["camera_matrix"] >> cam_intrinsic.camera_matrix;
  fs["distortion_coefficients"] >> cam_intrinsic.distortion_coefficients;
  fs["image_width"] >> image_width;
  fs["image_height"] >> image_height;

  fs.release();

  std::cout << "Camera matrix:\n" << cam_intrinsic.camera_matrix << std::endl;

  std::cout << "Distortion coefficients:\n" << cam_intrinsic.distortion_coefficients << std::endl;

  std::cout << "Image size: " << image_width << " x " << image_height << std::endl;
  return true;
}
}  // namespace camera_intrinsics
