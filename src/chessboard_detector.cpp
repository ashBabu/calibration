#include <calibration/chessboard_detector.hpp>

namespace camera_intrinsics
{
ChessboardDetector::ChessboardDetector(const cv::Size& board_size) : board_size_(board_size)
{
}

bool ChessboardDetector::detect(const cv::Mat& image,
                                std::vector<cv::Point2f>& corners,  // in pixels
                                const cv::Size& win_size, const cv::Size& zero_zone, int max_iterations,
                                double epsilon) const
{
  corners.clear();

  if (image.empty())
    return false;

  cv::Mat gray;

  if (image.channels() == 1)
  {
    gray = image;
  }
  else if (image.channels() == 3)
  {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);  // convert to grayscale
  }
  else if (image.channels() == 4)
  {
    cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
  }
  else
  {
    return false;
  }

  /* bool found = cv::findChessboardCornersSB( // detect corners in row-major: left to right, then top to bottom
      gray,
      board_size_,
      corners,
      cv::CALIB_CB_ADAPTIVE_THRESH |
      cv::CALIB_CB_NORMALIZE_IMAGE
  );

  if (!found)
      return false;

  cv::cornerSubPix(
      gray,
      corners,
      win_size,
      zero_zone,
      cv::TermCriteria(
          cv::TermCriteria::EPS |
          cv::TermCriteria::MAX_ITER,
          max_iterations,
          epsilon
      )
  );

  return true; */
  const bool found = cv::findChessboardCornersSB(
      gray, board_size_, corners, cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);

  return found;
}

// ------------------------------------------------------------
// Process one image and collect calibration points
// ------------------------------------------------------------

bool ChessboardDetector::processImage(const cv::Mat& image, const std::vector<cv::Point3f>& object_points,
                                      std::vector<std::vector<cv::Point3f>>& all_object_points,
                                      std::vector<std::vector<cv::Point2f>>& all_image_points)
{
  std::vector<cv::Point2f> corners;

  if (!detect(image, corners))
  {
    std::cout << "Chessboard not detected\n";
    return false;
  }

  if (corners.size() != object_points.size())
  {
    std::cerr << "Unexpected number of corners\n";
    return false;
  }

  all_object_points.push_back(object_points);
  all_image_points.push_back(corners);

  std::cout << "Accepted calibration sample: " << all_image_points.size() << "\n";

  return true;
}

// ------------------------------------------------------------
// Directory mode
// ------------------------------------------------------------

void ChessboardDetector::processDirectory(const std::string& directory, const std::vector<cv::Point3f>& object_points,
                                          std::vector<std::vector<cv::Point3f>>& all_object_points,
                                          std::vector<std::vector<cv::Point2f>>& all_image_points, cv::Size& image_size,
                                          std::vector<std::string>& image_filenames, const cv::Size& board_size)
{
  std::vector<cv::String> image_files;

  cv::glob(directory + "/*", image_files, false);

  std::sort(image_files.begin(), image_files.end());

  std::cout << "Found " << image_files.size() << " files\n";

  for (const auto& filename : image_files)
  {
    cv::Mat image = cv::imread(filename);

    if (image.empty())
      continue;

    if (image_size.empty())
    {
      image_size = image.size();
    }
    else if (image.size() != image_size)
    {
      std::cerr << "Image dimensions differ from previous images: " << filename << "\n";
      continue;
    }

    std::vector<cv::Point2f> corners;

    if (detect(image, corners))
    {
      if (corners.size() != object_points.size())
        continue;

      all_object_points.push_back(object_points);
      all_image_points.push_back(corners);
      image_filenames.push_back(filename);

      cv::drawChessboardCorners(image, board_size, corners, true);

      std::cout << "Accepted: " << filename << "\n";
    }
    else
    {
      std::cout << "Chessboard not detected: " << filename << "\n";
    }

    cv::imshow("Chessboard Detection", image);
    cv::waitKey(300);
  }

  cv::destroyAllWindows();
}

// ------------------------------------------------------------
// Live camera mode
// ------------------------------------------------------------

void ChessboardDetector::processCamera(int camera_index, const cv::Size& requested_resolution,
                                       const std::vector<cv::Point3f>& object_points,
                                       std::vector<std::vector<cv::Point3f>>& all_object_points,
                                       std::vector<std::vector<cv::Point2f>>& all_image_points, cv::Size& image_size,
                                       std::vector<std::string>& image_filenames, const cv::Size& board_size)
{
  cv::VideoCapture cap(camera_index, cv::CAP_V4L2);

  if (!cap.isOpened())
  {
    std::cerr << "Could not open camera " << camera_index << "\n";
    return;
  }

  if (!requested_resolution.empty())
  {
    cap.set(cv::CAP_PROP_FRAME_WIDTH, requested_resolution.width);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, requested_resolution.height);
  }

  cv::Mat frame;
  int image_count = 0;

  while (true)
  {
    if (!cap.read(frame) || frame.empty())
    {
      std::cerr << "Failed to capture frame\n";
      break;
    }

    cv::Mat original_frame = frame.clone();

    if (image_size.empty())
    {
      // V4L2 silently picks another size if the requested one is
      // not supported, so check what was actually delivered
      if (!requested_resolution.empty() && frame.size() != requested_resolution)
      {
        std::cerr << "Camera does not support " << requested_resolution.width << " x " << requested_resolution.height
                  << ", it delivered " << frame.cols << " x " << frame.rows << "\n";
        break;
      }

      image_size = frame.size();
    }

    std::vector<cv::Point2f> corners;

    const bool found = detect(frame, corners);

    if (found)
    {
      cv::drawChessboardCorners(frame, board_size, corners, true);
    }

    cv::putText(frame, found ? "SPACE: Accept sample and save | ESC: Finish" : "Chessboard not detected | ESC: Finish",
                cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);

    cv::imshow("Live Calibration", frame);

    const int key = cv::waitKey(1);

    /* if (key == 's') {
        std::string filename =
            "images/calibration/calib_" +
            std::to_string(image_count++) + ".png";

        cv::imwrite(filename, frame);
        std::cout << "Saved: " << filename << '\n';
    } */

    if (key == 27)  // ESC
      break;

    if (key == ' ' && found)
    {
      all_object_points.push_back(object_points);
      all_image_points.push_back(corners);

      std::ostringstream filename;

      filename << "pics/calibration/calib_" << std::setw(3) << std::setfill('0') << image_count++ << ".png";

      cv::imwrite(filename.str(), original_frame);
      std::cout << "Saved: " << filename.str() << '\n';
      image_filenames.push_back(filename.str());
      std::cout << "Accepted calibration sample: " << all_image_points.size() << "\n";
    }
  }

  cap.release();
  cv::destroyAllWindows();
}
}  // namespace camera_intrinsics