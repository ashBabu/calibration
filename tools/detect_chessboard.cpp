#include <iostream>
#include <calibration/chessboard_detector.hpp>
#include <opencv2/opencv.hpp>

/* 
    If a chessboard is shown infront of the camera and this program is run, then
    it will draw and show the detected corners. For a 9 x 6 chessboard, it will
    print "Detected 54 corners"
*/

int main(int argc, char** argv)
{
  const cv::Size board_size(9, 6);

  const int device_index = (argc > 1) ? std::atoi(argv[1]) : 0;
  const int max_frames = (argc > 2) ? std::atoi(argv[2]) : 0;  // 0 = until ESC
  const bool headless = (argc > 3) ? (std::atoi(argv[3]) != 0) : false;

  std::cout << "OpenCV version: " << CV_VERSION << "\n";

  camera_intrinsics::ChessboardDetector::Ptr chessboard_detector =
      std::make_unique<camera_intrinsics::ChessboardDetector>(board_size);

#if defined(__linux__)
  cv::VideoCapture cap(device_index, cv::CAP_V4L2);
  if (!cap.isOpened())
  {
    cap.open(device_index);  // fallback to default backend
  }
#else
  cv::VideoCapture cap(device_index);
#endif

  if (!cap.isOpened())
  {
    std::cerr << "Could not open camera index " << device_index << "\n";
    return 1;
  }

  cv::Mat frame;
  std::vector<cv::Point2f> corners;

  while (true)
  {
    if (!cap.read(frame) || frame.empty())
      break;

    bool found = chessboard_detector->detect(frame, corners);
    if (found)
    {
      cv::drawChessboardCorners(frame, board_size, corners, found);

      std::cout << "Detected " << corners.size() << " corners\n";
    }

    cv::imshow("Chessboard Detection", frame);

    if (cv::waitKey(1) == 27)
      break;
  }

  cap.release();
  cv::destroyAllWindows();

  return 0;
}