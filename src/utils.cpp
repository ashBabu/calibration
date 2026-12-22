
#include <calibration/utils.hpp>
#include <iomanip>
#include <sstream>

namespace camera_intrinsics{

bool loadCalibrationConfig(
    const std::string& filename,
    CalibrationConfig& config)
    {
        cv::FileStorage fs(filename, cv::FileStorage::READ);

        if (!fs.isOpened())
        {
            std::cerr << "Could not open configuration file: "
                    << filename << "\n";
            return false;
        }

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

            if (!width.isInt() || !height.isInt() ||
                static_cast<int>(width) <= 0 || static_cast<int>(height) <= 0)
            {
                std::cerr << "Invalid 'camera' section in YAML: "
                        << "width and height must be positive integers\n";
                return false;
            }

            config.camera_resolution = cv::Size(
                static_cast<int>(width), static_cast<int>(height));
        }

        return true;
    }

// ------------------------------------------------------------
// Process one image and collect calibration points
// ------------------------------------------------------------

bool processImage(
    const cv::Mat& image,
    camera_intrinsics::ChessboardDetector& detector,
    const std::vector<cv::Point3f>& object_points,
    std::vector<std::vector<cv::Point3f>>& all_object_points,
    std::vector<std::vector<cv::Point2f>>& all_image_points)
    {
        std::vector<cv::Point2f> corners;

        if (!detector.detect(image, corners))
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

        std::cout << "Accepted calibration sample: "
                << all_image_points.size() << "\n";

        return true;
    }


// ------------------------------------------------------------
// Directory mode
// ------------------------------------------------------------

void processDirectory(
    const std::string& directory,
    camera_intrinsics::ChessboardDetector& detector,
    const std::vector<cv::Point3f>& object_points,
    std::vector<std::vector<cv::Point3f>>& all_object_points,
    std::vector<std::vector<cv::Point2f>>& all_image_points, 
    cv::Size& image_size, 
    std::vector<std::string>& image_filenames)
    {
        std::vector<cv::String> image_files;

        cv::glob(directory + "/*", image_files, false);

        std::sort(image_files.begin(), image_files.end());

        std::cout << "Found " << image_files.size()
                << " files\n";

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
                std::cerr << "Image dimensions differ from previous images: "
                        << filename << "\n";
                continue;
            }

            std::vector<cv::Point2f> corners;

            if (detector.detect(image, corners))
            {
                if (corners.size() != object_points.size())
                    continue;

                all_object_points.push_back(object_points);
                all_image_points.push_back(corners);
                image_filenames.push_back(filename);

                cv::drawChessboardCorners(
                    image,
                    cv::Size(9, 6),
                    corners,
                    true
                );

                std::cout << "Accepted: " << filename << "\n";
            }
            else
            {
                std::cout << "Chessboard not detected: "
                        << filename << "\n";
            }

            cv::imshow("Chessboard Detection", image);
            cv::waitKey(300);
        }

        cv::destroyAllWindows();
    }


// ------------------------------------------------------------
// Live camera mode
// ------------------------------------------------------------

void processCamera(
    int camera_index,
    const cv::Size& requested_resolution,
    camera_intrinsics::ChessboardDetector& detector,
    const std::vector<cv::Point3f>& object_points,
    std::vector<std::vector<cv::Point3f>>& all_object_points,
    std::vector<std::vector<cv::Point2f>>& all_image_points, 
    cv::Size& image_size, 
    std::vector<std::string>& image_filenames)
    {
        cv::VideoCapture cap(camera_index, cv::CAP_V4L2);

        if (!cap.isOpened())
        {
            std::cerr << "Could not open camera "
                    << camera_index << "\n";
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
                if (!requested_resolution.empty() &&
                    frame.size() != requested_resolution)
                {
                    std::cerr << "Camera does not support "
                            << requested_resolution.width << " x "
                            << requested_resolution.height
                            << ", it delivered "
                            << frame.cols << " x " << frame.rows << "\n";
                    break;
                }

                image_size = frame.size();
            }

            std::vector<cv::Point2f> corners;

            const bool found = detector.detect(frame, corners);

            if (found)
            {
                cv::drawChessboardCorners(
                    frame,
                    cv::Size(9, 6),
                    corners,
                    true
                );
            }

            cv::putText(
                frame,
                found ? "SPACE: Accept sample and save | ESC: Finish"
                    : "Chessboard not detected | ESC: Finish",
                cv::Point(20, 30),
                cv::FONT_HERSHEY_SIMPLEX,
                0.6,
                cv::Scalar(0, 255, 0),
                2
            );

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

                filename << "pics/calibration/calib_"
                        << std::setw(3) << std::setfill('0')
                        << image_count++ << ".png";

                cv::imwrite(filename.str(), original_frame);
                std::cout << "Saved: " << filename.str() << '\n';
                image_filenames.push_back(filename.str());    
                std::cout << "Accepted calibration sample: "
                        << all_image_points.size() << "\n";
            }
        }

        cap.release();
        cv::destroyAllWindows();
    }

void getReprojectionError(
    const std::vector<std::vector<cv::Point3f>>& all_object_points, 
    const std::vector<std::vector<cv::Point2f>>& all_image_points,
    const std::vector<std::string>& image_filenames,
    const cv::Mat& camera_matrix,
    const cv::Mat& distortion_coefficients,
    const std::vector<cv::Mat>& rvecs,
    const std::vector<cv::Mat>& tvecs
    )
    {
        // Calculate reprojection error for each view
        double total_error = 0.0;
        size_t total_points = 0;

        for (size_t i = 0; i < all_object_points.size(); ++i)
        {
            std::vector<cv::Point2f> projected_points;

            cv::projectPoints(
                all_object_points[i],
                rvecs[i],
                tvecs[i],
                camera_matrix,
                distortion_coefficients,
                projected_points
            );

            double view_error = 0.0;

            for (size_t j = 0; j < projected_points.size(); ++j)
            {
                const cv::Point2f difference =
                    all_image_points[i][j] - projected_points[j];

                view_error += difference.dot(difference);
            }

            total_error += view_error;
            total_points += projected_points.size();

            const double view_rms =
                std::sqrt(view_error / projected_points.size());

            std::cout << "View " << i
                << " [" << image_filenames[i] << "]"
                << " reprojection RMS: "
                << view_rms << " pixels\n";
        }

        const double overall_error =
            std::sqrt(total_error / total_points);

        std::cout << "\nOverall reprojection RMS: "
                << overall_error << " pixels\n";
    }
}
