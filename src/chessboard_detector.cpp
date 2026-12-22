#include <calibration/chessboard_detector.hpp>

namespace camera_intrinsics {
    ChessboardDetector::ChessboardDetector(const cv::Size& board_size) : board_size_(board_size){

    }

    bool ChessboardDetector::detect(const cv::Mat& image, 
            std::vector<cv::Point2f>& corners,   // in pixels
            const cv::Size& win_size,
            const cv::Size& zero_zone,
            int max_iterations,
            double epsilon
            ) const {
        corners.clear();

        if (image.empty()) return false;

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
            gray,
            board_size_,
            corners,
            cv::CALIB_CB_NORMALIZE_IMAGE |
            cv::CALIB_CB_EXHAUSTIVE |
            cv::CALIB_CB_ACCURACY
        );

        return found;
    }
}