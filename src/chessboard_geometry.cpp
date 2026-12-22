#include <calibration/chessboard_geometry.hpp>

namespace camera_intrinsics {
    std::vector<cv::Point3f> generateChessboardObjectPoints(
            const cv::Size& board_size,
            float square_size) {

        std::vector<cv::Point3f> object_points;
        for (int i = 0; i < board_size.height; ++i) {
            for (int j = 0; j < board_size.width; ++j) {
                object_points.push_back(cv::Point3f(j*square_size, i*square_size, 0.0f));
            }
        }
        return object_points;
    }
}