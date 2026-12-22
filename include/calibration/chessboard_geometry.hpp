#pragma once

#include <opencv2/core.hpp>
#include <vector>

namespace camera_intrinsics {
    std::vector<cv::Point3f> generateChessboardObjectPoints(
    const cv::Size& board_size,
    float square_size
);
}