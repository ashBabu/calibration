#pragma once

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>  // findChessboardCorners()
#include <opencv2/imgproc.hpp>  // cvtColor()

#include <vector>
#include <memory>

namespace camera_intrinsics {

    class ChessboardDetector {
        public:
            using Ptr = std::unique_ptr<ChessboardDetector>;

            explicit ChessboardDetector(const cv::Size& board_size);
            
            ~ChessboardDetector() = default;

            bool detect(const cv::Mat& image, 
                std::vector<cv::Point2f>& corners, // in pixels
                const cv::Size& win_size = cv::Size(5, 5),
                const cv::Size& zero_zone = cv::Size(-1, -1),
                int max_iterations = 30,
                double epsilon = 0.001
            ) const;
        
        private:
            cv::Size board_size_;  // for example 9 x 6 (will have 10 x 7 outer squares. Refer readme)
    };
}