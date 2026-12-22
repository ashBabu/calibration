#include <cstdlib>
#include <iostream>
#include <opencv2/opencv.hpp>

int main(int argc, char** argv) {
    const int device_index = (argc > 1) ? std::atoi(argv[1]) : 0;
    const int max_frames   = (argc > 2) ? std::atoi(argv[2]) : 0; // 0 = until ESC
    const bool headless    = (argc > 3) ? (std::atoi(argv[3]) != 0) : false;

    std::cout << "OpenCV version: " << CV_VERSION << "\n";

#if defined(__linux__)
    cv::VideoCapture cap(device_index, cv::CAP_V4L2);
    if (!cap.isOpened()) {
        cap.open(device_index); // fallback to default backend
    }
#else
    cv::VideoCapture cap(device_index);
#endif

    if (!cap.isOpened()) {
        std::cerr << "Could not open camera index " << device_index << "\n";
        return 1;
    }

    cv::Mat frame;
    int grabbed = 0;

    while (true) {
        if (!cap.read(frame) || frame.empty()) {
            std::cerr << "Failed to grab frame\n";
            return 1;
        }
        ++grabbed;

        if (!headless) {
            cv::imshow("Camera", frame);
            const int key = cv::waitKey(1) & 0xFF;
            if (key == 27 || key == 'q') {
                break;
            }
        }

        if (max_frames > 0 && grabbed >= max_frames) {
            break;
        }
    }

    if (!headless) {
        cv::destroyAllWindows();
    }

    std::cout << "Camera check passed (" << grabbed << " frames)\n";
    return 0;
}