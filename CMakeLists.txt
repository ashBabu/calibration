cmake_minimum_required(VERSION 3.8)
project(calibration)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED )

include_directories(
    include
)

add_executable(camera_intrinsics
    src/chessboard_detector.cpp
    src/chessboard_geometry.cpp
    src/utils.cpp
    src/camera_intrinsics.cpp
)
target_include_directories(camera_intrinsics
    PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_intrinsics
    ${OpenCV_LIBS}
)

install(TARGETS
    camera_intrinsics
    DESTINATION camera_intrinsics
)

option(BUILD_CAMERA_CHECK "Build interactive camera hardware check tool" OFF)

if(BUILD_CAMERA_CHECK)
    find_package(OpenCV REQUIRED COMPONENTS core highgui videoio)

    add_executable(open_camera tools/open_camera.cpp)
    target_link_libraries(open_camera PRIVATE
        opencv_core
        opencv_highgui
        opencv_videoio
    )
    install(TARGETS
        open_camera
        DESTINATION open_camera
    )

    add_executable(detect_chessboard 
        src/chessboard_detector.cpp
        tools/detect_chessboard.cpp
    )

    target_link_libraries(detect_chessboard PRIVATE
        ${OpenCV_LIBS}
    )
    install(TARGETS
        detect_chessboard
        DESTINATION detect_chessboard
    )
endif()