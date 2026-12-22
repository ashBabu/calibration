#!/usr/bin/env bash

cmake -B build -DCMAKE_INSTALL_PREFIX=install -DCMAKE_BUILD_TYPE=Debug -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DBUILD_CAMERA_CHECK=ON
cmake --build build 
cmake --install build
