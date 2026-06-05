cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Thêm 2 dòng này để tắt chế độ bắt lỗi khắt khe CHO TOÀN BỘ PROJECT
add_compile_options("-Wno-error=missing-field-initializers")
add_compile_options("-Wno-error")

project(mqtt)