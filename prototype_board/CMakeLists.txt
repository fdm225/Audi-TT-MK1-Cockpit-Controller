cmake_minimum_required(VERSION 3.16)

set(CMAKE_PROJECT_INCLUDE "${CMAKE_CURRENT_LIST_DIR}/cmake/cross_archive_tools.cmake")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(tt_bsd_controller)
