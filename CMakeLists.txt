cmake_minimum_required(VERSION 3.22)

add_compile_options(-fdiagnostics-color=always)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Keep the existing firmware filename for local flashing scripts.
project(00_basic)
