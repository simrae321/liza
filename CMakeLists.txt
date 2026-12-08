# Liza: an audio spectrum analyser for the ESP32-P4 7" board (Waveshare ESP32-P4-WIFI6-Touch-LCD-7B).
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

add_compile_options(-Wno-format)
add_compile_options(-Wno-unused-function)
project(liza)
