cmake_minimum_required(VERSION 3.21)
project(drone-lightshow-firmware LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

include(CTest)

if(BUILD_TESTING)
	add_subdirectory(external/unity)
	add_library(fff INTERFACE)
	target_include_directories(fff INTERFACE external/fff)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)
add_subdirectory(firmware)
