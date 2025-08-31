cmake_minimum_required(VERSION 2.8)

project(plan)
option(COMPILE_LIB "Compile the lib or not" ON)
set(CMAKE_BUILD_TYPE "Debug")

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")
aux_source_directory("src" SRC_LIST)

include_directories(${ALL_PROJECT_TOPLEVEL_PATH}/common_files/common)
include_directories(msg)
include_directories(include)

find_package(OpenCV REQUIRED)
set(OpenCV_LIBS opencv_core opencv_imgproc opencv_highgui opencv_imgcodecs)
include_directories(${OpenCV_INCLUDE_DIRS})

find_package(Boost REQUIRED COMPONENTS thread system date_time)
include_directories(${Boost_INCLUDE_DIRS})

if(${COMPILE_LIB})
	add_library(plan SHARED src/avoidobstacle.cpp
							src/frame.cpp
							src/para_plan.cpp
							src/para.cpp
							src/sensor.cpp)
	INSTALL(TARGETS plan LIBRARY DESTINATION lib/plan)
else()
	link_directories(${CMAKE_CURRENT_SOURCE_DIR}/../lib/plan)
	LINK_DIRECTORIES(${ALL_PROJECT_TOPLEVEL_PATH}/common_files)
endif(${COMPILE_LIB})

add_executable(plan_main plan_main.cpp plan_module.cpp)
TARGET_LINK_LIBRARIES(plan_main plan ${OpenCV_LIBS} ${Boost_LIBRARIES} dnet pthread)
