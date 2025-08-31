project(control)
cmake_minimum_required(VERSION 2.8)
option(COMPILE_LIB "Compile the lib or not" ON)
set(CMAKE_BUILD_TYPE "Debug")

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14 -pthread")

include_directories(${ALL_PROJECT_TOPLEVEL_PATH}/common_files)

find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})
if(${COMPILE_LIB})
	add_library(control SHARED lateral_control.cpp)
	INSTALL(TARGETS control LIBRARY DESTINATION lib/control)
else()
	link_directories(${CMAKE_CURRENT_SOURCE_DIR}/../lib/control)
	LINK_DIRECTORIES(${ALL_PROJECT_TOPLEVEL_PATH}/common_files)
endif(${COMPILE_LIB})
#link_directories(${ALL_PROJECT_TOPLEVEL_PATH}/common_files)
add_executable(${PROJECT_NAME}_main main.cpp)
TARGET_LINK_LIBRARIES(${PROJECT_NAME}_main control ${OpenCV_LIBRARIES} dnet)
# ${Boost_LIBRARIES}

