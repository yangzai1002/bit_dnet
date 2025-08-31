project(log_gis)
cmake_minimum_required(VERSION 2.8)
option(COMPILE_LIB "Compile the lib or not" ON)
#set(CMAKE_BUILD_TYPE "Release")

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14")
# aux_source_directory("src" SRC_LIST)

include_directories(${ALL_PROJECT_TOPLEVEL_PATH}/log_gis/include/)
include_directories(${ALL_PROJECT_TOPLEVEL_PATH}/msg)
# include_directories(include)

find_package(OpenCV REQUIRED)
# set(OpenCV_LIBS opencv_core opencv_imgproc opencv_highgui)
include_directories(${OpenCV_INCLUDE_DIRS})
# message("OpenCV_LIBRARIES: " ${OpenCV_LIBRARIES})
# message("OpenCV_LIBS: " ${OpenCV_LIBS})

# find_package(Boost REQUIRED COMPONENTS thread system date_time)
# include_directories(${Boost_INCLUDE_DIRS})

# add_library(roadmodel RoadModel.cpp)

# add_library(transfer transfer.cpp)
if(${COMPILE_LIB})
	add_library(loggis SHARED RoadModel.cpp
							  transfer.cpp)
	INSTALL(TARGETS loggis LIBRARY DESTINATION lib/loggis)
else()
	link_directories(${CMAKE_CURRENT_SOURCE_DIR}/../lib/loggis)
	LINK_DIRECTORIES(${ALL_PROJECT_TOPLEVEL_PATH}/common_files)
endif(${COMPILE_LIB})

add_executable(${PROJECT_NAME}_main gis_module.cpp gis_main.cpp)
TARGET_LINK_LIBRARIES(${PROJECT_NAME}_main loggis ${OpenCV_LIBRARIES} dnet)
# ${Boost_LIBRARIES}

#add_executable(${PROJECT_NAME}_test test.cpp gis_module.cpp RoadModel.cpp transfer.cpp)
#TARGET_LINK_LIBRARIES(${PROJECT_NAME}_test ${OpenCV_LIBRARIES} dnet)

