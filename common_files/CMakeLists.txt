CMAKE_MINIMUM_REQUIRED(VERSION 2.8)

PROJECT(common)
#SET(ALL_PROJECT_TOPLEVEL_PATH "$ENV{HOME}/${PROJECT_NAME}/")
option(COMPILE_LIB "Compile the lib or not" ON)
aux_source_directory("src/common" COMMON_SRC)
aux_source_directory("src/common++" COMMON++_SRC)

#INCLUDE_DIRECTORIES(${ALL_PROJECT_TOPLEVEL_PATH}/include/)
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR})
##
## Define targets.

set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
##
if(${COMPILE_LIB})
	ADD_LIBRARY(common SHARED ${COMMON_SRC})
	ADD_LIBRARY(common++ SHARED ${COMMON++_SRC})
	TARGET_LINK_LIBRARIES(common++ common jpeg)
	TARGET_LINK_LIBRARIES(common++ opencv_core opencv_highgui boost_thread boost_system pthread)
endif(${COMPILE_LIB})	
	
