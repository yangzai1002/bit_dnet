project(InsInfo)
cmake_minimum_required(VERSION 2.8)
option(COMPILE_LIB "Compile the lib or not" ON)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14 -pthread")
set(SOURCES_LIST
	nav_serial.cpp 	
)


# find_package( OpenCV REQUIRED )


find_package(OpenCV REQUIRED )
find_package(Boost REQUIRED COMPONENTS system filesystem thread)
include_directories(${Boost_INCLUDE_DIRS})

if(${COMPILE_LIB})
	add_library(insinfo SHARED 	naviclass.cpp
								serial.cpp
								unix.cpp)
	INSTALL(TARGETS insinfo LIBRARY DESTINATION lib/insinfo)
else()
	link_directories(${CMAKE_CURRENT_SOURCE_DIR}/../lib/insinfo)
	LINK_DIRECTORIES(${ALL_PROJECT_TOPLEVEL_PATH}/common_files)
	message(${CMAKE_CURRENT_SOURCE_DIR})
endif(${COMPILE_LIB})

add_executable(InsInfo_main ${SOURCES_LIST})
target_link_libraries(InsInfo_main dnet insinfo ${Boost_LIBRARIES} ${OpenCV_LIBS})
