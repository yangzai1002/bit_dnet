PROJECT(platform_ctrl)
CMAKE_MINIMUM_REQUIRED(VERSION 2.8)
#SET(ALL_PROJECT_TOPLEVEL_PATH "$ENV{HOME}/XGLLRobot/")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")
SET(CMAKE_BUILD_TYPE "release")
#SET(CMAKE_CXX_FLAGS_DEBUG "$ENV{CXXFLAGS} -O0 -Wall -g2 -ggdb")
#SET(CMAKE_CXX_FLAGS_RELEASE "$ENV{CXXFLAGS} -O3 -Wall")


SET(SOURCES_LIST
	platform_steering_module.cpp
	platform_steering_main.cpp
)

INCLUDE_DIRECTORIES(${ALL_PROJECT_TOPLEVEL_PATH}/common_files)
INCLUDE_DIRECTORIES(/usr/include)
INCLUDE_DIRECTORIES(/usr/include/boost)
INCLUDE_DIRECTORIES(/usr/include/pcl-1.7/)
# INCLUDE_DIRECTORIES(/usr/include/eigen3/)
INCLUDE_DIRECTORIES(/usr/include/libxml2/)
#INCLUDE_DIRECTORIES(/usr/include/c++/4.4.4/)
# INCLUDE_DIRECTORIES(/usr/local/include)
#INCLUDE_DIRECTORIES(/usr/local/include/pcl-1.7/)
INCLUDE_DIRECTORIES(/usr/local/include/eigen3/)

# LINK_DIRECTORIES(/usr/local/lib)
# LINK_DIRECTORIES(/usr/lib)
# LINK_DIRECTORIES(/usr/lib/x86_64-linux-gnu/)
LINK_DIRECTORIES(${ALL_PROJECT_TOPLEVEL_PATH}/common_files)
# LINK_DIRECTORIES(${ALL_PROJECT_TOPLEVEL_PATH}/lib-kylin/)

#ADD_DEFINITIONS("-std=c++0x")

##
## Define targets.
##
# SET(EXECUTABLE_OUTPUT_PATH ${ALL_PROJECT_TOPLEVEL_PATH}/bin)
ADD_EXECUTABLE(platform_ctrl_main ${SOURCES_LIST})

TARGET_LINK_LIBRARIES(platform_ctrl_main common common++) 
TARGET_LINK_LIBRARIES(platform_ctrl_main xml2)
TARGET_LINK_LIBRARIES(platform_ctrl_main dnet)
TARGET_LINK_LIBRARIES(platform_ctrl_main pthread)


