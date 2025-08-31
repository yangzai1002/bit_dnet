/**
 * @file
 * @brief  Definition of global variables and configuration parameters used in the APP.
 * If a variable is added, it's need to modify this file, readconfig.h, system_configure.xml
 * and MainProgram.cpp
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */
 
#ifndef GOLBAL_VARIABLES_H
#define GOLBAL_VARIABLES_H
#include<string>
using namespace std;
/**
 * @brief   Declare the global variables.
*/



/**
 * @brief   Declare the configuration parameters.
*/

/**
 * @brief   Declare the configuration parameters in VoxelMapReplacer.cpp.
*/
extern double CONF_SINGLE_LINE_LIDAR_MAX_DETECT_DISTANCE;

/**
 * @brief   Declare the configuration parameters in FollowingController.cpp.
*/
extern double CONF_TRAJ_LENGTH_THRESHOLD;
extern double CONF_CURVATURE_THRESHOLD;
extern double CONF_LONG_PREVIEW_DISTANCE;
extern double CONF_SHORT_PREVIEW_DISTANCE;
extern double CONF_CURVATURE_GAIN;
extern double CONF_YAW_RATE_GAIN;
// extern double CONF_YAW_RATE_GAIN_1;
extern double CONF_MAX_VELOCITY;
extern double CONF_MAX_YAW_RATE;

/**
 * @brief   Declare the configuration parameters in SingleLineLidarSense.cpp.
*/
extern double CONF_SINGLELINE_LIDAR_RTS_X;
extern double CONF_SINGLELINE_LIDAR_RTS_Y;
extern double CONF_SINGLELINE_LIDAR_RTS_Z;
extern double CONF_SINGLELINE_LIDAR_RTS_ROLL;
extern double CONF_SINGLELINE_LIDAR_RTS_PITCH;
extern double CONF_SINGLELINE_LIDAR_RTS_YAW; 

/**
 * @brief   Declare the configuration parameters in MultiLineLidarSense.cpp.
*/
extern double CONF_MULTILINE_LIDAR_RTS_X;
extern double CONF_MULTILINE_LIDAR_RTS_Y;
extern double CONF_MULTILINE_LIDAR_RTS_Z;
extern double CONF_MULTILINE_LIDAR_RTS_ROLL;
extern double CONF_MULTILINE_LIDAR_RTS_PITCH;
extern double CONF_MULTILINE_LIDAR_RTS_YAW;

/**
 * @brief   Declare the configuration parameters in RoadDetectorSense.cpp.
*/
extern double CONF_CAMERA_RTS_X;
extern double CONF_CAMERA_RTS_Y;
extern double CONF_CAMERA_RTS_Z;
extern double CONF_CAMERA_RTS_ROLL;
extern double CONF_CAMERA_RTS_PITCH;
extern double CONF_CAMERA_RTS_YAW;

/**
 * @brief   Declare the configuration parameters in HorizontalLaserClassificator.cpp.
*/ 
extern double CONF_HORIZONTAL_DETECT_OBSTACLE_HEIGHT;

/**
 * @brief   Declare the configuration parameters in UXM30LXEW.cpp.
*/
extern double CONF_UXM30LXEW_SCAN_ANGLE;

/**
 * @brief   Declare the configuration parameters in NDTClissificator.cpp.
*/
extern double CONF_MAX_TRAVERSE_HEIGHT;
extern double CONF_MAX_TRAVERSE_DEPTH;
extern double CONF_OCCUPANCY_THRESHOLD;
extern int CONF_FUSED_POINTCLOUD_FRAME_NUMBER;
extern double CONF_NDT_CELL_SIZE_GAIN;

/**
 * @brief   Declare the configuration parameters in MainProgram.cpp.
*/
extern int CONF_HAS_SINGLELINELIDAR_SENSE_MODULE;
extern int CONF_HAS_MULTIPLELINELIDAR_SENSE_MODULE;
extern int CONF_HAS_CAMERA_SENSE_MODULE;

/**
 * @brief   Declare the configuration parameters in LMS151.cpp.
*/
extern std::string CONF_LMS151_IP_ADDRESS;
extern int CONF_LMS151_PORT_NUMBER;

/**
 * @brief   Declare the configuration parameters in XWGI.cpp.
*/
extern int CONF_XWGI_COM_NUMBER;
extern int CONF_XWGI_COM_BAUT;

/**
 * @brief   Declare the configuration parameters in Communication_UDP.cpp.
*/
extern std::string CONF_VEHICLE_IP_ADDRESS;
extern int CONF_VEHICLE_COM_PORT_NUMBER;
extern double CONF_MAX_REMOTE_CONTROL_LINE_RATE;
extern double CONF_MAX_REMOTE_CONTROL_ROT_RATE;

/**
 * @brief   Declare the configuration parameters in MapNavigator.cpp.

*/
extern int CONF_IF_SHOW_LOCALMAP;
extern int CONF_LOCALMAP_SHOW_WIDTH;
extern int CONF_LOCALMAP_SHOW_LENGTH;
extern double CONF_LOCALMAP_ROBOT_WIDTH;
extern double CONF_LOCALMAP_ROBOT_LENGTH;

extern int CONF_GRID_MAP_SIZEX;
extern int CONF_GRID_MAP_SIZEY;
extern int CONF_GRID_MAP_SIZEZ;
extern double CONF_CELL_SIZEX;
extern double CONF_CELL_SIZEY;
extern double CONF_CELL_SIZEZ;
extern double CONF_NAVIGATION_LASER_ANGLE;
extern double CONF_CSPACE_OBSTACLE_RADIUS;
extern double CONF_CSPACE_AVOIDANCE_RADIUS;
extern int CONF_MAPNAV_SLEEP_TIME;
extern int CONF_PATH_PLANNING_SLEEP_TIME;
extern int CONF_LASER_TIMEOUT;
extern int CONF_PERFORM_ENVIRONMENT_SCAN;
extern double CONF_HIGH_CURVATURE;
extern double CONF_IMPASSIBLE_CURVATURE;
extern double CONF_MAX_LANE_LENGTH;
extern double CONF_MIN_DRIVABLE_DISTANCE_TOWARDS_COLLISION;
extern int CONF_NUM_OFFSETS;
extern double CONF_OFFSET_WIDTH;
extern double CONF_PARALLELISM_START_DISTANCE;
extern double CONF_GP_ACCELERATION;
extern double CONF_GP_DECELERATION;
extern double CONF_GP_EMERGENCY_DECELERATION;
extern double CONF_GP_MAX_VELOCITY;

extern int CONF_PLATFORM_DEBUG_MODE;//axy
extern std::string CONF_CANNET_IP_ADDRESS;
extern int CONF_CANNET_PORT_NUMBER;
extern std::string CONF_VEHICLE2_IP_ADDRESS;
extern int CONF_VEHICLE2_COM_PORT_NUMBER;
extern std::string CONF_OCU2_IP_ADDRESS;
extern int CONF_OCU2_PORT_NUMBER;
extern std::string  CONF_OCU1_IP_ADDRESS;
extern int CONF_OCU1_PORT_NUMBER;
extern int CONF_DATALOGGER_PORT_NUMBER;
extern std::string  CONF_DATALOGGER_IP_ADDRESS;
extern std::string  CONF_OCU3_IP_ADDRESS;
extern int CONF_OCU3_PORT_NUMBER;

/**

 * @brief   Declare the configuration parameters about origin position.

*/
extern double CONF_ORIGIN_LATITUDE;
extern double CONF_ORIGIN_LONGITUDE;
#endif




