#include "platform_steering_module.h"
#include "common/readconfig.h"
#include "common++/global_logger.h"

#include <signal.h>
#include <sys/stat.h>  //axy
#include <sys/types.h> //axy

Logger g_Logger; //stage: TRACE=1 Debug=2 Run=3 Warn=4 Error=5
//Configure parameters: system_configure.xml, redconfig.h, GlobalVariables.h, MainProgram.cpp
//in VoxelMapReplacer.cpp
double CONF_SINGLE_LINE_LIDAR_MAX_DETECT_DISTANCE;
//in FollowingController.cpp
double CONF_TRAJ_LENGTH_THRESHOLD;
double CONF_CURVATURE_THRESHOLD;
double CONF_LONG_PREVIEW_DISTANCE;
double CONF_SHORT_PREVIEW_DISTANCE;
double CONF_CURVATURE_GAIN;
double CONF_YAW_RATE_GAIN;
double CONF_MAX_VELOCITY;
double CONF_MAX_YAW_RATE;
//in SingleLineLidarSense.cpp
double CONF_SINGLELINE_LIDAR_RTS_X;
double CONF_SINGLELINE_LIDAR_RTS_Y;
double CONF_SINGLELINE_LIDAR_RTS_Z;
double CONF_SINGLELINE_LIDAR_RTS_ROLL;
double CONF_SINGLELINE_LIDAR_RTS_PITCH;
double CONF_SINGLELINE_LIDAR_RTS_YAW;
//in MultiLineLidarSense.cpp
double CONF_MULTILINE_LIDAR_RTS_X;
double CONF_MULTILINE_LIDAR_RTS_Y;
double CONF_MULTILINE_LIDAR_RTS_Z;
double CONF_MULTILINE_LIDAR_RTS_ROLL;
double CONF_MULTILINE_LIDAR_RTS_PITCH;
double CONF_MULTILINE_LIDAR_RTS_YAW;
//in RoadDetectorSense.cpp
double CONF_CAMERA_RTS_X;
double CONF_CAMERA_RTS_Y;
double CONF_CAMERA_RTS_Z;
double CONF_CAMERA_RTS_ROLL;
double CONF_CAMERA_RTS_PITCH;
double CONF_CAMERA_RTS_YAW;
//in HorizontalLaserClassificator.cpp
double CONF_HORIZONTAL_DETECT_OBSTACLE_HEIGHT;
//in UXM30LXEW.cpp
double CONF_UXM30LXEW_SCAN_ANGLE;
//in NDTMapClassifier.cpp
double CONF_MAX_TRAVERSE_HEIGHT;
double CONF_MAX_TRAVERSE_DEPTH;
double CONF_OCCUPANCY_THRESHOLD;
int CONF_FUSED_POINTCLOUD_FRAME_NUMBER;
double CONF_NDT_CELL_SIZE_GAIN;
//in MainProgram.cpp
int CONF_HAS_SINGLELINELIDAR_SENSE_MODULE;
int CONF_HAS_MULTIPLELINELIDAR_SENSE_MODULE;
int CONF_HAS_CAMERA_SENSE_MODULE;
//in LMS151.cpp
std::string CONF_LMS151_IP_ADDRESS;
int CONF_LMS151_PORT_NUMBER;
//in XWGI.cpp
int CONF_XWGI_COM_NUMBER;
int CONF_XWGI_COM_BAUT;
//in Communication_UDP.cpp
std::string CONF_VEHICLE_IP_ADDRESS;
int CONF_VEHICLE_COM_PORT_NUMBER;
double CONF_MAX_REMOTE_CONTROL_LINE_RATE;
double CONF_MAX_REMOTE_CONTROL_ROT_RATE;
//in MapNavigator.cpp
int CONF_IF_SHOW_LOCALMAP;
int CONF_LOCALMAP_SHOW_WIDTH;
int CONF_LOCALMAP_SHOW_LENGTH;
double CONF_LOCALMAP_ROBOT_WIDTH;
double CONF_LOCALMAP_ROBOT_LENGTH;

int CONF_GRID_MAP_SIZEX;
int CONF_GRID_MAP_SIZEY;
int CONF_GRID_MAP_SIZEZ;
double CONF_CELL_SIZEX;
double CONF_CELL_SIZEY;
double CONF_CELL_SIZEZ;
double CONF_NAVIGATION_LASER_ANGLE;
double CONF_CSPACE_OBSTACLE_RADIUS;
double CONF_CSPACE_AVOIDANCE_RADIUS;
int CONF_MAPNAV_SLEEP_TIME;
int CONF_PATH_PLANNING_SLEEP_TIME;
int CONF_LASER_TIMEOUT;
int CONF_PERFORM_ENVIRONMENT_SCAN;
double CONF_HIGH_CURVATURE;
double CONF_IMPASSIBLE_CURVATURE;
double CONF_MAX_LANE_LENGTH;
double CONF_MIN_DRIVABLE_DISTANCE_TOWARDS_COLLISION;
int CONF_NUM_OFFSETS;
double CONF_OFFSET_WIDTH;
double CONF_PARALLELISM_START_DISTANCE;
double CONF_GP_ACCELERATION;
double CONF_GP_DECELERATION;
double CONF_GP_EMERGENCY_DECELERATION;
double CONF_GP_MAX_VELOCITY;
double CONF_ORIGIN_LATITUDE;
double CONF_ORIGIN_LONGITUDE;

int CONF_PLATFORM_DEBUG_MODE;
std::string CONF_CANNET_IP_ADDRESS;
int CONF_CANNET_PORT_NUMBER;
std::string CONF_VEHICLE2_IP_ADDRESS;
int CONF_VEHICLE2_COM_PORT_NUMBER;
std::string CONF_OCU1_IP_ADDRESS;
int CONF_OCU1_PORT_NUMBER;
std::string CONF_OCU2_IP_ADDRESS;
int CONF_OCU2_PORT_NUMBER;
std::string CONF_OCU3_IP_ADDRESS;
int CONF_OCU3_PORT_NUMBER;
std::string CONF_DATALOGGER_IP_ADDRESS; //Datalogger
int CONF_DATALOGGER_PORT_NUMBER;


using namespace cngicuvc;
//using namespace boost;
int main(int argc, char *argv[])
{
	int loggerPri = 1;
	if (argc == 2)
		loggerPri = atoi(argv[1]);
	std::cout << "loggerPri = " << loggerPri << std::endl;

	bool ret_flag;
	string loggerFile = "../logs/PlatformSteering/PlatformSteeringModule "; //.log
	string loggerData = "";
	string _test_ = "../logs";
	if (access(_test_.c_str(), 0) == -1)
		mkdir(_test_.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
	string test_ = "../logs/PlatformSteering";
	if(access(test_.c_str(), 0) == -1)
		mkdir(test_.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);

	//mkdir("../logs/PlatformSteering/PlatformSteeringModule",S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
	//string loggerName = "/HMIModule.log";
	time_t t;
	struct tm *lt;
	time(&t);			//获取Unix时间戳。
	lt = localtime(&t); //转为时间结构。
	//fprintf (mModFilePtr, "%d/%d/%d %d:%d:%d\n",lt->tm_year+1900, lt->tm_mon+1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);            //输出结果
	char temp[256];
	sprintf(temp, "%d-%d %d:%d.log", lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min);
	loggerData = temp;
	loggerFile = loggerFile + loggerData;

	std::cout << "loggerFile = " << loggerFile << std::endl;

	ret_flag = g_Logger.Init(loggerFile);
	//ret_flag = g_Logger.Init("../logs/PlatformSteeringModule.log");
	if (false == ret_flag)
	{
		fprintf(stderr, "Error: Logger creation failed, quiting program.\n");
		return 1;
	}
	/* Setting to 1 will print everything. */
	g_Logger.SetThresholdPriority(loggerPri); //5-4
	g_Logger.EnableAutoFlush();
	/* Turn off segmenting to an extreme value for testing. */
	g_Logger.SetMinSegmentSize(0);
	g_Logger.LogEvent(1, "Trace", "platform_steering_main.cpp", "create system logger successfully!");

	int error = ReadParameter("../configure/system_configure.xml");
	if (error != 0)
	{
		g_Logger.LogEvent(4, "Warn", "platform_steering_main.cpp", "Read configure parameters failed!");
		return 0;
	}

	/************************************************************************************************/
	printf("The platform steering module started!\n");
	
	PlatformSteeringModule module;
	module.start(5);
	string path = test_ + "/";
	module.deleteFile(path);
	//module.priority(0, 90);
	//module.cpumask(0x2000, 0);
	//module.cpumask(0x2000, 1);
	//module.cpumask(0x2000, 2);

	while (1)
	{
		// pthread_t thread[5];
		// module.get_threadID(thread);
		// for (int i = 0; i < 5; i++)
		// {
		// 	if (!thread[i])
		// 		break;
		// 	int kill_ret = pthread_kill(thread[i], 0);
		// 	if (kill_ret == ESRCH)
		// 	{
		// 		printf("指定的线程不存在或者是已经终止\n");
		// 		g_Logger.LogEvent(5, "platform_steering_main.cpp", "thread %d has exited!", i);
		// 	}
		// 	module.check_threadStatus(i, kill_ret);
		// }
		// module.send_heartBeatData();

		dnet_msleepx(50);
		g_Logger.LogEvent(2, "Debug", "platform_steering_main.cpp", "A platform steering period completed!");
	}
	module.stop();
	return 0;
}
