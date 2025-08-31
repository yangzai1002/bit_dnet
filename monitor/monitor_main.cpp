#include <common/readconfig.h>
#include "monitor_module.h"
#include <sys/stat.h>  //axy
#include <sys/types.h> //axy
#include <sys/stat.h>  //for mkdir access
#include <dirent.h>

//BOOST
#include <boost/tokenizer.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/format.hpp>
#include <boost/lexical_cast.hpp>
/*

*/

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

typedef boost::tokenizer<boost::char_separator<char> > tokenizer;


static int FileNameFilter(const struct dirent *cur){
	std::string str(cur->d_name);
	if (str.find(".bin") != std::string::npos
			|| str.find(".pcd") != std::string::npos
			|| str.find(".png") != std::string::npos
			|| str.find(".jpg") != std::string::npos
			|| str.find(".txt") != std::string::npos
			|| str.find(".log") != std::string::npos) {
		return 1;
	}
	return 0;
}


bool GetAllFiles(const std::string& dir_in, std::vector<std::string>& files){

	if (dir_in.empty()) {
		return false;
	}
	struct stat s;
	stat(dir_in.c_str(), &s);
	if (!S_ISDIR(s.st_mode)) {
		return false;
	}
	DIR* open_dir = opendir(dir_in.c_str());
	if (NULL == open_dir) {
		std::exit(EXIT_FAILURE);
	}
	dirent* p = nullptr;
	while ((p = readdir(open_dir)) != nullptr) {
		struct stat st;
		if (p->d_name[0] != '.') {
			//因为是使用devC++ 获取windows下的文件，所以使用了 "\" ,linux下要换成"/"
			std::string name = dir_in + std::string("/")
					+ std::string(p->d_name);
			stat(name.c_str(), &st);
			if (S_ISDIR(st.st_mode)) {
				GetAllFiles(name, files);
			} else if (S_ISREG(st.st_mode)) {
				boost::char_separator<char> sepp { "." };
				tokenizer tokn(std::string(p->d_name), sepp);
				vector<string> filename_sep(tokn.begin(), tokn.end());
				string type_ = "." + filename_sep[1];
				break;
			}
		}
	}

	struct dirent **namelist;
	int n = scandir(dir_in.c_str(), &namelist, FileNameFilter, alphasort);
	if (n < 0) {
		return false;
	}
	for (int i = 0; i < n; ++i) {
		std::string filePath(namelist[i]->d_name);
		files.push_back(filePath);
		free(namelist[i]);
	};
	free(namelist);
	closedir(open_dir);
	return true;
}


void deleteFile(string& path){
	vector<string> filenames;
	GetAllFiles(path, filenames);
	cout<<"delete file path: "<<path<<" "<<filenames.size()<<endl;

	for(auto filename:filenames){
		string filepath = path + filename;
		// cout<<filepath<<endl;

		struct stat filetime;
		int ret=stat(filepath.c_str(),&filetime);
		// struct tm* p;
		// char s[256]; 
		if(-1==ret)
		{
			cout<<"get file time failed"<<endl;
			return;
		}
		int Time=(int)filetime.st_mtime;//获取文件的创建时间
		int create_time = Time + 28800;
		// time_t t=Time+28800;//相加是确保时区是正确，否则与标准时间差八小时
		// p=gmtime(&t);
		// strftime(s,80,"%Y-%m-%d %H:%M:%S",p);//以 年月 日 时 分 秒的形式输出创建时间
		// cout<<Time+28800<<" "<<s<<endl;

		timeval time;
		gettimeofday(&time,0);
		int now_time = (int)(time.tv_sec + time.tv_usec*1e-6)+ 28800;

		// t = (int)(time.tv_sec + time.tv_usec*1e-6)+ 28800;
		// p=gmtime(&t);
		// strftime(s,80,"%Y-%m-%d %H:%M:%S",p);//以 年月 日 时 分 秒的形式输出创建时间
		// cout<<t<<" "<<t+28800<<" "<<s<<endl;
		// cout<<( now_time - create_time)<<endl;
		if((now_time - create_time)>(60*60*24*7)){
			struct stat st;
			if (lstat(filepath.c_str(),&st) == -1) {
				continue;
			}
			if (S_ISREG(st.st_mode)) {
				if (unlink(filepath.c_str()) == -1) {
					continue;
				}
			}
			else if(S_ISDIR(st.st_mode)) {
				if(filename == "." || filename == "..") {
					continue;
				}
			}
		}
	}
}

int main(int argc, char* argv[])
{    
    int loggerPri = 1;
    if(argc == 2)
        loggerPri = atoi(argv[1]);
    std::cout << "loggerPri = " << loggerPri << std::endl;

	bool ret_flag;
	string loggerFile = "../logs/Monitor/MonitorModule ";//.log

	string _test_ = "../logs";
	if (access(_test_.c_str(), 0) == -1)
		mkdir(_test_.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
	string test_ = "../logs/Monitor";
	if(access(test_.c_str(), 0) == -1)
		mkdir(test_.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);

	string path = "../logs/Monitor/";
	deleteFile(path);

	string loggerData = "";
	//string loggerName = "/HMIModule.log";
	time_t t;
	struct tm *lt;
	time (&t);                      //获取Unix时间戳。
	lt = localtime (&t);         //转为时间结构。
	//fprintf (mModFilePtr, "%d/%d/%d %d:%d:%d\n",lt->tm_year+1900, lt->tm_mon+1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);            //输出结果
	char temp[256];
	sprintf(temp,"%d-%d %d:%d.log",lt->tm_mon+1, lt->tm_mday, lt->tm_hour,lt->tm_min);
	loggerData = temp;
	loggerFile = loggerFile + loggerData;
	
	std::cout << "loggerFile = " << loggerFile << std::endl;

    ret_flag = g_Logger.Init(loggerFile);
	//ret_flag = g_Logger.Init("../logs/MonitorModule.log");
	if(false == ret_flag)
	{
		fprintf(stderr, "Error: Logger creation failed, quiting program.\n");
		return 1;
	}
	/* Setting to 1 will print everything. */
    g_Logger.SetThresholdPriority(loggerPri);
    g_Logger.EnableAutoFlush();
	/* Turn off segmenting to an extreme value for testing. */
	g_Logger.SetMinSegmentSize(0);

	g_Logger.LogEvent(1, "monitor_main.cpp", "create system logger successfully!");	

	int error = ReadParameter("../configure/system_configure.xml");
	if(error!=0)
	{
		g_Logger.LogEvent(4,  "monitor_main.cpp", "Read configure parameters failed!");  
		return 0;
	}	
	
	/************************************************************************************************/
	g_Logger.LogEvent(3,  "monitor_main.cpp", "A Monitor module started!");

	printf("The monitor module started!\n");
    
	//参数及其说明
    
	MonitorModule module; 
	module.start(2);
	//module.cpumask(0x8000, 0);
	//module.cpumask(0x8000, 1);
   
	
    while(1)
	{
        //主线程 发日志
		dnet_msleepx(50);		
		g_Logger.LogEvent(3,  "monitor_main.cpp", "monitor moudle period completed!");
	}	
	module.stop();
	return 0;
}
