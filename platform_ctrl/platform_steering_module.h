/**
 * @file
 * @brief  Head file for class PlatformSteeringModule.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */
#ifndef CNGICUVC_PLATFORM_STEERING_MODULE_H
#define CNGICUVC_PLATFORM_STEERING_MODULE_H

#include <sys/types.h>
#include <sys/socket.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <string.h>
#include <unistd.h>
#include <netinet/in.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <stdarg.h>
#include <fcntl.h>
#include <sys/time.h>
//#include <common/globalvariables.h>

#include <common/ugv_topics.h>
#include <shudao.h>
#include <sys/stat.h> //axy

#include <fstream> //yu
#include <algorithm>
#include <chrono>

#include <iomanip>
//#include<io.h>

#include <iostream>
#include <dirent.h>
#include <vector>

//BOOST
#include <boost/tokenizer.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/format.hpp>
#include <boost/lexical_cast.hpp>

#define FREQ_PLATFORMCONTRAL 100 //  1000/50Hz
#define BUFFER_SIZE 1024
// #define  ADDR_HEART_BEAT_IPC  "ipc://ADDR_HEART_BEAT_IPC" //接受模块心跳 axy
// #define ADDR_PLATFORM_DATA_IPC "ipc://ADDR_PLATFORM_DATA_IPC" axy

#define __CONF_PLATFORM_DEBUG_MODE__

using namespace cngicuvc::messages;
using namespace std;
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


static int64_t gtm()
{
	struct timeval tm;
	gettimeofday(&tm, 0);
	int64_t re = (((int64_t)tm.tv_sec) * 1000 * 1000 + tm.tv_usec);
	return re;
}

namespace cngicuvc
{
	struct ControlCmdFrame
	{
		uint16_t head;
		uint16_t type;
		uint8_t length;
		int16_t velocity;
		int16_t curvature;
		uint8_t check_sum;
	};

	struct DataBackup
	{
		double mileage;
		double mileage_total;
		double working_time_total;
		double working_time_engine;
		double working_time_generator;
		double working_time_load;
	};

	class PlatformSteeringModule : public dnet_task_t
	{
	public:
		PlatformSteeringModule();
		~PlatformSteeringModule();
		void task0_loop();
		void task1_loop();
		void task0RecvPackage();
		void task1SendCommandToChassis();
		void task2_loop();
		void test2_recvPackage();
		void task3_loop();
		void test3_recvPackage();
		void task4_loop();
		void test4_dataRecord();

		void send_heartBeatData();
		void get_threadID(pthread_t *threadID);
		void check_threadStatus(int threadnum, int kill_ret);
		bool GetAllFiles(const std::string& dir_in, std::vector<std::string>& files);
		void deleteFile(string& path);
	private:
		void onInit();
		void setUpConnection();
		double getDoubleTime();
		long long int getCurrentTime();

		dnet_socket_t subscriber, subscriber1, subscriberLocatorData;
		dnet_rwbuf_t mControlCommandRaw;

		bool mUpModuleHasExit;
		FILE *mFilePtr;

		cngicuvc::messages::PlatformSteeringCommand mPlatformSteeringCommand;
		// ControlCmdFrame mFrame;

		struct sockaddr_in mServerSockaddr, mpeer;
		socklen_t mSinSize;
		int mClientFd;
		bool mConnected;
		unsigned char mSendBuffer[64];

	private: // add by lb
		dnet_msg_t mMsgHead0, mMsgData0;
		dnet_msg_t mMsgHead1, mMsgData1;
		dnet_msg_t mMsgData2;
		dnet_msg_t mMsgData4;
		dnet_msg_t mMsgData5;
		dnet_msg_t mMsgData6;
		int mAllModuleIsActive;
		double last_mile;
		double elapsed_milliseconds;
		std::ofstream logFileOut, logFileBackupOut,platformStatusRecord;
		std::ofstream mileageDataBackupFile;
		double current_speed;
		const string kMileageFile,kMileageBackupFile;

		dnet_timer_t mtimer;
		unsigned char mReceiveBuf[BUFFER_SIZE];
		double mReceivedTime;
		double mCurrentTime;
		bool mStartBeat = false;
		uint8_t mNetConnected;
		dnet_socket_t mPubscriber;
		dnet_socket_t mPubToHMI;
		dnet_socket_t mHeartBeat;
		dnet_socket_t mPubSpeedCurvToHMI;

		cngicuvc::messages::Header mHeart_header;
		cngicuvc::messages::HeartBeat mHeart_data;
		cngicuvc::messages::PlatformSteeringCommand mPlatformSteeringData;
		cngicuvc::messages::PlatformSteeringCommand mPlatformToCannetData;

		void setnonblocking(int sockfd); //设置非阻塞

		double working_time_total;
		double working_time_engine;
		double working_time_generator;
		double working_time_load;
		double mileage_total;

		double working_time_total_b;
		double working_time_engine_b;
		double working_time_generator_b;
		double working_time_load_b;
		double mileage_total_b;

		uint16_t speed_vehicle;

		uint32_t mStartTimePower, mEndTimePower, mStartTimeTemp;
		uint32_t mStartTimeGenerator, mEndTimeGenerator;
		long long int init_time_load, init_time_engine, init_time_generator, init_time_vehicle;
		long long int end_time_load, end_time_engine, end_time_generator, end_time_vehicle;

		bool flag_load, flag_vehicle, flag_generator, flag_engine;

		u_char current_generator;
		u_char speed_engine;
		u_char power_on_load;
		u_char power_on_vehicle;

		MileageFeedback mMileageFeedbackInfo;
		uint64_t start_time;

		double ImuSpeed;
		string speed_path;

		void CreateDataRecordFile();
		void ReadMileageData_other();
		long long int startDataRecord, endDataRecord, Timestamp;
		void recvCANNetData();

		u_char IsActivatedCANNet; // 0-不使能1-使能
		u_char DrivingMode;		  // 0-待机 1-遥控驾驶 2-自主行驶3-值守
		u_char SpeedLimit;		  // 0~60km/h
		u_char GearMode;
		int8_t SteeringAngleStatus;	  //数据偏差-100 实际值范围-100~100 0~100：左转 -100~0：右转
		int8_t ThrottleBrakeStatus;	  //数据偏差-100 实际值范围-100~100 0~100：油门 -100~0：制动
		u_char IsOnlineRemoteControl; // 0-255
		u_char PlatformManeuveringStatus;
		uint16_t SpeedActual;
		u_char SystemVoltage;
		u_char BatterySOC;
		u_char OilRemaining;
		uint16_t BatteryCurrent;
		u_char GeneratorCurrent;
		u_char EngineSpeed;
		u_char IsActivatedHighVoltage;
		u_char PlatformFaultLevel;
		u_char IsNormalPlatformComponents;
		u_char PlatformControlMode;
		u_char IsOnlinePlatformStatus;
		double Longitude;
		double Latitude;
		double Height;
		double Yaw;
		double Pitch;
		double Roll;

		cngicuvc::messages::LocatorData ins_info;
		string DataRecordPath;
		char nameDataRecord[256];

		bool flagRemoteControl;
		bool flagVehilceStatus;

		void GetFileNames(string path, vector<string> &files);
		bool Remove(std::string file_name);
		void DeleteDataRecord();

		long int stringtolong(std::string str);
		string longtostring(long int t);

		cngicuvc::messages::GISInfo gis_info; // 7个标志位+局部路径点[301]
		int down_grade_flag;
		unsigned char gis_status;
		int64_t write_time;
		long long int pretime = 0;

		u_char ErrorPartNum;
		u_char ErrorNum1;
		u_char ErrorNum2;
		u_char ErrorNum3;
		u_char ErrorNum4;
		u_char ErrorNum5;
		u_char ErrorNum6;
		u_char ErrorNum7;
		u_char ErrorNum8;
		u_char ErrorNum9;
		u_char ErrorNum10;
		u_char ErrorNum11;
		u_char ErrorNum12;
		u_char ErrorNum13;
        u_char TempMaxBMS_;
    	u_char TempMinBMS_;
        u_char TempWaterAPU_;
        u_char TempMotorAPU_;
        u_char TempControllerAPU_;
        u_char TempM1MCU_;
        u_char TempM1ControllerMCU_;
        u_char TempM2MCU_;
        u_char TempM2ControllerMCU_;
        u_char PressEnergyAccumulator_;
        u_char PressBrake_;

        int TempMaxBMS = 0;
        int TempMinBMS = 0;
        int TempWaterAPU = 0;
        int TempMotorAPU = 0;
        int TempControllerAPU = 0;
        int TempM1MCU = 0;
        int TempM1ControllerMCU = 0;
        int TempM2MCU  = 0;
        int TempM2ControllerMCU = 0;
        int PressEnergyAccumulator = 0;
        int PressBrake = 0;
	};

} // end cngicuvc
#endif
