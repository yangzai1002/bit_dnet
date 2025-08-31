/**
 * @file
 * @brief  Head file for class HMIModule.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */
#ifndef CNGICUVC_HMI_MODULE_H
#define CNGICUVC_HMI_MODULE_H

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
#include <common++/coordPose.h>
#include <shudao.h>
#include <common/ugv_topics.h>
#include <cstring>
#include <sys/stat.h>  //for mkdir access
#include <sys/types.h> //

//#include <sys/types.h>
#include <dirent.h>

//BOOST
#include <boost/tokenizer.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/format.hpp>
#include <boost/lexical_cast.hpp>

#define BUFFER_SIZE 64*1024
#define REMOTELY_OCU 2
#define PROTABLE_OCU 1
#define OCU_NUM 1
#define FOUR_SIT_NUM 4
#define THREE_SIT_NUM 3
#define NO_CONTROL   0
#define PI         3.1415926535897932
#define RAD_TO_DEG (180/PI) 


//#define  ADDR_SITUATION_ENHANCEMENT_IPC  "ipc://ADDR_SITUATION_ENHANCEMENT_IPC"
using namespace cngicuvc::common;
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



namespace cngicuvc
{



	struct VehicleStateFrame
	{
		uint16_t head;
		uint16_t type;
		uint8_t length;
		int8_t pitch;
		int8_t roll;
		uint16_t yaw;
		uint32_t longitude;
		uint32_t latitude;
		uint8_t velocity;
		uint8_t check_sum;
	};

	struct MissionFrame
	{
		uint16_t head;
		uint16_t type;
		uint16_t length;
		uint16_t mission_id;
		int16_t max_velocity;
		uint16_t num_navi_point;
		std::vector<PointXYZ> navi_points;
		uint8_t check_sum;
	};

	struct HeartBeatFrame
	{
		uint16_t head;
		uint16_t type;
		uint8_t length;
		int16_t beat_count;
		uint8_t check_sum;
	};

	struct MissionResponseFrame
	{
		uint16_t head;
		uint16_t type;
		uint16_t length;
		uint16_t MissionType;
		uint16_t mission_id;
		uint16_t recvMissionFlag;
		uint16_t SepMissionID;
		uint16_t SepMissionflag;
		int16_t status;
		uint8_t check_sum;
	};

    //axy add
    struct MileageResponseFrame
    {
        uint16_t head;
        uint16_t type;
        uint8_t length;
        uint32_t mileage;
        uint32_t time_total;
        uint32_t time_engine;
        uint32_t time_generator;
        uint32_t time_load;
        u_char version_imu[8];
        u_char version_navigation[8];
        u_char version_reserved[8];//unknow
        u_char check_sum;

    };



	struct HeartBeatResponseFrame
	{
		uint16_t head;
        u_char type;
        u_char reserve;
		uint16_t length;
		uint16_t beat_count;
		uint8_t check_sum;
	};




	struct MissinControl
	{
		float MaxLimitSpeed;
		ushort MissionType;
		ushort MissionCount;
	};

	struct SituationEnhancementFrame
	{
		uint16_t head;
		uint16_t type;
		uint16_t length;
		uint16_t area_num;
	};
#pragma pack(1)
	struct Barrier
	{
		char identifies;
		char type;
		char num;
		uint16_t each_point;
	};
#pragma pack()

   //add by yanyx
	struct WeaponLoadFrame
	{
		uint32_t head_data; //固定值
		uint32_t type_id;   //类型标识，固定值
		uint32_t code_id;   //代码标识，固定值
		uint32_t reserved;  //保留
		int      longitude; //本车经度
		int      latitude;  //本车纬度
		
		uint32_t type_id1;   //类型标识，固定值
		uint32_t code_id1;   //代码标识，固定值
		uint32_t reserved1;  //保留		
		short    altitude;  //本车高度
		uint16_t active_flag; //数据有效标识
		short    heading;   //航向角度
		short    velocity;  //车速

		uint32_t type_id2;   //类型标识，固定值
		uint32_t code_id2;   //代码标识，固定值
		uint32_t reserved2;  //保留
		uint16_t year;
		uint8_t  month;
		uint8_t  day;
		uint8_t  hour;
		uint8_t  minute;
		uint8_t  second;
		uint8_t  reserved3;
		
		uint32_t crcdata;

		WeaponLoadFrame()
		{
			//head_data = 0x3C00EFCD;//注，高字节放在前
			head_data = 0x3C00EFCD;//注，高字节放在前
			type_id   = 0x00801400;
			code_id   = 0x000004A3;//000004A3
			reserved  = 0;
			type_id1   = 0x00801400;
			code_id1   = 0x000004E3;//000004E3
			reserved1  = 0;
			type_id2   = 0x00801400;//0x00801400
			code_id2   = 0x00000463;//00000463
			reserved2  = 0;
			reserved3  = 0;
			crcdata   = 0;
		}
	};

	class HMIModule : public dnet_task_t
	{	
		public:
			HMIModule();
			~HMIModule();
			void task0_loop();
			void task1_loop();
			void task2_loop();	
			void task3_loop();
			void task4_loop();	  		
			void task0_recv_mission();
			void task1_collect_state();
			void task2_Recv_PersonTracking();
			void task3_send_weaponload();
			void task4_send_Situation();

			void RecvAndReply_heartbeatframe();
			void RecvAndReply_missionframe();
			void HMItoOCU_vehiclestatus();
			void HMItoVideo_SituationEnhancement(); //add by lb
			void SituationConnect();
			void Reply_missionFrame(int &mServerFd, struct sockaddr_in &mClientSocketAddr_temp,unsigned char*mSendBuf,
socklen_t &mSinSize,short int &mAutoMode,short int &mMissionIndex,short &mRecvPathFlag,unsigned short &mSepMissionflag,unsigned short &mSepMissionID);

			void send_heartBeatData();//add by lb
			void get_threadID(pthread_t *threadID);
			void check_threadStatus(int threadnum,int kill_ret);

		private:
			void onInit();
			void setUpConnection();
			void vehicleStateCallBack(const cngicuvc::messages::VehicleState &msg);
			common::CoordPose<common::WCoord> convertLatLonToXY(double latitude, double longitude, double e0, double n0);
			double getDoubleTime();
			void setCurrentVehicleState(cngicuvc::messages::VehicleState &state);
			void getCurrentVehicleState(cngicuvc::messages::VehicleState &state);
			void Decode_status(ModuleStatus *moduleStatus);
			void receive_personposition();
			bool GetAllFiles(const std::string& dir_in, std::vector<std::string>& files);
			void deleteFile(string& path);

			struct sockaddr_in mServerSocketAddr, mProtableOCUSockAddr, mDataLoggerSockAddr, mRemotelyOCUSockAddr,mRemotelyOCUSockAddrSec, mClientSocketAddr_temp;        
			socklen_t mSinSize;
			int mServerFd;
			int mSituationFd;
			struct sockaddr_in mSituationAddr;
			bool mReConnect;
			unsigned char mReceiveBuf[BUFFER_SIZE];
			unsigned char mSendBuf[BUFFER_SIZE];
			short int mMissionIndex = 0;
			short int mMissionIndex_last = -1;

			unsigned char pre_navmode;		
			unsigned char mode_sum;
			int recv_count;

			int mHeartBeatNumFromOCU;
			int mHeartBeatNumToOCU;
			int mHeartBeatNumToOCU1;

			short int  mAutoMode;
			float speed_limit_g;
			bool start_id_flag_g;
			int select_x_g;
			int select_y_g;
			int select_count_g;
			unsigned long long mReceivedTime;
			unsigned long long mCurrentTime;
			//unsigned long long mOCU1ReceivedTime;
			unsigned long long mOCU1CurrentTime;
			bool mStartBeat;
			uint8_t mNetConnected;
	
			cngicuvc::messages::MissionPath mMissionPath;
			cngicuvc::messages::NetStatusAndNavigateMode mNetStatusNaviMode;
			cngicuvc::messages::VehicleState mVehicleState;
			dnet_rwbuf_t mLocatorDataRaw;
			dnet_rwbuf_t mPlannerReturnRaw;
			int mPointNum;
			short mMaxSpeed;
	
			common::CoordPose<common::WCoord> mOrigin;	
			
			dnet_socket_t subscriber;
			dnet_socket_t publisher;
			dnet_socket_t persontracking_pub;
			dnet_socket_t mHeartBeat;
			cngicuvc::messages::Header mHeart_header;
			cngicuvc::messages::HeartBeat mHeart_data;
			cngicuvc::messages::ModuleStatus mModuleStatus;

			FILE *mFilePtr;
			FILE *mModFilePtr;
			FILE *mLocatorFilePtr;
			FILE *mLocatorFileSendPtr;
			FILE *mTrackingDeviationFileSendPtr;
            FILE *mMileageFilePtr;

			dnet_msg_t mMsgHead0, mMsgData0;
			dnet_msg_t mMsgHead1, mMsgData1;
			dnet_msg_t mMsgHead2, mMsgData2;

			dnet_msg_t mMsgHead4, mMsgData4,mMsgHead5,mMsgData5; //persontrack state
		

			dnet_msg_t mSnd_msg0,mSnd_msg1,mSnd_msg2;

			int mOCUmark;

			unsigned short mCtrlSystemStatus;

			dnet_socket_t mSock_PersonTracking;
			dnet_msg_t msg;
			cngicuvc::messages::PersonTracking mPersonTracking;
			//add by lh
			dnet_mutex_t locker1,locker2,locker3;
			int misOCUtogether; //1 is together 0 not is together;
			dnet_socket_t  mINSalignment;
			dnet_msg_t   mMsgData3,mMsgData6,mMsgData7;
			cngicuvc::messages::LocatorData g_locator_data_msg;
			int num_rece_byte ;
			int num_send_byte ;
			unsigned short mSepMissionflag;
			int mTempPointnum;
			unsigned int mreserver;
			unsigned short mSepMissionID;
			int mSepMissionNumber;
			
			// add by yuhuachao
			dnet_timer_t mtimer;
			dnet_timer_t mtimer2;

			//add by yanyx
			int mWeaponSocket; 
			dnet_mutex_t locker;
			unsigned char mSendBuf_weapon[128];
			struct WeaponLoadFrame mWeaponloadData;
			//add by lb
			bool mInsInfoIsActive;
			unsigned char mWaitInsInfoTimes;
			dnet_msg_t mSngPer; 

			//add by lh
			char mderatedflag;  //降级标记
			char mcoopflag;     //是否绕圈跑标记

			ushort mMissionCount;  //心跳帧中的任务计数

			short mRecvPathFlag ;  //接收录点标记

			bool mfirstFrame;

			/*********add by lh********************/
			unsigned long long mOCU1ReceivedTime;  
			unsigned long long mOCU2ReceivedTime;	
			int mOCUtogetherFlag;   				

			int mProtableSendSpeedCtl;                     
			int mRemoteSendSpeedCtl;                       
			int mSendSpeedCtl_NoCtr;                              
			int mSendSpeedCtl;                              
			/**************************************/                          

			cngicuvc::messages::PathRecordFrame pathRecordFrame; //录点记录减速帧
			cngicuvc::messages::SituationalEnhancement SituationalFrame; //态势帧
            cngicuvc::messages::plantoHMI plantoHMIdata;
			cngicuvc::messages::PlatformSteeringCommand mPlatformData;
			cngicuvc::messages::Priority priority_msg;

			unsigned char mPriority;
			unsigned char Interven;

			//add by lb  
			dnet_socket_t  mSituation_sub;
                        //SituationEnhancement mSituaEnhMsg;
			dnet_msg_t mMsgHead8, mMsgData8;
			dnet_timer_t mSitTime;
			long long int getCurrentTime();//axy

            MileageFeedback mMileageFeedbackInfo;

            void HMItoOCU_mileageFeedbackInfo();

            bool flag_MileageFeedbackInfo;

            bool Remove(std::string file_name);
            bool rm_dir(std::string dir_full_path);

            u_char isRemoveDir;
            u_char isRemoveFile;
            bool flagRemoveDir;
            bool flagRemoveFile;

            InsOperation ins_operation_msg;


            uint16_t NavigationSystemStatus;
            u_char SatelliteStatus;
            u_char InertialStatus;
            uint32_t InertialFaultInfo;
            short Pitch;
            short Roll;
            uint16_t yaw;
            int32_t longitude;
            int32_t latitude;
            int16_t altitude;
            int32_t InertialSpeed;
            u_char AutonomousNavigationStop;
            u_char NumberReceivedPaths;
            uint16_t NumberWaypoints;
            int16_t PathTrackingDeviation;
			int16_t PathPlanStatus;
			int TotalRoadPoints;
			int PresentPointsIndex;
			int PercentageRoda;
			int32_t DesiredSpeed;
			int32_t DesiredCurv;
            u_char TargetFollowingType;
            u_char TargetFollowingStatus;
            int32_t LidarTargetPosX;
            int32_t LidarTargetPosY;
            int32_t LidarTargetPosZ;
            int32_t RadarTargetPosX;
            int32_t RadarTargetPosY;
            int32_t TargetVehicleSpeed;
            int32_t RelativeSpeedFront;
            uint16_t DistanceObstacleFront;
            u_char DataDestructionStatus;
            u_char RemoteControlState;

			u_char INSbversion;
			u_char INSmversion;
			u_char INSlversion;
			u_char INSvyear;
			u_char INSvmonth;
			u_char INSvday;
			u_char INSvcheck;

			uint32_t InsMileage;
			bool situation_flag;
            bool nav_stop_flag;
            bool record_path_flag;

			unsigned char navigation_stop_state = 1;
			unsigned char receive_path_num = 0;

			dnet_mutex_t trackdata_locker;
			int p_num = 30;
			int v_num = 30;
			int pos_num = 10;
			int neg_num = 10;
			int area_num = 200;
			int road_num = 6;
			unsigned char mission_valid_g_ = 0;
			unsigned char nav_mode_g_ = 0;
	};

}//end cngicuvc
#endif

