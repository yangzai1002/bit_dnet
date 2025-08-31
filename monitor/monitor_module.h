#ifndef _MONITOR_MODULE_H
#define _MONITOR_MODULE_H

#include <common++/global_logger.h>
#include <common/ugv_topics.h>
#include <shudao.h>
#include <sys/stat.h>  //for mkdir access
#include <sys/types.h> //
#include <sys/time.h>

// #define  ADDR_HEART_BEAT_IPC  "ipc://ADDR_HEART_BEAT_IPC" //接受模块心跳 axy
// #define  ADDR_MODULE_STATUS_IPC "ipc://ADDR_MODULE_STATUS_IPC"//模块状态信息 axy
#define  TYPE_HEART_BEAT       211
#define  TIMEOUT_VALUE         1000

using namespace cngicuvc::messages;
using namespace std;

class MonitorModule: public dnet_task_t
{
private:
    /* data */
    dnet_socket_t sub_sock;	 //用于接收驱动程序的心跳数据
    dnet_socket_t pub_sock;  //用于发送
    dnet_socket_t pub_sock1;  //用于发送急停

     int onInit();//初始化socket对象

     void check_timer();
     void task0RecvPackage();
     void task1SendPackage();
     void AllModuleIsActive();
public:
    MonitorModule();
    ~MonitorModule();
   
    void task0_loop();
	void task1_loop();

private:
    cngicuvc::messages::HeartBeat *mHeart_data;
    cngicuvc::messages::Header mHeader;
    u_int mPlatformHeartBeat;
    u_int mHMIHeartBeat;   
    u_int mPerceptionProHeartBeat;
    u_int mXWGIHeartBeat;
    // u_int mPlanControlHeartBeat;
    u_int mPlanHeartBeat;
    u_int mControlHeartBeat;
    u_int mLogGisHeartBeat;
    u_int mSituationHeartBeat;

    int64_t recv_platform_time;
    int64_t recv_hmi_time;
    int64_t recv_perception_time;
    int64_t recv_ins_time;
    int64_t recv_plan_time;
    int64_t recv_control_time;
    int64_t recv_gis_time;
    int64_t recv_situation_time;

    short int history_module_status_;

    cngicuvc::messages::ModuleStatus mModuleStatus;  

    dnet_msg_t mMsgData0; 
    dnet_msg_t mMsgData1, mMsgData2;  
	dnet_mutex_t locker;

    int mAllModuleIsActive;
};





#endif
