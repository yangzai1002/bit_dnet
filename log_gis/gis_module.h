#ifndef GIT_MODULE_H
#define GIS_MODULE_H
#include "shudao.h"
#include "RoadModel.h"
#include "transfer.h"
// #include "GISInfo.h"
// #include "InsInfo.h"
// #include "MissionPath.h"
// #include "DriveMode.h"
// #include "TrackTarget.h"
#include "common/ugv_topics.h"
#include <sys/time.h>
#include <vector>
#include <sstream>
#include <fstream>
#include <stdio.h>
#include <string.h>
// #include <opencv2/core/core.hpp>
// #include <opencv2/imgproc/imgproc.hpp>
// #include <opencv2/highgui/highgui.hpp>
// #include <opencv/cv.hpp>
#include <opencv2/opencv.hpp>

using namespace std;
using namespace cngicuvc::messages;
using namespace cngicuvc;

constexpr int MAXOFFSET = 10;
constexpr int MINOFFSET = -10;

static int64_t gtm(){
	struct timeval tm;
	gettimeofday(&tm, 0);
	int64_t re = (((int64_t)tm.tv_sec)*1000*1000 + tm.tv_usec);
    return re;
}

class GISModule: public dnet_task_t{
    public:
        GISModule();
        void onInit();
        cv::Mat img;
        const double gOFFSET;
        RoadModel r_hermite;
        vector<double> global_path_x;
        vector<double> global_path_y;
        vector<double> received_path_x;
        vector<double> received_path_y;

        vector<float> received_targetspeed;
        vector<float> received_targetspeedresult;
        vector<char> received_obstacle;
        vector<char> received_obstacleresult;

        vector<char> received_hole_location;
        vector<char> received_hole_locationresult;

        vector<char> received_accelerator;
        vector<char> received_acceleratorresult;

        vector<int> received_turn;
        vector<int> received_turnresult;

        float lastx;
        float lasty;
        int gis_init_flag;
        double pos_x;
        double pos_y;
        double pos_yaw;
        double t_pos_x;
        double t_pos_y;
        double t_pos_yaw;
        int status;
        int status_first;
        int status_second;
        char deratedflag; 
        char circlingflag; 
        char start_id_flag;
        char obstacleflag;
        char hole_locationflag;
        char acceleratorflag;
        int turnflag;

        const double Distance_Global;

        double end_posx; //配合返航距离
        double end_posy; //配合返航距离
        bool return_flag; //配合返航距离

        bool strat_flag;
        bool onetime_flag;
        long start_ID;
        long modechange_ID;

        float g_maxspeed;
        float g_maxspeedtemp;

        int ins_break_down_watchdog;
        int missionpath_break_down_watchdog;

        // ***车辆信息
        //车辆x.y 转换成3000坐标系
        float position_x;
        float position_y;
        float position_z;
        float velocity_x;
        float velocity_y;
        float velocity_z;

        //车辆lidar坐标系下的值
        float position_lidar_x;
        float position_lidar_y;

        deque<float> his_tarx;
        deque<float> his_tary;
        int histarnum;
        double his_pos_x ;
        double his_pos_y ;
        double his_pos_yaw ;

        Init Initflags;
        DataFromINS Datains;
        _soPoint PresentPoint;//当前点xy坐标
        transfer tf;

        // NetStatusAndNavigateMode offset
        int left_right_offset;
        int up_down_offset;

        char UTMLetterDesignator(double Lat);
        void LLtoUTM(double Lat, double Long, PUTM_T UTM_T);
        int writelog(string filename,double x,double y,bool firstflag);
        int readlog(string filename);
        void pub_gis(double x,double y,int sentpath=1);
        // ros callback
        void getpos(cngicuvc::messages::LocatorData*);
        void getmode(cngicuvc::messages::NetStatusAndNavigateMode*);
        void getpath(cngicuvc::messages::MissionPath*);
        // void getvehicletarget(TrackTarget*);

        double twopoints_distance(double x1, double y1, double x2, double y2);//求两个任务点之间的距离
        void InitHermite();
        void ParameterSetBeforeSendToUDP();
        long long int getCurrentTime();

        dnet_socket_t sub_localdata;
        dnet_socket_t pub_GISCmd;
        dnet_socket_t pub_TrackingDeviation; //超过10米误差
        cngicuvc::messages::plantoHMI plantoHMIdata;
        void task0_loop() override;
        void task1_loop() override;
        void receive_local_data();
        cngicuvc::messages::LocatorData ins_info;
        cngicuvc::messages::GISInfo pub_msg;
        // TrackTarget track_target;
        cngicuvc::messages::MissionPath mission_path;
        cngicuvc::messages::NetStatusAndNavigateMode drive_mode;
        //add heart by zm on 21.12.06
        void send_heartBeatData();
        dnet_socket_t mHeartBeat;
        cngicuvc::messages::Header mHeart_header;
        cngicuvc::messages::HeartBeat mHeart_data;

    	dnet_msg_t msgInfo; //消息体
        int last_offset_sigma = 0;
        int offset_sigma = 0;
        cngicuvc::messages::PlatformSteeringCommand plat_info;
};
#endif
