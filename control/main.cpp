#include <stdio.h>//标准输入输出头文件
// #include <ros/ros.h>//标准ros类
#include <opencv/highgui.h>
// #include <common/PlanResult.h>
// #include <common/INSInfo.h>
// #include <common/ControlResult.h>
// #include <common/PlatInfo.h>
#include <shudao.h>
#include <dnet.h>
#include <unistd.h>//POSIX系统调用
#include <sys/types.h>//基本系统数据类型
#include <arpa/inet.h>//
#include <stdlib.h>
#include <errno.h>
#include <string.h>
#include <pthread.h>
#include <mutex>
#include "lateral_control.h"//CONTROL
#include "MThread.h"
#include "common/ugv_topics.h"
// #include <std_msgs/Bool.h>
#include <chrono>
#include <sys/time.h>
//用于参数读取
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>

#define Concave_Threshold -2.4      //车辆参数宏定义
#define Mang_QU            4.8716
#define CarLeftEdge	       0.76
#define CarRightEdge      -0.91
#define CarFrontEdge       1.67
#define CarBackEdge	      -1.51
#define RESERVSPACE	       0.5
#define PI  3.14159265359

//=======================================

// ros::Publisher control_result;//---publisher

//------ parameter define from ------//
float Strategy_high[5][5] ={        //高速模糊表
        { 7, 18, 30, 40, 48},
        { 6,  15, 25, 35, 35},
        { 6,  10,  20,  22, 22},
        { 5,  6,  10,  10,  12},
        { 4,  5,  6,  7,  8}
};

float Strategy_low[5][5] ={         //低速模糊表
        //{ 7, 18, 30, 40, 48},
        //{ 6,  15, 25, 35, 35},
        //{ 6,  10,  20,  22, 22},
        //{ 5,  6,  10,  10,  12},
        //{ 4,  5,  6,  7,  8}
        //{ 8, 14, 20, 28, 35},
       // { 7, 12, 15, 20, 28},
        //{ 7, 10, 13, 16, 20},
        //{ 6,  8,  12,  13,  15},
        //{ 5,  6,  7,  8,  10}
	{ 8, 16, 23, 29, 35},
        { 7, 14, 18, 23, 28},
        { 7, 12, 15, 18, 22},
        { 6,  10, 12, 14, 16},
        { 5,  7,  9,  10,  12}	
};
/*
float Strategy_track[5][5] ={       //跟车模糊表
        { 1, 1, 1, 1, 1},
        { 0.92, 0.92, 0.92, 0.92, 0.92},
        { 0.85, 0.85, 0.85, 0.85, 0.85},
        { 0.7, 0.7, 0.7, 0.7, 0.7},
        { 0.5, 0.5, 0.5, 0.5, 0.5}
};
*/
float Strategy_track[5][5] ={       //跟车模糊表
        { 1, 1, 1, 1, 1},
        { 1, 1, 1, 1, 1},
        { 1, 1, 1, 1, 1},
        { 1, 1, 1, 1, 1},
        { 1, 1, 1, 1, 1}
};
float Strategy[5][5] ={             //原模糊表
        { 8, 10, 18, 24, 28},
        { 8,  8, 10, 20, 22},
        { 6,  6,  8,  12, 14},
        { 4,  4,  6,  7,  8},
        { 4,  4,  4,  5,  6}
};

float X1[5] = { 5, 9, 18, 25, 40 };     //模糊表一维
float X2[5] = { 2, 5, 11, 14, 17 };     //模糊表二维

float X1_high[5] = { 4, 8, 14, 20, 30 };
float X2_high[5] = { 5, 10, 20, 27, 35 };

//float X1_low[5] = { 2, 5, 9, 14, 20 };
float X1_low[5] = { 0.8, 3, 6, 10, 15 };
//float X2_low[5] = { 8, 15, 23,29, 35};
float X2_low[5] = { 5, 10, 20,30, 35};

float X1_track[5] = { 1, 4, 8, 14, 20 };
float X2_track[5] = { 5, 10, 20, 27, 35 };

LATERAL lateral(Strategy, X1, X2);        //参数初始化

float kp_angle = 0.84;          //转角参数
float kp_position = 58.0;       //位置控制参数
float qianzhan_angle = 8.0;//meter
float qianzhan_position = 0.8;//meter
float speedK = 100.0;

int timer = 0;
float pitch_angle=0.0;
int grid_dim_=600;
float m_per_cell_=0.05;
float height_diff_threshold_=0.18;
float space_lenth_threshold_=0.30;

float angle_nega_coe=29.0;          //车辆参数
float angle_nega_min=0.065;
float angle_nega_max=0.21;
float angle_posi_coe=29.0;
float angle_posi_min=0.28;
float angle_posi_max=0.40;
float height_nega_coe=27.0;
float height_nega_min=0.115;
float height_nega_max=0.21;
float height_posi_coe=27.0;
float height_posi_min=0.10;
float height_posi_max=0.21;
float deadzone_nega=10.0;
float deadzone_posi=10.0;

//传递的参数
float kp_angle_highspeed = 0.3;
float kp_angle_lowspeed = 0.3;
float kp_angle_personfollow_lowspeed = 1.8;
float kp_angle_personfollow_highspeed = 0.55;
float kp_angle_vehiclefollow = 0.3;
float speed_change_limit_ms = 0.6;
float speed_change_limit_ms_vehicle_follow = 1.0;
float kp_position_traj = 0;
float kp_position_person_vehicle = 0;

 // ****** ins ****** //
// common::INSInfo InsInfo_msg;
cngicuvc::messages::LocatorData InsInfo_msg;
bool InsInfo_rec_flag = false;
 // ****** plat ****** //
// common::PlatInfo PlatInfo_msg;
cngicuvc::messages::PlatformSteeringCommand PlatInfo_msg;
bool PlatInfo_rec_flag = false;
// ****** PlanResult ***** //
// common::PlanResult FusDec_msg;
cngicuvc::messages::PlanResult FusDec_msg;
bool FuseDec_rec_flag = false;
// publish 
cngicuvc::messages::PlatformSteeringCommand output_msg; //发布的消息
//******monitor*****//
bool all_active = false;
//*****handle_stop***//
bool handle_stop = false;
void on_mouse(int EVENT, int x, int y, int flags, void* ustc);  //鼠标回调

float speedrev_= 0;     //接收的速度
float anglerev_ = 0;        //接收的转角
vector<Point2d> local_path_pts;     //局部轨迹
long speed;
char deratedflag = 0;
unsigned char driveMode = 0;    //驾驶模式
double dis2start;
int WatchDog = 0;       //看门狗
int sendcounter = 0;

// dnet
dnet_socket_t sub_localdata;            //订阅
dnet_socket_t pub_ControlCmd;           //发布
dnet_socket_t pub_ControlHeart;         //心跳
//心跳相关
dnet_msg_t mSnd_heart_msg;
cngicuvc::messages::Header mHeart_header;
cngicuvc::messages::HeartBeat mHeart_data;

pthread_mutex_t var_mutex = PTHREAD_MUTEX_INITIALIZER;//创建互斥锁并初始化互斥锁
pthread_mutex_t watchdog_mutex = PTHREAD_MUTEX_INITIALIZER;//创建互斥锁并初始化互斥锁

#define ERR_EXIT(m) \
    do \
{ \
    perror(m); \
    exit(EXIT_FAILURE); \
    } while(0)

/// return how many ms
long long int getCurrentTime()      //获取当前时间
{
   struct timeval tv;
   gettimeofday(&tv,NULL);
   return tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

void onInit(){                      //dnet初始化
    //sub
    if( sub_localdata.sock_init(DNET_SUB, 100))     //订阅初始化
        std::cout<<"sockinit ok"<<std::endl;
    // TODO: modify address
    if( sub_localdata.sock_addr((char *)ADDR_LOCATOR_DRIVER_IPC, false))    //定位数据
		std::cout<<"socket addr ok"<<std::endl;  
    if( sub_localdata.sock_addr((char *)ADDR_PLATFORM_DATA_IPC, false))     //底盘数据
		std::cout<<"socket addr ok"<<std::endl; 
    if( sub_localdata.sock_addr((char *)ADDR_PLANRESULT_IPC, false))        //规划结果
    std::cout<<"socket addr ok"<<std::endl; 
    //pub
    pub_ControlCmd.sock_init(DNET_PUB, 100);
    pub_ControlCmd.sock_addr((char *)ADDR_AUTOCONTROL_COMMAND_IPC, true);
    pub_ControlHeart.sock_init(DNET_PUB, 100);
    pub_ControlHeart.sock_addr((char *)ADDR_HEART_BEAT_IPC, false);    //心跳
    mHeart_data.status = 0xff;      //心跳状态为1
}

// void GET_InsInfo(cngicuvc::messages::LocatorData* Ins_msg) //接收惯导数据
// {
//       InsInfo_msg = *Ins_msg;
//       InsInfo_rec_flag = true;
// }

// void GET_PlatInfo(cngicuvc::messages::PlatformSteeringCommand *Plat_msg) //接收惯导数据
// {
//       PlatInfo_msg = *Plat_msg;
//       PlatInfo_rec_flag = true;
//      // speedrev_ = PlatInfo_msg.platform_vel;
//       //anglerev_ = PlatInfo_msg.platform_curvature;
// }

// void transformFus(cngicuvc::messages::PlanResult* FusDec_sub){
// 	FusDec_msg = *FusDec_sub;
// 	FuseDec_rec_flag = true;
// }

// void GET_HeartInfo(const std_msgs::Bool::ConstPtr& All_active_msg){
// 	all_active = All_active_msg->data;
// }

void motion_control_loop(){     //运动控制
    pthread_mutex_lock(&watchdog_mutex);//上锁
	WatchDog++;               //看门狗计数
    if(WatchDog>1000)
        WatchDog = 1000;
    // if(FuseDec_rec_flag == true)
    //     WatchDog = 0;
    // FuseDec_rec_flag = false;
    pthread_mutex_unlock(&watchdog_mutex);//解锁
    local_path_pts.clear();     //ector清空
	
	pthread_mutex_lock(&var_mutex);//上锁

	speedrev_ = PlatInfo_msg.trans_vel/3.6;//InsInfo_msg.velocity_all;       //车辆速度
	InsInfo_rec_flag =false;
	cout<<"speed receive:--------" << speedrev_<<endl;
	
	Point2d Pt_tmp;

	for(int i = 0; i <= 300; i++){              //坐标转换
        Pt_tmp.x = (float)FusDec_msg.RoadPoints[i].x/50.0 - 30.0;
        Pt_tmp.y = (float)FusDec_msg.RoadPoints[i].y/50.0 - 20.0;
        local_path_pts.push_back(Pt_tmp);
	}

	speed = (long)FusDec_msg.SpeedLimit;//限速
	cout<<"########### "<<speed<<endl;
    deratedflag = FusDec_msg.deratedflag;   //降级
    driveMode = FusDec_msg.gis_status;
    dis2start = FusDec_msg.startdis;        //距离开始的距离
    FuseDec_rec_flag = false;
	pthread_mutex_unlock(&var_mutex);//解锁
    lateral.startdistance = dis2start;
    if (deratedflag == 0) {             //高速不避障
        printf("highspeed param\n");
        for(int i = 0; i<5; i++)            //模糊表赋值
            for(int j = 0; j<5; j++)
                lateral.Strategy[i][j] = Strategy_high[i][j];
        for(int i = 0; i<5; i++)
            lateral.X1[i] = X1_high[i];
        for(int i = 0; i<5; i++)
            lateral.X2[i] = X2_high[i];
        // lateral.kp_angle = 0.3;//0.72 ysc-2021-8-23
        lateral.kp_angle = kp_angle_highspeed;
        lateral.kp_position = kp_position_traj;
    }
    else {                          //低速避障
        printf("lowspeed param\n");
        for (int i = 0; i < 5; i++)         //模糊表赋值
            for (int j = 0; j < 5; j++)
                lateral.Strategy[i][j] = Strategy_low[i][j];
        for(int i = 0; i<5; i++)
            lateral.X1[i] = X1_low[i];
        for(int i = 0; i<5; i++)
            lateral.X2[i] = X2_low[i];
        // lateral.kp_angle = 0.3;
        lateral.kp_angle = kp_angle_lowspeed;
        lateral.kp_position = kp_position_traj;
    }
    
    if(driveMode == 5){         //人员跟随
	    printf("person following lowspeed param\n");
        for (int i = 0; i < 5; i++)         //模糊表赋值
            for (int j = 0; j < 5; j++)
                lateral.Strategy[i][j] = Strategy_low[i][j];
        for(int i = 0; i<5; i++)
            lateral.X1[i] = X1_low[i];
        for(int i = 0; i<5; i++)
            lateral.X2[i] = X2_low[i];
        // lateral.kp_angle = 1.8;//by txh 0407
        lateral.kp_angle = kp_angle_personfollow_lowspeed;
        lateral.kp_position = kp_position_person_vehicle;
    }

    if(driveMode == 4){        //人员跟随
	    printf("person high speed following param\n");
        for (int i = 0; i < 5; i++)         //模糊表赋值
            for (int j = 0; j < 5; j++)
                lateral.Strategy[i][j] = Strategy_track[i][j];
        for(int i = 0; i<5; i++)
            lateral.X1[i] = X1_track[i];
        for(int i = 0; i<5; i++)
            lateral.X2[i] = X2_track[i];
        // lateral.kp_angle = 0.55;//0.75;//0.90;//by txh 0507
        lateral.kp_angle = kp_angle_personfollow_highspeed;
        lateral.kp_position = kp_position_person_vehicle;
    }

    if(driveMode == 7){        //车辆跟随
	    printf("vehicle following param\n");
        for (int i = 0; i < 5; i++)         //模糊表赋值
            for (int j = 0; j < 5; j++)
                lateral.Strategy[i][j] = Strategy_track[i][j];
        for(int i = 0; i<5; i++)
            lateral.X1[i] = X1_track[i];
        for(int i = 0; i<5; i++)
            lateral.X2[i] = X2_track[i];
        // lateral.kp_angle = 0.3;//0.75;//0.90;//by txh 0507
        lateral.kp_angle = kp_angle_vehiclefollow;
        lateral.kp_position = kp_position_person_vehicle;
    }
	float Sp = (float)speed/1000.0;//km/h
    printf("speed limit = %.2f \n", Sp);
	float Spnow = (float)speedrev_*3.6;//km/h
	lateral.compute(local_path_pts,Sp,Spnow,driveMode);//横向控制

//    lateral.out_speedgoal = lateral.out_speedgoal / 3.6;
//    lateral.out_angle = lateral.out_angle/50.0 - 1;

    float out_speed =  lateral.out_speedgoal / 3.6;     //m/s
    float out_angle = lateral.out_angle/50.0 - 1;       //转向输出
	printf("out-speed = %.1f; out-angle = %.1f\n",out_speed,out_angle);
    if (out_speed < -12){           //速度输出限制幅度
        out_speed = -12;
    }
    if (out_speed > 12){            //速度输出限制幅度
        out_speed = 12;
    }
    float tmpSpeed = 0;
    if(driveMode != 7){
        tmpSpeed = speedrev_ + speed_change_limit_ms;   //缓慢起步
        if(out_speed > tmpSpeed)
        {
            out_speed = tmpSpeed;
        }
    }
    else{
        tmpSpeed = speedrev_ + speed_change_limit_ms_vehicle_follow;
        if(out_speed > tmpSpeed)
        {
            out_speed = tmpSpeed;
        }
    }
    //if(all_active == false)         //急停
    if(0)
    {
        printf("all activa\n");
        out_speed = 0;
        out_angle = 0;
    }
    //if(handle_stop == true)         //手动急停
    if(WatchDog > 20)       //
    {
        printf("plan time out. watchdog=%d\n",WatchDog);
        out_speed = 0;
        out_angle = 0;
    }
	// common::ControlResult output_msg;
    // out_speed = 456; out_angle = 456;
    output_msg.header.message_type = cngicuvc::messages::MessageType::PLATFORM_STEERING_COMMAND;    //控制指令header
    output_msg.header.time_stamp = getCurrentTime();
    output_msg.trans_vel = out_speed * 3.6;
    output_msg.curvature = out_angle;

    unsigned int sz_big = (unsigned int)sizeof(cngicuvc::messages::PlatformSteeringCommand);
    auto sz_small = (unsigned int)sizeof(cngicuvc::messages::Header);
    dnet_msg_t send_msg3;
	send_msg3.re_size(sz_big - sz_small);
    memcpy(send_msg3.data(), &output_msg.trans_vel, sz_big - sz_small);
    int send_num3 = pub_ControlCmd.send_pack(&output_msg.header, sz_small, &send_msg3);     //输出控制指令
    // control_result.publish(output_msg);
    cout << "speed_to_vehicle------" << out_speed<< endl;
    cout << "angle_to_vehicle------" << out_angle << endl;
    //心跳发送
    mHeart_header.time_stamp = getCurrentTime();
    mHeart_header.message_type = cngicuvc::messages::MessageType::CONTROL_HEART_BEAT;
	mHeart_header.seq++;	
	mSnd_heart_msg.re_data((void*)&mHeart_data,sizeof(mHeart_data));	
	//printf("mHeart_data.status = 0x%x\n",mHeart_data.status);
	pub_ControlHeart.send_pack((void*)&mHeart_header,sizeof(mHeart_header),&mSnd_heart_msg);
}

void control_display() {                //显示路径
    if(local_path_pts.empty())
	    return;
    cv::Mat Display(Size(400,400), CV_8UC3, Scalar(255,255,255)); //0.5m/cell total:40m   
	cv::circle(Display,Point(200,200),2,CV_RGB(0,0,0),-1);

	Point Pt_;
    vector<Point> Pts_;
    pthread_mutex_lock(&var_mutex);//上锁

        for(int i = 0; i <= 300; i++){
        Pt_.x = int(local_path_pts[i].x * 5.0 + 200);
        Pt_.y = int(200 - local_path_pts[i].y * 5.0);
        if(Pt_.x<0) Pt_.x=0;
        if(Pt_.x>399) Pt_.x=399;
        if(Pt_.y<0) Pt_.y=0;
        if(Pt_.y>399) Pt_.y=399;
        Pts_.push_back(Pt_);

        cv::circle(Display,Pt_,1,CV_RGB(100,100,100),-1);
        }
    pthread_mutex_unlock(&var_mutex);//解锁

    cv::circle(Display,Pts_[lateral.IndexOfControlPoint_angle],1,CV_RGB(255,0,0),-1);
    cv::circle(Display,Pts_[lateral.IndexOfCarCenter],1,CV_RGB(0,255,0),-1);
    cv::circle(Display,Pts_[lateral.IndexOfControlPoint_position],1,CV_RGB(255,0,255),-1);
    cv::circle(Display,Pts_[lateral.IndexOfFarPoint],1,CV_RGB(0,255,255),-1);

    int fontFace = FONT_HERSHEY_SIMPLEX;//FONT_HERSHEY_SIMPLEX
    float fontScale = 0.4;
    int thickness = 0.4;
    char title_data[30];
    // sprintf(title_data,"anglegoal: %.4f",lateral.out_angle/50.0 -1);
    sprintf(title_data,"anglegoal: %.4f",lateral.out_angle - 50.0);

    putText(Display, title_data, Point(12,30), fontFace, fontScale,CV_RGB(0,0,0) , thickness);
    char title_data2[30];
    sprintf(title_data2,"speedgoal: %.2f km/h",lateral.out_speedgoal);
    putText(Display, title_data2, Point(12,45), fontFace, fontScale,CV_RGB(0,0,0) , thickness);
    char title_data3[30];
    sprintf(title_data3,"deratedflag: %d",(int)deratedflag);
    putText(Display, title_data3, Point(12,60), fontFace, fontScale,CV_RGB(255,0,0) , thickness);
    char title_data4[30];
    sprintf(title_data4,"anglenow: %.2f", anglerev_);
    putText(Display, title_data4, Point(12,75), fontFace, fontScale,CV_RGB(255,0,0) , thickness);
    char title_data5[30];
    sprintf(title_data5,"speednow: %.2f km/h", speedrev_*3.6);
    putText(Display, title_data5, Point(12,90), fontFace, fontScale,CV_RGB(255,0,0) , thickness);

    char title_data6[30];
    sprintf(title_data6,"angleerr: %.2f", lateral.err_angle);
    putText(Display, title_data6, Point(12,105), fontFace, fontScale,CV_RGB(255,0,0) , thickness);
    char title_data7[30];
    sprintf(title_data7,"positionerr: %.2f", lateral.err_position);
    putText(Display, title_data7, Point(12,120), fontFace, fontScale,CV_RGB(255,0,0) , thickness);

    char title_data8[30];
    sprintf(title_data8,"anglekp: %.2f", lateral.kp_angle);
    putText(Display, title_data8, Point(12,135), fontFace, fontScale,CV_RGB(0,0,255) , thickness);
    char title_data9[30];
    sprintf(title_data9,"positionkp: %.2f", lateral.kp_position);
    putText(Display, title_data9, Point(12,150), fontFace, fontScale,CV_RGB(0,0,255) , thickness);
    char title_data10[30];
    sprintf(title_data10,"qianzhan_angle: %.2f", lateral.qianzhan_angle);
    putText(Display, title_data10, Point(12,165), fontFace, fontScale,CV_RGB(0,0,255) , thickness);
    char title_data11[30];
    sprintf(title_data11,"qianzhan_position: %.2f", lateral.qianzhan_position);
    putText(Display, title_data11, Point(12,180), fontFace, fontScale,CV_RGB(0,0,255) , thickness);
    char title_data12[30];
    sprintf(title_data12,"speedlimit: %.2f", FusDec_msg.SpeedLimit/1000.0);
    putText(Display, title_data12, Point(12,195), fontFace, fontScale,CV_RGB(0,0,255) , thickness);

    char title_data20[30];
    sprintf(title_data20,"roadpoints: %.2f", local_path_pts[lateral.IndexOfFarPoint].y);
    putText(Display, title_data20, Point(12,228), fontFace, fontScale,CV_RGB(0,0,255) , thickness);

    char title_data13[30];
    if(WatchDog > 20)
        sprintf(title_data13,"plan time out");
    else
        sprintf(title_data13,"plan is running");
    putText(Display, title_data13, Point(12,210), fontFace, fontScale,CV_RGB(0,0,255) , thickness);

    //画矩形
    cv::rectangle(Display, Point(337, 12), Point(387, 62), Scalar(0, 255, 0), -1, 8, 0);//左上角点的(x,y)，右下角点的(x,y)
    cv::rectangle(Display, Point(285, 12), Point(335, 62), Scalar(0, 0, 255), -1, 8, 0);//左上角点的(x,y)，右下角点的(x,y)
    if(handle_stop == true)
    {
        char title_data12[30];
        sprintf(title_data11,"stop");
        putText(Display, title_data11, Point(295,37), 3.0, fontScale,CV_RGB(0,0,0) , 2*thickness);
    }
    else
    {
        char title_data13[30];
        sprintf(title_data11,"go_on");
        putText(Display, title_data11, Point(347,37), 3.0, fontScale,CV_RGB(0,0,0) , 2*thickness);
    }

    namedWindow("control_display",0);
    imshow("control_display", Display);     //显示
    setMouseCallback("control_display", on_mouse, (void*)(&Display)); //调用回调函数 
    char key = waitKey(1);

    /*adjust pid*/
    if(key == 'w') //38 up 40 down 37 zuo 39 you
        lateral.kp_angle += 0.01;
        //mvalue += 2;
    else if(key == 's')
        lateral.kp_angle -= 0.01;
        //mvalue -= 2;
    else if(key == 'a')
        lateral.kp_position -= 0.1;
    else if(key == 'd')
        lateral.kp_position += 0.1;
    else if(key == 'i')
        lateral.qianzhan_angle += 0.1;
    else if(key == 'k')
        lateral.qianzhan_angle -= 0.1;
    else if(key == 'l')
        lateral.qianzhan_position += 0.1;
    else if(key == 'j')
        lateral.qianzhan_position -= 0.1;
    /**********/

}

void on_mouse(int EVENT, int x, int y, int flags, void* ustc)   //鼠标回调
{
	if((EVENT == CV_EVENT_LBUTTONDOWN)&&(flags & CV_EVENT_FLAG_CTRLKEY))//ctrl+左键点击
    {   
        if((x>1350)&&(x<1550)&&(y>50)&&(y<250))	
            handle_stop = false;
        else if((x>1140)&&(x<1340)&&(y>50)&&(y<250))	
            handle_stop = true;	
    }
}

long int cNum = 0 ;
long int dNum = 0 ;
// 25ms thread
void control_thread(){  //控制线程

    while(1){
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
        ///\brief please write your code here:
        ///\code
        motion_control_loop();
        ///\endcode

        cNum++;
        if(cNum > 10000) cNum = 0;
        if(cNum%40==0)
        std::cout<< "[1] control thread: "<<((float)cNum/40.)<<std::endl;

        std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(t2-t1).count();
        printf("Control module process time=%d ms.\n", (int)duration);
        int delta_T = 50-(int)duration;
        // sleep every interval and do the task again and again until times up
        if(delta_T > 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(delta_T));//25ms  ~40Hz

    }
}

// 100ms thread
void display_thread(){  //显示线程
    while(1){
        std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
        ///\brief please write your code here:
        ///\code
        control_display();
        ///\endcod

        dNum++;
        if(dNum > 10000) dNum = 0;
        if(dNum%10==0)
            std::cout<< "[2] display_thread: "<<((float)dNum/10.)<<std::endl;

        std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(t2-t1).count();
        int delta_T = 100-(int)duration;
        // sleep every interval and do the task again and again until times up
        if(delta_T > 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(delta_T));//100ms  10Hz
    }
}

void receive_local_data(){      //数据接收函数
    cngicuvc::messages::Header header;
    dnet_msg_t msgInfo;
    int recv_size = sub_localdata.recv_pack(&header, sizeof(header), msgInfo);  //接收
	std::cout << "receive local data size: " << recv_size << std::endl;
    if(recv_size <= 0)
        return ;
    pthread_mutex_lock(&var_mutex);//上锁
    switch(header.message_type){        //判断header
        case cngicuvc::messages::MessageType::LOCATOR_DATA:
            std::memcpy(&InsInfo_msg.wc_x, msgInfo.data(), msgInfo.size()); //定位
            InsInfo_rec_flag = true;
            break;
        case cngicuvc::messages::MessageType::PLATFORM_STEERING_COMMAND:        //底盘
            std::memcpy(&PlatInfo_msg.trans_vel, msgInfo.data(), msgInfo.size());
            printf("vel:%.2f;speed:%.2f\n",PlatInfo_msg.trans_vel,PlatInfo_msg.curvature);
            PlatInfo_rec_flag = true;
            break;
        case cngicuvc::messages::MessageType::PlanResultType:       //规划
            std::memcpy(&FusDec_msg.SpeedLimit, msgInfo.data(), msgInfo.size());
            pthread_mutex_lock(&watchdog_mutex);//上锁
            FuseDec_rec_flag = true;
            WatchDog = 0;   //看门狗清零
            pthread_mutex_unlock(&watchdog_mutex);//解锁
            break;
        default:
            cout << "\033[0;31mError receiving type\033[0m\n";
    }
    pthread_mutex_unlock(&var_mutex);//解锁
}

void receive_local_data_thread()    //数据接收线程
{
	while (1)
	{
        receive_local_data();
	}	
}

void LoadFunctionParam(std::string config_path)    //加载参数文件
{
    printf("[INFO] LoadFunctionParam \n");
    boost::property_tree::ptree pt;
    boost::property_tree::read_xml(config_path, pt);
    kp_angle_highspeed = pt.get<float>("kp_angle_highspeed");
    kp_angle_lowspeed = pt.get<float>("kp_angle_lowspeed");
    kp_angle_personfollow_lowspeed = pt.get<float>("kp_angle_personfollow_lowspeed");
    kp_angle_personfollow_highspeed = pt.get<float>("kp_angle_personfollow_highspeed");
    kp_angle_vehiclefollow = pt.get<float>("kp_angle_vehiclefollow");
    speed_change_limit_ms = pt.get<float>("speed_change_limit_ms");
    kp_position_traj = pt.get<float>("kp_position_traj");
    kp_position_person_vehicle = pt.get<float>("kp_position_person_vehicle");
}

int main(int argc, char** argv) //主函数
{
//   ros::init(argc, argv, "control_node");
//   ros::NodeHandle node;

  //------publisehr------//
//   control_result = node.advertise<common::ControlResult>("ControlResult",10);

//   ros::Subscriber FusDec_subscriber = node.subscribe("PlanResult", 10, &transformFus, ros::TransportHints().tcpNoDelay(true));//规划发的
//   ros::Subscriber InsInfo_subscriber = node.subscribe("ins_info", 10, &GET_InsInfo, ros::TransportHints().tcpNoDelay(true));//接收惯导数据
//   ros::Subscriber Heart_subscriber = node.subscribe("all_active", 10, &GET_HeartInfo, ros::TransportHints().tcpNoDelay(true));//接收monitor
//   ros::Subscriber Plat_subscriber = node.subscribe("PlatInfo", 10, &GET_PlatInfo, ros::TransportHints().tcpNoDelay(true));//接收platinfo
 // thread for control
    onInit();       //socket初始化
    LoadFunctionParam("../control/config/cfg.xml");    //加载参数
    std::thread* controlThread = new std::thread(&control_thread);  //控制线程
    std::thread* displayThread = new std::thread(&display_thread);  //显示线程
    std::thread* receive_dnet_data_thread = new std::thread(&receive_local_data_thread);    //接收线程
    std::cout << "before while\n";
//   ros::Rate loop_rate(10);
    while(1){
//        pthread_mutex_lock(&watchdog_mutex);//上锁
//        WatchDog++;
//        pthread_mutex_unlock(&watchdog_mutex);//解锁
        // if(WatchDog>4)
        //     std::cout<< "node error"<<std::endl;;
        // ros::spinOnce();
        // loop_rate.sleep(); 
        using namespace std::chrono_literals;
        std::this_thread::sleep_for(100ms); 
    }
    if(controlThread->joinable())   //控制线程结束
        controlThread->join();
    if(displayThread->joinable())   //显示线程结束
        displayThread->join();
    if(receive_dnet_data_thread->joinable())    //接收线程结束
        receive_dnet_data_thread->join();
    return 0;
}
