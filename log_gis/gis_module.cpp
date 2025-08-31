// 各种头文件
// C++标准库
// #include <fstream>
// #include <vector>
// #include <sstream>
// #include <iostream>
// #include <string>
// #include <stdio.h>

// #include <memory>
// #include <iomanip>
// #include <math.h>

/*
#include <opencv2/calib3d/calib3d.hpp>
#include <opencv2/legacy/legacy.hpp>
*/

// #include <ros/ros.h>
// #include "gis.cpp"

// #include <common/GISInfo.h>
// #include <common/INSInfo.h>
// #include <common/MissionPath.h>
// #include <common/DriveMode.h>
// /******2020.3.19 鸿 接收车辆目标的参数（开始）*******/
// #include <common/TrackTarget.h>
// /******2020.3.19 鸿 接收车辆目标的参数(结束)*******/

// #define TOPIC_MISSIONPATH "/MissionPath"
// #define TOPIC_MODE  "/DriveMode"
// #define TOPIC_INS  "/ins_info"
// #define TOPIC_GIS  "/GISInfo"
/******2020.3.19 鸿 接收车辆目标的参数（开始）*******/
//  #define TOPIC_TRACKTARGET  "/Track_Target"
/******2020.3.19 鸿 接收车辆目标的参数(结束)*******/

#include "gis_module.h"
#include <cstring>
#include <sstream>

using namespace std;
using namespace cngicuvc::messages;
using namespace cngicuvc;

// common::GISInfo pub_msg;
// ros::Subscriber sub_path;
// ros::Subscriber sub_mode;
// ros::Subscriber sub_ins;
// ros::Subscriber sub_target;
// ros::Publisher 	gis_msg_pub;

// construction
GISModule::GISModule() : Distance_Global{30.0}, received_path_x(0, 0), received_path_y(0, 0),
                         received_targetspeed(10, 0.0), received_obstacle(10, 0), received_hole_location(10, 0),
                         received_accelerator(10, 0), received_turn(10, 0), lastx{0}, lasty{0}, gis_init_flag{0},
                         pos_x{0}, pos_y{0}, pos_yaw{0}, t_pos_x{0}, t_pos_y{0}, t_pos_yaw{0}, status{0},
                         deratedflag{1}, circlingflag{0}, obstacleflag{0}, hole_locationflag{0}, acceleratorflag{0},
                         turnflag{0}, end_posx{0}, end_posy{0}, return_flag{false}, strat_flag{true},
                         onetime_flag{true}, start_ID{0}, modechange_ID{0}, g_maxspeed{0.0}, g_maxspeedtemp{0.0},
                         ins_break_down_watchdog{100}, missionpath_break_down_watchdog{0}, position_x{1500.0},
                         position_y{1000.0}, status_first{0}, status_second{0},left_right_offset{0}
                         ,up_down_offset{0}, histarnum{0},gOFFSET{25},start_id_flag(0)// 50对应1米
{
    onInit(); // 初始化
}

/// 初始化
void GISModule::onInit()
{
    // sub
    if (sub_localdata.sock_init(DNET_SUB, 100)) // 初始化订阅
        std::cout << "sockinit ok" << std::endl;
    // TODO: modify address
    if (sub_localdata.sock_addr((char *)ADDR_LOCATOR_DRIVER_IPC, false)) // 设置订阅地址
        std::cout << "socket addr ok" << std::endl;
    // if( sub_localdata.sock_addr((char *)ADDR_TRACKTARGET_IPC, false))
    // 	std::cout<<"socket addr ok"<<std::endl;
    if (sub_localdata.sock_addr((char *)ADDR_MISSION_PATH_IPC, false)) // 设置订阅地址
        std::cout << "socket addr ok" << std::endl;
    if (sub_localdata.sock_addr((char *)ADDR_NETSTATUS_NAVIMODE_IPC, false)) // 设置订阅地址
        std::cout << "socket addr ok" << std::endl;
    if (sub_localdata.sock_addr((char *)ADDR_PLATFORM_DATA_IPC, false)) // 设置订阅地址
        std::cout << "socket addr ok" << std::endl;
    // pub
    pub_GISCmd.sock_init(DNET_PUB, 100); // 初始化发布

    pub_GISCmd.sock_addr((char *)ADDR_GISINFO_IPC, true); // 设置gis发布地址
    // send heart beat
    mHeartBeat.sock_init(DNET_PUB, 10); // 初始化发布
    mHeartBeat.sock_addr((char *)ADDR_HEART_BEAT_IPC, false); // 设置心跳发布地址
    mHeart_data.status = 0xff;

    //超过10m误差
    if (pub_TrackingDeviation.sock_init(DNET_PUB, 100)) // 初始化发布
        std::cout << "sockinit ok" << std::endl;
    {
        std::cout << "socket tracking_deviation ok" << std::endl;
    }
    pub_TrackingDeviation.sock_addr((char *)ADDR_PPC_STATE_IPC, true); // 设置给hmi发布地址
}

// 发送心跳数据
void GISModule::send_heartBeatData()
{
    mHeart_header.message_type = cngicuvc::messages::MessageType::LOG_GIS_HEART_BEAT;
    mHeart_header.time_stamp = getCurrentTime();
    mHeart_header.seq++;
    dnet_msg_t send_msg((void *)&mHeart_data, sizeof(mHeart_data));
    mHeartBeat.send_pack((void *)&mHeart_header, sizeof(mHeart_header), &send_msg);
    //    cout << "----------------------------"<< endl;
}

/// return how many ms
long long int GISModule::getCurrentTime()
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

/// return utm letter
/// \param Lat  latitude
/// \return  utm letter
char GISModule::UTMLetterDesignator(double Lat)
{
    char LetterDesignator;

    if ((84 >= Lat) && (Lat >= 72))
        LetterDesignator = 'X';
    else if ((72 > Lat) && (Lat >= 64))
        LetterDesignator = 'W';
    else if ((64 > Lat) && (Lat >= 56))
        LetterDesignator = 'V';
    else if ((56 > Lat) && (Lat >= 48))
        LetterDesignator = 'U';
    else if ((48 > Lat) && (Lat >= 40))
        LetterDesignator = 'T';
    else if ((40 > Lat) && (Lat >= 32))
        LetterDesignator = 'S';
    else if ((32 > Lat) && (Lat >= 24))
        LetterDesignator = 'R';
    else if ((24 > Lat) && (Lat >= 16))
        LetterDesignator = 'Q';
    else if ((16 > Lat) && (Lat >= 8))
        LetterDesignator = 'P';
    else if ((8 > Lat) && (Lat >= 0))
        LetterDesignator = 'N';
    else if ((0 > Lat) && (Lat >= -8))
        LetterDesignator = 'M';
    else if ((-8 > Lat) && (Lat >= -16))
        LetterDesignator = 'L';
    else if ((-16 > Lat) && (Lat >= -24))
        LetterDesignator = 'K';
    else if ((-24 > Lat) && (Lat >= -32))
        LetterDesignator = 'J';
    else if ((-32 > Lat) && (Lat >= -40))
        LetterDesignator = 'H';
    else if ((-40 > Lat) && (Lat >= -48))
        LetterDesignator = 'G';
    else if ((-48 > Lat) && (Lat >= -56))
        LetterDesignator = 'F';
    else if ((-56 > Lat) && (Lat >= -64))
        LetterDesignator = 'E';
    else if ((-64 > Lat) && (Lat >= -72))
        LetterDesignator = 'D';
    else if ((-72 > Lat) && (Lat >= -80))
        LetterDesignator = 'C';
    // 'Z' is an error flag, the Latitude is outside the UTM limits
    else
        LetterDesignator = 'Z';
    return LetterDesignator;
}

/// return how many ms
/// \param Lat Latitude in decimal degrees
/// \param Long Longitude in decimal degrees
/// \param UTM_T UTM_T district
void GISModule::LLtoUTM(double Lat, double Long, PUTM_T UTM_T)
{
    double a = WGS_AXIS_A; // WGS84
    double eccSquared = UTM_E2; // WGS84
    double k0 = UTM_K0; // UTM scale factor

    double LongOrigin; // Longitude of the central meridian
    double eccPrimeSquared; // eccentricity of the ellipsoid squared
    double N, T, C, A, M; // Intermediate variables
    double UTMNorthing; // northing
    double UTMEasting; // easting
    int UTMZoneNum; // UTM zone number
    char UTMZoneChar; // UTM zone letter

    // Make sure the longitude is between -180.00 .. 179.9
    double LongTemp = (Long + 180) - (int)((Long + 180) / 360) * 360 - 180; // -180.00 .. 179.9;
    double LatRad = Lat * USERDEG2RAD; // deg2rad(Lat);
    double LongRad = LongTemp * USERDEG2RAD; // deg2rad(LongTemp);
    double LongOriginRad; // Longitude of the central meridian
    int ZoneNumber; // UTM Zone Number

    ZoneNumber = (int)((LongTemp + 180) / 6) + 1; // 1..60

    if (Lat >= 56.0 && Lat < 64.0 && LongTemp >= 3.0 && LongTemp < 12.0)
        ZoneNumber = 32;

    // Special zones for Svalbard
    if (Lat >= 72.0 && Lat < 84.0)
    {
        if (LongTemp >= 0.0 && LongTemp < 9.0)
            ZoneNumber = 31;
        else if (LongTemp >= 9.0 && LongTemp < 21.0)
            ZoneNumber = 33;
        else if (LongTemp >= 21.0 && LongTemp < 33.0)
            ZoneNumber = 35;
        else if (LongTemp >= 33.0 && LongTemp < 42.0)
            ZoneNumber = 37;
    }
    // +3 puts origin in middle of zone
    LongOrigin = (ZoneNumber - 1) * 6 - 180 + 3; // +3 puts origin in middle of zone
    LongOriginRad = LongOrigin * USERDEG2RAD; // deg2rad(LongOrigin);

    // compute the UTM Zone from the latitude and longitude
    // sprintf(UTMZone, "%d%c", ZoneNumber, UTMLetterDesignator(Lat));
    UTMZoneNum = ZoneNumber; // atoi(UTMZone);
    UTMZoneChar = UTMLetterDesignator(Lat); // UTMZone[strlen(UTMZone)-1];
    eccPrimeSquared = (eccSquared) / (1 - eccSquared); // e'2

    N = a / sqrt(1 - eccSquared * sin(LatRad) * sin(LatRad)); // p. 19
    T = tan(LatRad) * tan(LatRad); // p. 16
    C = eccPrimeSquared * cos(LatRad) * cos(LatRad); // p. 18
    A = cos(LatRad) * (LongRad - LongOriginRad); // p. 15

    M = a * ((1 - eccSquared / 4 - 3 * eccSquared * eccSquared / 64 - 5 * eccSquared * eccSquared * eccSquared / 256) * LatRad - (3 * eccSquared / 8 + 3 * eccSquared * eccSquared / 32 + 45 * eccSquared * eccSquared * eccSquared / 1024) * sin(2 * LatRad) + (15 * eccSquared * eccSquared / 256 + 45 * eccSquared * eccSquared * eccSquared / 1024) * sin(4 * LatRad) - (35 * eccSquared * eccSquared * eccSquared / 3072) * sin(6 * LatRad));    // p. 20

    UTMEasting = (double)(k0 * N * (A + (1 - T + C) * A * A * A / 6 + (5 - 18 * T + T * T + 72 * C - 58 * eccPrimeSquared) * A * A * A * A * A / 120) +
                          500000.0);

    UTMNorthing = (double)(k0 * (M + N * tan(LatRad) * (A * A / 2 + (5 - T + 9 * C + 4 * C * C) * A * A * A * A / 24 + (61 - 58 * T + T * T + 600 * C - 330 * eccPrimeSquared) * A * A * A * A * A * A / 720)));

    if (Lat < 0)
    {
        // 10000000 meter offset for southern hemisphere
        UTMNorthing += 10000000.0;
    }
    UTM_T->UTMEasting = UTMEasting; // easting
    UTM_T->UTMNorthing = UTMNorthing; // northing
    UTM_T->UTMZoneNum = UTMZoneNum; // zone number
    UTM_T->UTMZoneChar = UTMZoneChar; // zone letter
}

/// <summary>
/// \param filename The name of the file to be read.
/// \param x
/// \param y  The x and y coordinates (in meters) of the point.
/// \param firstflag  Flag to indicate if this is the first point in the file.
/// \return
int GISModule::writelog(string filename, double x, double y, bool firstflag)
{
    if(std::abs(x)<1e-3 or std::abs(y)<1e-3){
        return 0;
    }
    if (firstflag)
    { // first point
        ofstream OutFile(filename, ios::out | ios::trunc);
        OutFile << std::setprecision(12) << x << "," << y << endl;
        OutFile.close(); //关闭Test.txt文件
    }
    else
    { // not first point
        ofstream OutFile(filename, ios::out | ios::app);
        OutFile << std::setprecision(12) << x << "," << y << endl;
        OutFile.close(); //关闭Test.txt文件
    }

    return 1;
}

void GISModule::task0_loop()
{
    is_stopped[0] = false;
    while (!is_stopping[0])
    {
        receive_local_data(); // receive data from local
    }
    is_stopped[0] = true;
}

void GISModule::task1_loop()
{
    is_stopped[1] = false;
    while (!is_stopping[1])
    {
        send_heartBeatData(); // send heartBeat data to local
        dnet_msleep(100); // sleep 100ms
    }
    is_stopped[1] = true;
}

bool mode_flag = true;

/// 接受消息
void GISModule::receive_local_data()
{
     cngicuvc::messages::Header header; //消息头
    int recv_size = sub_localdata.recv_pack(&header, sizeof(header), msgInfo); //接收消息
    // std::cout << "receive local data size: " << recv_size << std::endl; //打印接收到的消息大小
    if (recv_size <= 0) //没有消息
        return;
    switch (header.message_type) //根据消息类型进行处理
    {
    case cngicuvc::messages::MessageType::LOCATOR_DATA:
    {//接收到定位数据
        // timeval t;
        // gettimeofday(&t, NULL);
        // long long int timen = t.tv_sec * 1e3 + t.tv_usec * 1e-6;
		cout<<"****************** recv_size *********************** "<<recv_size<<endl;
        // printf("###################### %ld \n", timen - header.time_stamp);
        std::memcpy(&ins_info.wc_x, msgInfo.data(), msgInfo.size());
        printf("\033[32;40mrecevie locator_data\033[0m \n");
        getpos(&ins_info);
        break;
        // case cngicuvc::messages::MessageType::TrackTargetType:
        //     std::memcpy(&track_target.TrackTargetType, msgInfo.data(), msgInfo.size());
        //     // TODO
        // 	getvehicletarget(&track_target);
        //     break;
    }
    case cngicuvc::messages::MessageType::MISSION_PATH:
    {//接收到任务路径
        // std::memcpy(&mission_path.mission_id, msgInfo.data(), msgInfo.size());

        // add
        int size_id = (int)sizeof(mission_path.mission_id); //任务ID
        std::memcpy(&mission_path.mission_id, msgInfo.data(), size_id); //任务ID复制

        float32_t maxspeed = 0; //最大速度
        short recv_path_flag = 0; //接收路径标志

        int size_path = msgInfo.size() - sizeof(maxspeed) - sizeof(recv_path_flag) - size_id; // maxspeed
        int size_num = size_path / (int)sizeof(cngicuvc::messages::NaviPoint); //路径点数量

        mission_path.navi_points.clear(); //清空路径点
        mission_path.navi_points.resize(size_num); //路径点数量
        std::memcpy(&mission_path.navi_points[0], (u_char *)msgInfo.data() + size_id, size_path); //路径点复制
        std::memcpy(&maxspeed, (u_char *)msgInfo.data() + size_id + size_path, sizeof(maxspeed)); // maxspeed
        std::memcpy(&recv_path_flag, (u_char *)msgInfo.data() + size_id + size_path + sizeof(maxspeed), sizeof(recv_path_flag)); // recv_path_flag
        g_maxspeedtemp = maxspeed; //最大速度
#if 0
        cout << "test!!!!!!!!!!!!!" << mission_path.mission_id << " " << maxspeed << " " << recv_path_flag << endl;
        for (int i = 0; i < mission_path.navi_points.size(); i++)
        {
            cout << "path points:" << mission_path.navi_points[i].position.x << " " << mission_path.navi_points[i].position.y << endl;
        }
#endif
        // TODO:用不到missionpath，只要本地存储路网
        cout << "\033[32;40mrecevie mission_path\033[0m\n"; //打印接收到的路径
        getpath(&mission_path); //获取路径
        break;
    }

    case cngicuvc::messages::MessageType::NET_STATUS_NAVI_MODE:
        std::memcpy(&drive_mode.control_mode, msgInfo.data(), msgInfo.size());
        // TODO
        cout << "\033[32;40mrecevie drive_mode\033[0m\n";
        if (mode_flag)
            getmode(&drive_mode);
        break;
    
    case cngicuvc::messages::MessageType::PLATFORM_STEERING_COMMAND:
            std::memcpy(&plat_info.trans_vel, msgInfo.data(), msgInfo.size());
  	    plat_info.header.time_stamp = header.time_stamp;
		cout<<"############################################################### "<<plat_info.offset <<endl;
	    if(plat_info.offset < -10)
                offset_sigma = 1;
            else if(plat_info.offset > 10)
                offset_sigma = -1;
            else
                offset_sigma = 0;
            if(offset_sigma != last_offset_sigma){
                if(offset_sigma == -1)
                    left_right_offset = (left_right_offset < MINOFFSET) ? MINOFFSET: (left_right_offset - 1);
                else if(offset_sigma == 1)
                    left_right_offset = (left_right_offset > MAXOFFSET) ? MAXOFFSET: (left_right_offset + 1);
                last_offset_sigma = offset_sigma;
            }
            break;
     default:
        cout << "\033[0;31mError receiving type\033[0m\n";
    }
}

/// 处理局部路径并发送
/// \param x
/// \param y
/// \param sentpath
void GISModule::pub_gis(double x, double y, int sentpath)
{
    // add by txh
    pub_msg.header.frame_id = 'G';
    pub_msg.header.time_stamp = getCurrentTime();
    pub_msg.header.seq++;
    pub_msg.header.message_type = cngicuvc::messages::MessageType::GISInfoType;
    // cout << "|||||||||||||||||||||||||| sentpath|||||||||||||||||||" << endl;
    printf("\033[36;40m[INFO] pub gis sentpath \033[0m\n");
    img.setTo(0);
    //显示哪种模式
    std::stringstream ss;
    switch(this->status){
        case 0x001:
            ss << "status: Standby";
            break;
        case 0x107:
            ss << "status: Vehicle Track";
            break;
        case 0x104:
            ss << "status: Person Track";
            break;
        case 0x102:
            ss << "status: Path Follow";
            break;
        case 0x103:
            ss << "status: Path Return";
            break;
        case 0x501:
            ss << "status: Start Record";
            break;
        case 0x601:
            ss << "status: End Record";
            break;
        default:
            ss << "status: 0x" << std::hex << std::setfill('0') << std::setw(4) << this->status;
            break;
    }
    cv::putText(img, ss.str(), {0, 30}, cv::FONT_HERSHEY_SIMPLEX, 1, {0, 0, 255});
    if (sentpath == 1 && Initflags.FlagInitSuccess)
    {
        // cout << "####################### sentpath" << endl;
        Datains.azimuth = pos_yaw * 180 / 3.1415926535;
        Datains.x = pos_x;
        Datains.y = pos_y;
        // cout<<"pos=   "<<Datains.x<<"   "<<Datains.y<<"   "<< Datains.azimuth<<endl;
        // cout<<"num="<<r_hermite.Task_Num<<endl;
        ParameterSetBeforeSendToUDP();
        //add bias
        for (int i = 0; i < 301; i++)
        {
            tf.xNavigationPointCoordianteToBeSent[i] += this->left_right_offset * gOFFSET;
            tf.yNavigationPointCoordianteToBeSent[i] += this->up_down_offset * gOFFSET;
        };
        auto utm_offset = tf.tranfersUGVCenter2UTM(this->left_right_offset * gOFFSET,this->up_down_offset * gOFFSET,Datains.azimuth);
        pub_msg.startdistance = r_hermite.present_point_index * 0.4; // 424
        if (pub_msg.startdistance > 100)
        {
            pub_msg.startdistance = 100;
        }


        for (int i = 0; i < 300; i++)
        {
            cv::Point ptemp, ptemp2;
            ptemp = cv::Point(tf.xNavigationPointCoordianteToBeSent[i] / 6,
                              500 - tf.yNavigationPointCoordianteToBeSent[i] / 6);
            ptemp2 = cv::Point(tf.xNavigationPointCoordianteToBeSent[i + 1] / 6,
                               500 - tf.yNavigationPointCoordianteToBeSent[i + 1] / 6);

            cv::line(img, ptemp, ptemp2, cv::Scalar(255, 255, 255), 5);
        }
        cv::Point ptemp2;
        ptemp2 = cv::Point(1500 / 6, 500 - 1000 / 6);
        cv::circle(img, ptemp2, 1, cv::Scalar(255, 0, 150), 5); //在图像中画出特征点，2是圆的半径

        //大于10m不发路点
        double Distance_Between_GPS_And_MatchPoint = twopoints_distance(PresentPoint.x, PresentPoint.y,
                                                                        r_hermite.x_new[r_hermite.present_point_index],
                                                                        r_hermite.y_new[r_hermite.present_point_index]);
        cngicuvc::messages::Header Planner_status_header;
        Planner_status_header.message_type = cngicuvc::messages::MessageType::PLANNER_RETURNED_VALUE;
        Planner_status_header.seq++;

        dnet_msg_t snd_msg_HMI;
        plantoHMIdata.tracking_deviation = (decltype(plantoHMIdata.tracking_deviation)) (Distance_Between_GPS_And_MatchPoint);
        plantoHMIdata.total_points_num = r_hermite.WholeNumberOfNavigationPoints;
        plantoHMIdata.present_points_index = r_hermite.present_point_index;
        snd_msg_HMI.re_data(&plantoHMIdata, sizeof(plantoHMIdata));
        int num_HMI = pub_TrackingDeviation.send_pack(&Planner_status_header, sizeof(Planner_status_header),
                                                      &snd_msg_HMI);

        // 0430 hong 0520注释
        // if( g_maxspeedtemp < received_targetspeedresult[r_hermite.present_point_index])//received_targetspeed[0]
        //    g_maxspeed = g_maxspeedtemp;
        // else
        //    g_maxspeed =  received_targetspeedresult[r_hermite.present_point_index];//received_targetspeed[0]

        pub_msg.maxspeed = g_maxspeedtemp;
        pub_msg.status = status;
        //pub_msg.deratedflag = deratedflag;
        //pub_msg.circling = circlingflag;

        pub_msg.obstacle = received_obstacleresult[r_hermite.present_point_index];
        pub_msg.hole_location = received_hole_locationresult[r_hermite.present_point_index];
        pub_msg.accelerator = received_acceleratorresult[r_hermite.present_point_index];
        pub_msg.turn = received_turnresult[r_hermite.present_point_index];

        if (return_flag)
        {
            // cout<<r_hermite.WholeNumberOfNavigationPoints - r_hermite.present_point_index<<endl;
            if (r_hermite.WholeNumberOfNavigationPoints - r_hermite.present_point_index > 50 &&
                r_hermite.WholeNumberOfNavigationPoints - r_hermite.present_point_index < 250)
            {
                // pub_msg.enddistance = sqrt((Datains.x - end_posx)*(Datains.x - end_posx) + (Datains.y - end_posy)*(Datains.y - end_posy));
                pub_msg.enddistance = 0.4 * (r_hermite.WholeNumberOfNavigationPoints - r_hermite.present_point_index);
                cout << pub_msg.enddistance << endl;
            }
            else if (r_hermite.WholeNumberOfNavigationPoints - r_hermite.present_point_index < 50)
            {
                pub_msg.enddistance = sqrt((Datains.x - utm_offset.x - r_hermite.x_new[r_hermite.WholeNumberOfNavigationPoints - 1]) *
                                               (Datains.x - utm_offset.x - r_hermite.x_new[r_hermite.WholeNumberOfNavigationPoints - 1]) +
                                           (Datains.y - utm_offset.y - r_hermite.y_new[r_hermite.WholeNumberOfNavigationPoints - 1]) *
                                               (Datains.y - utm_offset.y  - r_hermite.y_new[r_hermite.WholeNumberOfNavigationPoints - 1]));
                // pub_msg.enddistance = sqrt((Datains.x - end_posx)*(Datains.x - end_posx) + (Datains.y - end_posy)*(Datains.y - end_posy));
                cout <<"pub_msg.enddistance "<< pub_msg.enddistance << endl;
            }
            else
            {
                pub_msg.enddistance = 10000;
                // cout<<pub_msg.enddistance<<endl;
            }
        }
        else
        {
            pub_msg.enddistance = 10000;

            // cout<<pub_msg.enddistance<<endl;
        }
        if(Distance_Between_GPS_And_MatchPoint>30){
            cout << "[Warning] distance more than 30 m!!" << endl;
            for (int i = 0; i < 301; i++)
            {
                pub_msg.x[i] = 1500;
                pub_msg.y[i] = 1000;
                // cout<<"sentarray["<<i<<"]"<<pub_msg.x[i]<<"  ,   "<<pub_msg.y[i]<<endl;
            };
            pub_msg.enddistance = 0;
            pub_msg.far_point_flag = 1;
            // 如果距离大于30米，直接发送1500,1000 并且将 序号匹配模式的未初始化标志置为true
            // 当车辆在路中间启动时，阻止发车
            cout << "[Warning] only_id_match_flag !" << r_hermite.only_id_match_flag << endl;
            if(r_hermite.only_id_match_flag){
                r_hermite.set_only_id_match_first_flag(true);
            }
        } else {
            for (int i = 0; i < 101; i++)
            {
                pub_msg.x[i] = tf.xNavigationPointCoordianteToBeSent[i];
                pub_msg.y[i] = tf.yNavigationPointCoordianteToBeSent[i];
                // cout<<"sentarray["<<i<<"]"<<pub_msg.x[i]<<"  ,   "<<pub_msg.y[i]<<endl;
            };
            for(int i =101;i<301;i++)
            {
                pub_msg.x[i] = tf.xNavigationPointCoordianteToBeSent[101];
                pub_msg.y[i] = tf.yNavigationPointCoordianteToBeSent[101];
            }
            pub_msg.far_point_flag = 0;
        }
        // TODO publish git msg result
        // gis_msg_pub.publish(pub_msg);
   }
    else
    {
        pub_msg.status = status;
        // pub_msg.deratedflag = deratedflag;
        // pub_msg.circling = circlingflag;
        pub_msg.obstacle = obstacleflag;
        pub_msg.hole_location = hole_locationflag;
        pub_msg.accelerator = acceleratorflag;
        pub_msg.turn = turnflag;

        pub_msg.maxspeed = g_maxspeedtemp;
        pub_msg.enddistance = 10000;

         for (int i = 0; i < 301; i++)
        {
            pub_msg.x[i] = 1500;
            pub_msg.y[i] = 1000;
        //     // cout<<"sentarray["<<i<<"]"<<pub_msg.x[i]<<"  ,   "<<pub_msg.y[i]<<endl;
         }
        // TODO publish gis msg result
        // gis_msg_pub.publish(pub_msg);
    }

    //hyx 新协议发就注释掉，旧协议发就不注释
    pub_msg.status = status_first;
    // lsx 211206
    int state_high = status / 256;
    switch (state_high)
    {
        case 1:
        {
            pub_msg.deratedflag = 1;
            pub_msg.circling = 0;
            break;
        }
        case 2:
        {
            pub_msg.deratedflag = 0;
            pub_msg.circling = 0;
            break;
        }
        case 3:
        {
            pub_msg.deratedflag = 1;
            pub_msg.circling = 1;
            break;
        }
        case 4:
        {
            pub_msg.deratedflag = 0;
            pub_msg.circling = 1;
            break;
        }
        default:
        {
            // lsx 默認不降級不繞圈
            pub_msg.deratedflag = 1;
            pub_msg.circling = 0;
            break;
        }
    }
    cout <<"pub_msg.enddistance "<< pub_msg.enddistance << endl;

    unsigned int sz_big = (unsigned int)sizeof(cngicuvc::messages::GISInfo);
    auto sz_small = (unsigned int)sizeof(cngicuvc::messages::Header);
    dnet_msg_t send_msg3(&pub_msg.status, sz_big - sz_small);
    int send_num3 = pub_GISCmd.send_pack(&pub_msg.header, sz_small, &send_msg3);
    return;
}

///
/// \param msg
void GISModule::getpos(cngicuvc::messages::LocatorData *msg)
{
    ins_break_down_watchdog = 100;
    UTM_T utm;
    // int64_t t0 = gtm();
    LLtoUTM(msg->latitude * 180 / PI, msg->longitude * 180 / PI, &utm);
    printf("\033[40;33m======================getlatlonpos: %.8lf, %.8lf \033[0m\n", msg->latitude * 180 / PI, msg->longitude * 180 / PI);

	if((msg->latitude * 180 / PI) ==0 || msg->longitude * 180 / PI == 0){
			printf("\033[40;31m ****************************************************\n\
							***********************************************************\n\
							***********************************************************\n\
							***********************************************************\n\
							***********************************************************\n\
							***********************************************************\n\
							***********************************************************\n\033[0m\n");
			//std::abort();	
	}
	//std::abort();

    // int64_t t1 = gtm();
    // printf("utm time cost %ld \n", t1 - t0);

    t_pos_x = utm.UTMEasting;
    t_pos_y = utm.UTMNorthing;
    t_pos_yaw = msg->yaw; //角度转弧度
    // cout << "======================getpos: " << t_pos_x << ", "
    //      << std::setprecision(8) << t_pos_y << endl;
    printf("\033[40;33m======================getpos: %.8lf, %.8lf \033[0m\n", t_pos_x, t_pos_y);
}

// TODO: control mode need to be parsed
void GISModule::getmode(cngicuvc::messages::NetStatusAndNavigateMode *msg)
{
    // cout << "control_mode = " << status_first << endl;
    // printf("control_mode = %d\n", status_first);
    if (status != msg->control_mode && msg->control_mode >= 0)
    {
        left_right_offset = 0;
        up_down_offset = 0;
        status = msg->control_mode;
        status_first = status % 256;
        status_second = status / 256;
        cout << "control_mode=" << status << endl;
        //任务标志位 1.路点记录 2.路径跟踪行驶 3.一键返航 4.人员低速跟随 5.人员绕桩跟随
        // 6.人员目标远距离探测 7.车辆目标跟随8.暂停 9.恢复自动驾驶功能 10.停止自动驾驶功能 11.语音引导跟随 12.手势引导跟随
        strat_flag = true;
        onetime_flag = true;
    }
    //if(status_first != 2)
    g_maxspeedtemp = msg->speed_limit;
    start_id_flag = msg->start_id_flag; 

    if(start_id_flag){
        r_hermite.only_id_match_flag = 1;
	    r_hermite.only_id_match_first_flag = true;
	    r_hermite.only_id_match_first_end_id = 50;
    }else{
        r_hermite.only_id_match_flag = 0;
    }
    //cout <<"#########################"<< g_maxspeedtemp<<" "<<msg->speed_limit<<endl;
    cout << "the status is " << status << endl;
    cout << "the start_id_flag is " << start_id_flag << endl;
    // deratedflag = msg->deratedflag;   //应该是规划那边用到的、
    // TODO:need to parsed and get cirling value;
    // circlingflag = ((status_first == 2 || status_first == 3) &&
    //(status_second == 3 || status_second == 4));     //规划用，绕圈跟随标志位

    // if(msg->left_right_offset > MAXOFFSET)
    //     this->left_right_offset = MAXOFFSET;
    // else if(msg->left_right_offset < MINOFFSET)
    //     this->left_right_offset = MINOFFSET;
    // else
    //     this->left_right_offset = msg->left_right_offset;
    // if(msg->up_down_offset > MAXOFFSET)
    //     this->up_down_offset = MAXOFFSET;
    // else if(msg->up_down_offset < MINOFFSET)
    //     this->up_down_offset = MINOFFSET;
    // else
    //     this->up_down_offset = msg->up_down_offset;
    cout << "the status_first = " << status_first << "  "
         << "the status_second = " << status_second << "  "
         << "the circlingflag = " << (int)circlingflag << endl;

    // cout << "deratedflag===" << deratedflag << endl;     // 降级 1:不降 0:降级//331
}
/// 接下发路径
/// \param msg
void GISModule::getpath(cngicuvc::messages::MissionPath *msg)
{
    missionpath_break_down_watchdog = 1;

    // g_maxspeedtemp = msg->MaxSpeed;

    received_path_x.clear();
    received_path_y.clear();

    received_targetspeed.clear();
    received_targetspeedresult.clear();

    received_obstacle.clear();
    received_obstacleresult.clear();

    received_hole_location.clear();
    received_hole_locationresult.clear();

    received_accelerator.clear();
    received_acceleratorresult.clear();

    received_turn.clear();
    received_turnresult.clear();

    double _lat;
    double _long;
    float _targetspeed;
    char _obstacle;
    char _hole_location;
    char _accelerator;
    int _turn;

    for (int i = 0; i < msg->navi_points.size(); i++)
    {
        // cout << "print for test start" << endl;
        // cout << msg->navi_points.size() << endl;
        _lat = msg->navi_points[i].position.x;
        _long = msg->navi_points[i].position.y;
        // cout <<_lat<<" "<<_long<<endl;
        // cout << "print for test end" << endl;

        // _targetspeed=msg->target_speed[i];
        // received_targetspeed.push_back(_targetspeed);

        // _obstacle=msg->obstacle[i];
        // received_obstacle.push_back(_obstacle);

        // _hole_location=msg->hole_location[i];
        // received_hole_location.push_back(_hole_location);

        //  _accelerator=msg->accelerator[i];
        // received_accelerator.push_back(_accelerator);

        // _turn=msg->turn[i];
        // received_turn.push_back(_turn);

        // cout << std::setprecision(12) << "lat:" << _lat << endl;   //全局路径  经纬度
        // cout << std::setprecision(12) << "long:" << _long << endl;    //

        double Lat_deg, Lon_deg;
        Lat_deg = _lat;  //* USERRAD2DEG;
        Lon_deg = _long; //* USERRAD2DEG;
        _UTM_T _result;

        LLtoUTM(Lat_deg, Lon_deg, &_result);
        received_path_x.push_back(_result.UTMEasting); //保存UTM坐标
        received_path_y.push_back(_result.UTMNorthing);
        //received_path_x.push_back(_lat); //保存UTM坐标
        //received_path_y.push_back(_long);
        // cout<<"target.x:"<<_result.UTMEasting<<endl;   //全局路径  经纬度
        // cout<<"target.y:"<<_result.UTMNorthing<<endl;    //
        strat_flag = true;   //健恒需要的标志
        onetime_flag = true; //健恒需要的标志
    }

    Initflags.FlagInitSuccess = false; // GIS需要初始化
    gis_init_flag = 0;                 // GIS需要初始化
}

/******2020.3.19 鸿 接收车辆目标的参数（开始）*******/
// void GISModule::getvehicletarget(TrackTarget* msg)
// {

//     cout<<"targetx="<<msg->position_x<<"    targety="<<msg->position_y<<endl;
//     position_x = 1500 - msg->position_x / 0.02;
//     position_y = 1000 - msg->position_y / 0.02 + 1.0 / 0.02;
//     cout<<"targetx(3000)="<<position_x<<"    targety(3000)="<<position_y<<endl;
//     position_z = msg->position_z;
//     velocity_x = msg->velocity_x;
//     velocity_y = msg->velocity_y;
//     velocity_z = msg->velocity_z;
// }
/******2020.3.19 鸿 接收车辆目标的参数(结束)*******/

/// 读记录的路点
/// \param filename
/// \return
int GISModule::readlog(string filename)
{
    long int point_number;
    double x_temp, y_temp;
    char char_temp;
    stringstream buffer;
    string line;
    string paramname;
    ifstream fin(filename);
    if (!fin.good())
    {
        cout << "Could not find the parameters file!" << endl;
        return 0;
    }
    global_path_x.clear();
    global_path_y.clear();
    while (fin.good())
    {
        // cout<<"start to read point!"<<endl;
        getline(fin, line);
        if (fin.good())
        {
            if (line[0] != '#') //#为注释
            {
                buffer.clear();
                buffer << line;
                buffer >> x_temp;
                buffer >> char_temp;
                if (char_temp != ',')
                {
                    cout << "format_error!!!" << endl;
                    continue;
                }
                buffer >> y_temp;
                //                cout << std::setprecision(12) << "x_temp=" << x_temp << "    y_temp=" << y_temp << endl;
                global_path_x.push_back(x_temp);
                global_path_y.push_back(y_temp);
            }
        }
    }
    //std::reverse(global_path_x.begin(), global_path_x.end());
    //std::reverse(global_path_y.begin(), global_path_y.end());
    cout << " global_path_x.size=" << global_path_x.size() << endl;
    fin.close();
    return 1;
}

////////////////////////////////////////////////////////

//健恒
///////////////////////////////////////////////////////

double GISModule::twopoints_distance(double x1, double y1, double x2, double y2) //求两个任务点之间的距离
{
    return (sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2)));
}

/// 初始化埃尔米特插值
void GISModule::InitHermite()
{
    int Number_Of_Taskpoints = r_hermite.Task_Num;
    int WholeNumberOfNavigationPointstemp = 0;
    vector<double> x;
    vector<double> y;
    // vector<float> speedlimittemp(10,0); //20200506 hong speedlimit
    // speedlimittemp.clear(); //20200506 hong speedlimit
    for (int i = 0; i < r_hermite.Task_Num; i++)
    {
        x.push_back(r_hermite.TaskPointX[i]);
        y.push_back(r_hermite.TaskPointY[i]);
        // speedlimittemp.push_back(received_targetspeed[i]); //20200506 hong speedlimit 这里用speedlimittemp.push_back(r_hermite.speedlimit[i]);应该也可以
    }
    //赫米特插值
    cout << "x[0]" << x[0] << endl;
    cout << "y[0]" << y[0] << endl;
    cout << "x[1]" << x[1] << endl;
    cout << "x[1]" << x[1] << endl;
    // cout << "speedlimittemp.size" << speedlimittemp.size() <<endl;
    r_hermite.startpoint(x[0], y[0]);
    // cout << "r_hermite.y_new" << r_hermite.y_new[r_hermite.WholeNumberOfNavigationPoints - 1] <<endl;
    // r_hermite.speedlimit[0] = speedlimittemp[0];
    received_targetspeedresult.push_back(received_targetspeed[0]); // 20200506 hong speedlimit

    received_obstacleresult.push_back(received_obstacle[0]);
    received_hole_locationresult.push_back(received_hole_location[0]);
    received_acceleratorresult.push_back(received_accelerator[0]);
    received_turnresult.push_back(received_turn[0]);

    // cout << "r_hermite.speedlimit[0]" << r_hermite.speedlimit[0] <<endl;
    for (int i = 1; i < Number_Of_Taskpoints - 1; i++)
    {

        WholeNumberOfNavigationPointstemp = r_hermite.WholeNumberOfNavigationPoints; // 20200506 hong speedlimit
        // cout << "WholeNumberOfNavigationPointstemp" << WholeNumberOfNavigationPointstemp <<endl;
        r_hermite.TwoPointLine(r_hermite.x_new[r_hermite.WholeNumberOfNavigationPoints - 1],
                               r_hermite.y_new[r_hermite.WholeNumberOfNavigationPoints - 1], x[i + 1], y[i + 1]);
        // cout << "r_hermite.y_new" << r_hermite.y_new[r_hermite.WholeNumberOfNavigationPoints - 1] <<endl;

        // 20200506 hong speedlimit
        for (int j = WholeNumberOfNavigationPointstemp; j < r_hermite.WholeNumberOfNavigationPoints; j++)
        {
            received_targetspeedresult.push_back(received_targetspeed[i]);
            received_obstacleresult.push_back(received_obstacle[i]);
            received_hole_locationresult.push_back(received_hole_location[i]);
            received_acceleratorresult.push_back(received_accelerator[i]);
            received_turnresult.push_back(received_turn[i]);
            // r_hermite.speedlimit[j] = speedlimittemp[i];//speedlimittemp[i]
            // cout << "j" << j <<endl;
            // cout << "r_hermite.speedlimit[j]" << r_hermite.speedlimit[j] <<endl;
        }
    }
    r_hermite.endpoint(x[Number_Of_Taskpoints - 1], y[Number_Of_Taskpoints - 1]);

    received_targetspeedresult.push_back(received_targetspeed[Number_Of_Taskpoints - 1]); // 20200506 hong speedlimit

    received_obstacleresult.push_back(received_obstacle[Number_Of_Taskpoints - 1]);
    received_hole_locationresult.push_back(received_hole_location[Number_Of_Taskpoints - 1]);
    received_acceleratorresult.push_back(received_accelerator[Number_Of_Taskpoints - 1]);
    received_turnresult.push_back(received_turn[Number_Of_Taskpoints - 1]);

    // r_hermite.speedlimit[r_hermite.WholeNumberOfNavigationPoints - 1]=speedlimittemp[Number_Of_Taskpoints - 1]; //20200506 hong speedlimit
    // cout << "r_hermite.WholeNumberOfNavigationPoints" << r_hermite.WholeNumberOfNavigationPoints <<endl;
    //  cout << "r_hermite.speedlimit[r_hermite.WholeNumberOfNavigationPoints - 1]" << r_hermite.speedlimit[r_hermite.WholeNumberOfNavigationPoints - 1] <<endl;

    //***********************终点冲线2**************************//
    // 20200519 hong 终点冲线，根据终点附近点，拟合直线，增加路径。
    // cout << "before:r_hermite.WholeNumberOfNavigationPoints:" << r_hermite.WholeNumberOfNavigationPoints <<endl;
    // double x_endtemp;
    // double y_endtemp;
    // x_endtemp = x[Number_Of_Taskpoints - 1] + (x[Number_Of_Taskpoints - 1] - x[Number_Of_Taskpoints - 5]);
    // y_endtemp = y[Number_Of_Taskpoints - 1] + (y[Number_Of_Taskpoints - 1] - y[Number_Of_Taskpoints - 5]);

    // WholeNumberOfNavigationPointstemp = r_hermite.WholeNumberOfNavigationPoints;
    // r_hermite.TwoPointLine(r_hermite.x_new[r_hermite.WholeNumberOfNavigationPoints - 1],
    //                        r_hermite.y_new[r_hermite.WholeNumberOfNavigationPoints - 1], x_endtemp, y_endtemp);

    // for (int j = WholeNumberOfNavigationPointstemp; j < r_hermite.WholeNumberOfNavigationPoints; j++)
    // {
    //     received_targetspeedresult.push_back(received_targetspeed[Number_Of_Taskpoints - 1]);
    //     received_obstacleresult.push_back(received_obstacle[Number_Of_Taskpoints - 1]);
    //     received_hole_locationresult.push_back(received_hole_location[Number_Of_Taskpoints - 1]);
    //     received_acceleratorresult.push_back(received_accelerator[Number_Of_Taskpoints - 1]);
    //     received_turnresult.push_back(received_turn[Number_Of_Taskpoints - 1]);
    // }

    // cout << "after:r_hermite.WholeNumberOfNavigationPoints:" << r_hermite.WholeNumberOfNavigationPoints <<endl;
    // cout << "x_endtemp:" << x_endtemp <<endl;
    // cout << "y_endtemp:" << y_endtemp <<endl;

    //***********************end**************************//

    cout << "received_targetspeedresult.size" << received_targetspeedresult.size() << endl;
}

/// 找当前点，起始点，终止点索引
void GISModule::ParameterSetBeforeSendToUDP()
{
    _soPoint temp; //计算路点
    r_hermite.azimuth = Datains.azimuth;
    PresentPoint.x = Datains.x;
    PresentPoint.y = Datains.y;
    //地图匹配：在地图上搜索寻当前点位置
    //输出当前点在地图数据中的序号present_point_index,延路方向前后各120米起始点和终止点的序号
    //判断惯导接收的点与之前匹配的路点之间的距离，若距离大于一定数值则全局搜索，否则按序号进行搜索

    if (r_hermite.only_id_match_flag) // 如果只匹配ID
    {
        if (r_hermite.only_id_match_first_flag) // 第一次匹配时 不采用航向匹配
        {
            r_hermite.start_search_index = 0;
            // 防止end_search_index超出范围
            auto max_end_search_index = r_hermite.WholeNumberOfNavigationPoints - 1;
            r_hermite.end_search_index = min(r_hermite.only_id_match_first_end_id, max_end_search_index);
            r_hermite.only_id_match_first_flag = FALSE;
            //2代表在(start_search_index, end_search_index)内找（没有航向匹配）
            r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 2);
        }
        else{
            //0代表按序号找寻
            r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 0);
        }
        temp.x = PresentPoint.x;
        temp.y = PresentPoint.y;
        tf.ComputeNavigationPointCoordinateToBeSent(temp, r_hermite, Datains.azimuth);
        return;
    }

    double Distance_Between_GPS_And_MatchPoint = twopoints_distance(PresentPoint.x, PresentPoint.y,
                                                                    r_hermite.x_new[r_hermite.present_point_index],
                                                                    r_hermite.y_new[r_hermite.present_point_index]);

    if ((Distance_Between_GPS_And_MatchPoint > Distance_Global) /*|| (tf.start_index > tf.end_index - 5)*/) //若当前点与匹配点的距离大于Distance_Global 1028
    {
        if (strat_flag)
        {

            r_hermite.start_search_index = 0;
            r_hermite.end_search_index = r_hermite.WholeNumberOfNavigationPoints - 1;
            r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 2); // 1代表全局找+航向匹配

            if (onetime_flag)
            {
                start_ID = r_hermite.present_point_index;
                if (r_hermite.present_point_index + 15 <
                    r_hermite.WholeNumberOfNavigationPoints - 1) //把切换匹配模式的序号点设为初始点之后的15个点
                {
                    modechange_ID = r_hermite.present_point_index + 15;
                }
                else
                {
                    modechange_ID = r_hermite.WholeNumberOfNavigationPoints - 1;
                }
                onetime_flag = false;
            }
            if (r_hermite.present_point_index >= modechange_ID)
            {
                strat_flag = false;
            }
            cout << "1startmode_lastpresentpoint:" << r_hermite.last_present_point_index << endl;
            cout << "1startmode_present point:" << r_hermite.present_point_index << endl;
            cout << "1startmode_start_ID:" << start_ID << endl;
            cout << "1startmode_modechange_ID:" << modechange_ID << endl;
            cout << "1wholenumbers:" << r_hermite.WholeNumberOfNavigationPoints << endl;
        }
        else
        {
            r_hermite.start_search_index = 0;
            r_hermite.end_search_index = r_hermite.WholeNumberOfNavigationPoints - 1;
            r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 1); // 1代表全局找+航向匹配
            cout << "1lastpresentpoint:" << r_hermite.last_present_point_index << endl;
            cout << "1present point:" << r_hermite.present_point_index << endl;
            cout << "1wholenumbers:" << r_hermite.WholeNumberOfNavigationPoints << endl;
        }
    }
    //hyx在绕圈模式下，到终点后
    else if ((r_hermite.last_present_point_index > r_hermite.WholeNumberOfNavigationPoints - 20) and
        (status_second == 3 or status_second == 4)){
            if(status_first == 2) { //路径跟踪模式下，从开始找
                r_hermite.start_search_index = 0;
                r_hermite.end_search_index = r_hermite.WholeNumberOfNavigationPoints / 2;
            }
            if(status_first == 3) { //一键反航模式下，从结束找
                r_hermite.start_search_index = r_hermite.WholeNumberOfNavigationPoints / 2;
                r_hermite.end_search_index = r_hermite.WholeNumberOfNavigationPoints;
            }
            r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 2); //2在start和end之间找，无航向匹配
//            strat_flag = true;
//            onetime_flag = true;
            cout << "3lastpresentpoint:" << r_hermite.last_present_point_index << endl;
            cout << "3present point:" << r_hermite.present_point_index << endl;
            cout << "3wholenumbers:" << r_hermite.WholeNumberOfNavigationPoints << endl;
    }
    else
    {
        if (strat_flag)
        {
            r_hermite.start_search_index = 0;
            r_hermite.end_search_index = r_hermite.WholeNumberOfNavigationPoints - 1;
            r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 2); // 1代表全局找+航向匹配
            if (onetime_flag)
            {
                start_ID = r_hermite.present_point_index;
                if (r_hermite.present_point_index + 15 <
                    r_hermite.WholeNumberOfNavigationPoints - 1) //把切换匹配模式的序号点设为初始点之后的15个点
                {
                    modechange_ID = r_hermite.present_point_index + 15;
                }
                else
                {
                    modechange_ID = r_hermite.WholeNumberOfNavigationPoints - 1;
                }
                onetime_flag = false;
            }
            if (r_hermite.present_point_index >= modechange_ID)
            {
                strat_flag = false;
            }
            cout << "2startmode_lastpresentpoint:" << r_hermite.last_present_point_index << endl;
            cout << "2startmode_present point:" << r_hermite.present_point_index << endl;
            cout << "2startmode_start_ID:" << start_ID << endl;
            cout << "2startmode_modechange_ID:" << modechange_ID << endl;
            cout << "2wholenumbers:" << r_hermite.WholeNumberOfNavigationPoints << endl;
        }
        else
        {
            r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 0); // 20200321 0改为1，1代表全局找+航向匹配
            cout << "2lastpresentpoint:" << r_hermite.last_present_point_index << endl;
            cout << "2present point:" << r_hermite.present_point_index << endl;
            cout << "2wholenumbers:" << r_hermite.WholeNumberOfNavigationPoints << endl;
        }
    }
    /*
    if ((Distance_Between_GPS_And_MatchPoint > Distance_Global) || (tf.start_index > tf.end_index - 5))//若当前点与匹配点的距离大于Distance_Global 1028
    {
        if(Distance_Between_GPS_And_MatchPoint > Distance_Global)
            //cout<<"Distance_Between_GPS_And_MatchPoint >30："<<Distance_Between_GPS_And_MatchPoint<<endl;
        if(tf.start_index > tf.end_index - 5)
            //cout<<"tf.start_index > tf.end_index - 5:less than 2meters"<<"end"<<tf.end_index<<"start"<<tf.start_index<<endl;
        if(true)
        {

            cout<<"before_global:"<<endl;
            cout<<"present point:"<<r_hermite.present_point_index<<endl;
            cout<<"start_search_index:"<<r_hermite.start_search_index<<endl;
            cout<<"end_search_index"<<r_hermite.end_search_index<<endl;
            cout<<"WholeNumberOfNavigationPoints"<<r_hermite.WholeNumberOfNavigationPoints<<endl;
            cout<<"tf.start_index"<<tf.start_index<<endl;
            cout<<"tf.end_index"<<tf.end_index<<endl;
        }
        r_hermite.start_search_index = 0;
        r_hermite.end_search_index = r_hermite.WholeNumberOfNavigationPoints - 1;
        r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 1);//1代表全局找+航向匹配
        if(true)
        {
            cout<<"global:"<<endl;
            cout<<"present point:"<<r_hermite.present_point_index<<endl;
            cout<<"start_search_index:"<<r_hermite.start_search_index<<endl;
            cout<<"end_search_index"<<r_hermite.end_search_index<<endl;
            cout<<"WholeNumberOfNavigationPoints"<<r_hermite.WholeNumberOfNavigationPoints<<endl;
            cout<<"tf.start_index"<<tf.start_index<<endl;
            cout<<"tf.end_index"<<tf.end_index<<endl;
        }

    }
    else
    {
        r_hermite.find_send_points(PresentPoint.x, PresentPoint.y, 0);
        if(true)
        {
            cout<<"local:"<<endl;
            cout<<"present point:"<<r_hermite.present_point_index<<endl;
            cout<<"start_search_index:"<<r_hermite.start_search_index<<endl;
            cout<<"end_search_index"<<r_hermite.end_search_index<<endl;
            cout<<"WholeNumberOfNavigationPoints"<<r_hermite.WholeNumberOfNavigationPoints<<endl;
            cout<<"tf.start_index"<<tf.start_index<<endl;
            cout<<"tf.end_index"<<tf.end_index<<endl;
        }
    }
    */

    temp.x = PresentPoint.x;
    temp.y = PresentPoint.y;

    tf.ComputeNavigationPointCoordinateToBeSent(temp, r_hermite, Datains.azimuth);

    //下面这段可能没必要如果不用重复走的话，而且在find_send_point里其实也有类似作用的，那个是end到最后的时候重置去0点和一半的路点中搜索序号
    //小于16米的情况下则在所有规划的导航点中搜索当前点
    if (tf.start_index > tf.end_index - 40)
    {
        if (true)
        {
            // cout<<"remaining less than 16meters"<<endl;
        }
        r_hermite.start_search_index = 0;
        r_hermite.end_search_index = r_hermite.WholeNumberOfNavigationPoints - 1;
        return;
    }
}
