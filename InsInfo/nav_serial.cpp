#include "main.h"
#include <iomanip>
#include "naviclass.h"
#include <opencv2/opencv.hpp>
//BOOST
#include <boost/tokenizer.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/format.hpp>
#include <boost/lexical_cast.hpp>

#include <fstream>
#include <time.h> 
#include <chrono>
#include <stdlib.h>

using namespace std;
dnet_msg_t snd_msg;
dnet_msg_t snd_msg_hmi;
dnet_msg_t mMsgData0;
static string folder_nav = "navigation/";
boost::filesystem::path nav_dir_path, nav_data_path, nav_timestamp_path;
typedef boost::tokenizer<boost::char_separator<char> > tokenizer;
bool save_flag = false;
bool creat_file = false;
string data_path;

static string toDateTime(uint64_t time_in){
	// Convert to chrono nanoseconds type
  	chrono::nanoseconds tp(time_in), tt_nano(time_in);
  	// Get nanoseconds part
  	tp -= chrono::duration_cast<chrono::seconds>(tp);
	//to_time_t方法把时间点转化为time_t
	time_t tt =  std::time_t(chrono::duration_cast<chrono::seconds>(chrono::nanoseconds(tt_nano)).count());
  	//把time_t转化为tm
 	tm *localTm =  localtime(&tt);
 	//tm格式化输出
 	char buffer[20];
 	char format[] = "%Y-%m-%d %H:%M:%S";
 	strftime(buffer, sizeof(buffer), format, localTm);
 	string nanosec_format = "%|09|";
  	stringstream ss;
  	ss<<buffer<<"."<<(boost::format(nanosec_format) % tp.count()).str();
  	return ss.str();
}


class InsInfomodule : public dnet_task_t
{
public:
    void loop();
    void onInit();
    void task0_loop();
    void task1_loop();
    void task2_loop();

    // void send_heartBeatData();
    void setDateTime(int date, int month, int year,int hour, int min, int sec);
    bool Send_locator();
    void Collect_state();
    void Send_HeartBeat();

    void IMUHeart();
    void get_threadID(pthread_t *threadID);
    void check_threadStatus(int kill_ret);
    naviclass naviclass_opt;
    dnet_timer_t timer0;

    InsInfomodule();
    ~InsInfomodule();

    cngicuvc::messages::Header mHeart_header;
    cngicuvc::messages::HeartBeat mHeart_data;

private:
    dnet_socket_t mHeartBeat;
    dnet_msg_t mSnd_msg1;
    dnet_socket_t subINSalignment;
    dnet_msg_t mrecv_msg1;
    unsigned char self_check[2];
    unsigned char find_north[2];
    unsigned char version_check[2];
    bool version_checked;
    int check_count = 0;
    unsigned char software_version[7];
    dnet_socket_t publisher;
    dnet_socket_t publisher_hmi;
    int time_flag = 0;
    long int receive_time = 0;
    dnet_mutex_t flag_locker;
};

InsInfomodule::InsInfomodule()
{
    onInit();
}

InsInfomodule::~InsInfomodule()
{
}

void InsInfomodule::task0_loop()
{
    is_stopped[0] = false;
	struct timeval tv;    
	gettimeofday(&tv,NULL); 
	receive_time = tv.tv_sec * 1000 + tv.tv_usec / 1000;
    while (!is_stopping[0])
    {
        Send_locator();
        // dnet_msleep(1);
    }
    is_stopped[0] = true;
}

void InsInfomodule::task1_loop()
{
    is_stopped[1] = false;
    while (!is_stopping[1])
    {
        Collect_state(); //接收状态
    }
    is_stopped[1] = true;
}


void InsInfomodule::task2_loop()
{
    is_stopped[2] = false;
    // long int time_recv = 0;
    bool calib_pc_time = true;
    bool waiting_data = false;
    while (!is_stopping[2])
    {
        flag_locker.lock();
        // time_recv = receive_time;
        flag_locker.unlock();

        timeval tv;
    	gettimeofday(&tv,NULL);  
		long long int now_time = tv.tv_sec * 1000 + tv.tv_usec / 1000;
		time_flag = (now_time - receive_time)/100;

        if(time_flag<15){
            Send_HeartBeat(); //发送心跳
            waiting_data = false;
            dnet_msleep(90);
        }else{
            if(!waiting_data){
                printf("\033[40;33m[WARN] Lost INS data ! \033[0m \n");
                waiting_data = true;
            }
        }
        if(calib_pc_time && InsInfo_back.GPS_state != 0 && InsInfo_back.year > 2023 && InsInfo_back.month != 0 && InsInfo_back.day != 0){ // (now_time - time_recv) / 1000 > 9000){
            setDateTime(InsInfo_back.day, InsInfo_back.month, InsInfo_back.year, InsInfo_back.hour, InsInfo_back.min, static_cast<int>(InsInfo_back.sec));
            // time_recv = now_time;
            calib_pc_time = false;
        }
    }
    is_stopped[2] = true;
}

void InsInfomodule::onInit()
{

    //d_net publisher init
    publisher.sock_init(DNET_PUB, 10);
    publisher.sock_addr((char *)ADDR_INS_PUBLISH_IPC, true);

    publisher_hmi.sock_init(DNET_PUB, 10);
    publisher_hmi.sock_addr((char *)ADDR_LOCATOR_DRIVER_IPC, true); //DDR_LOCATOR_DRIVER_IPC

    mHeartBeat.sock_init(DNET_PUB, 100);
    mHeartBeat.sock_addr((char *)ADDR_HEART_BEAT_IPC, false);
    mHeart_data.status = 0xff;

    subINSalignment.sock_init(DNET_SUB, 10);
    subINSalignment.sock_addr((char *)ADDR_INSALIGNMENT_PUB_IPC, false);

    self_check[0] = 0xF0;
    self_check[1] = 0xF0;

    find_north[0] = 0xF1;
    find_north[1] = 0xF1;

    version_checked = false;

    version_check[0] = 0xFB;
    version_check[1] = 0xFB; 

    memset(software_version, 0 , sizeof(software_version));

    int conn = naviclass_opt.connect("/dev/ttyS0");
    if (conn != 1)
        std::cout << "Failed to connect to serialGD: error %d" << std::endl;
    naviclass_opt.inited = conn == 1 ? true : false;
}

void InsInfomodule::setDateTime(int date, int month, int year,int hour, int min, int sec)
{
	//buffer to format command
	unsigned char buff[64]={0};
	//formatting command with the given parameters
	sprintf((char*)buff,(const char *)"echo \"12345qwert!\"|sudo -S date -s \"%02d/%02d/%04d %02d:%02d:%02d\"",month,date,year,hour,min,sec);
	//execute formatted command using system()
	system((const char *)buff);
}

bool InsInfomodule::Send_locator()
{
    //连接串口，连接成功赋值inited=true,失败inited=false;
    int first = 0;
    int second = 0;
    int i = 0;
    int j = 0;

    unsigned char recv[1000];
    memset(&o_ImuFrame, 0, sizeof(P_DWDXGPS_INFO_MSG));
    memset(&Last_ImuFrame, 0, sizeof(P_DWDXGPS_INFO_MSG));
    memset(&InsInfo, 0, sizeof(InsInfo));

    bool send_result = false;

    if(naviclass_opt.inited)
    {
        printf("Open Serial Port success. \n");
        int res  = naviclass_opt.receive(recv, INSDATALEN, 0xC0);
        if (res > 0){
            Imutemp = EncodeIMU(recv);
            if (Imutemp == NULL){
                first = 0;
                second = 0;
                i = 0;
                //cout<<"Imutemp error"<<endl;
                return send_result;
            }
            o_ImuFrame = *Imutemp;

            struct timeval tv;    
	        gettimeofday(&tv,NULL); 
	        receive_time = tv.tv_sec * 1000 + tv.tv_usec / 1000;

            if((int)o_ImuFrame.versioncheck == 0 && !version_checked){
                if(check_count < 10){
                    cout<<"send check $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$"<<endl;
                    naviclass_opt.send(version_check,2); 
                    check_count++;
                }
            }else if((int)o_ImuFrame.versioncheck == 1 && !version_checked){
                version_checked = true;
                software_version[0] = o_ImuFrame.b_version;
                software_version[1] = o_ImuFrame.m_version;
                software_version[2] = o_ImuFrame.l_version;
                software_version[3] = o_ImuFrame.vyear;
                software_version[4] = o_ImuFrame.vmonth;
                software_version[5] = o_ImuFrame.vday;
                software_version[6] = o_ImuFrame.versioncheck;
            }else{
                o_ImuFrame.b_version = software_version[0];
                o_ImuFrame.m_version = software_version[1];
                o_ImuFrame.l_version = software_version[2];
                o_ImuFrame.vyear = software_version[3];
                o_ImuFrame.vmonth = software_version[4];
                o_ImuFrame.vday = software_version[5];
                o_ImuFrame.versioncheck = software_version[6];
            }

            o_ImuFrame.heading = o_ImuFrame.heading > 360.0 ? 360.0:o_ImuFrame.heading;
            o_ImuFrame.heading = o_ImuFrame.heading < 0 ? 0 : o_ImuFrame.heading;

            o_ImuFrame.pitch = o_ImuFrame.pitch > 90.0 ? 90.0:o_ImuFrame.pitch;
            o_ImuFrame.pitch = o_ImuFrame.pitch < -90.0 ? -90.0 : o_ImuFrame.pitch;

            o_ImuFrame.roll = o_ImuFrame.roll > 90.0 ? 90.0 : o_ImuFrame.roll;
            o_ImuFrame.roll = o_ImuFrame.roll < -90.0 ? -90.0 : o_ImuFrame.roll;

            o_ImuFrame.latitude_gps = o_ImuFrame.latitude_gps > 90.0 ? 90.0:o_ImuFrame.latitude_gps;
            o_ImuFrame.latitude_gps = o_ImuFrame.latitude_gps < 0 ? 0 : o_ImuFrame.latitude_gps;

            o_ImuFrame.longitude_gps = o_ImuFrame.longitude_gps > 180.0 ? 180.0:o_ImuFrame.longitude_gps;
            o_ImuFrame.longitude_gps = o_ImuFrame.longitude_gps < 0 ? 0 : o_ImuFrame.longitude_gps;

            o_ImuFrame.Speed = o_ImuFrame.Speed > 100.0 ? 100.0:o_ImuFrame.Speed;
            o_ImuFrame.Speed = o_ImuFrame.Speed < -100.0 ? -100.0 : o_ImuFrame.Speed;

            o_ImuFrame.global_h = o_ImuFrame.global_h > 9999 ? 9999:o_ImuFrame.global_h;
            o_ImuFrame.global_h = o_ImuFrame.global_h < -9999 ? -9999 : o_ImuFrame.global_h;

            o_ImuFrame.latitude_ins = o_ImuFrame.latitude_ins > 90.0 ? 90.0:o_ImuFrame.latitude_ins;
            o_ImuFrame.latitude_ins = o_ImuFrame.latitude_ins < 0 ? 0 : o_ImuFrame.latitude_ins;

            o_ImuFrame.longitude_ins = o_ImuFrame.longitude_ins > 180.0 ? 180.0:o_ImuFrame.longitude_ins;
            o_ImuFrame.longitude_ins = o_ImuFrame.longitude_ins < 0 ? 0 : o_ImuFrame.longitude_ins;

            //IMU_State(Last_ImuFrame,o_ImuFrame);
            o_ImuFrame.Speed = sqrt(o_ImuFrame.global_vx * o_ImuFrame.global_vx + o_ImuFrame.global_vy * o_ImuFrame.global_vy);
            Lat_deg = o_ImuFrame.latitude_gps;
            Lon_deg = o_ImuFrame.longitude_gps;
            Height_INS = o_ImuFrame.global_h;

            uint32_t beidou_mask = 1<<18;
            if((o_ImuFrame.error_state & beidou_mask) != 0){
                o_ImuFrame.zone = 0;
            }


            LLtoUTM(Lat_deg, Lon_deg, &UTMPosition);
            {
                cout << "******INS*******" << "\n";
                cout << "lon 	" << std::setprecision(10) << Lon_deg << "\n";
                cout << "lat 	" << std::setprecision(10) << Lat_deg << "\n";
                cout << "ins lon 	" << std::setprecision(10) << o_ImuFrame.longitude_ins << "\n";
                cout << "ins lat 	" << std::setprecision(10) << o_ImuFrame.latitude_ins << "\n";
                cout << "Height: " << Height_INS << "m" << "\n";
                cout << "heading " << o_ImuFrame.heading<< "\n";
                cout << "pitch " << o_ImuFrame.pitch << "\n";
                cout << "roll " << o_ImuFrame.roll << "\n";
                cout << "east---utm " << UTMPosition.UTMEasting << "\n";
                cout << "north---utm " << UTMPosition.UTMNorthing << "\n";
                cout << "speedvn " << o_ImuFrame.global_vy << "\n";
                cout << "speedve " << o_ImuFrame.global_vx << "\n";
                cout << "speedvu " << o_ImuFrame.global_vz << "\n";
                cout << "speed " << o_ImuFrame.Speed << "\n";
                cout << "w_z " << o_ImuFrame.global_wz << "\n";
                cout << "mileage " << o_ImuFrame.mileage << "\n";
                cout << "work_state "<< static_cast<int>(o_ImuFrame.work_state)<<"\n";
                cout << "nav_state "<< static_cast<int>(o_ImuFrame.nav_state)<<"\n";
                cout << "error_state "<< o_ImuFrame.error_state<<"\n";   
                cout << "******GPS*******" << "\n";
                cout << "GPS_state:  " << o_ImuFrame.zone << "\n";
                cout << "GPS_lon:  " << std::setprecision(10) << o_ImuFrame.global_x << "\n";
                cout << "GPS_lat:  " << std::setprecision(10) << o_ImuFrame.global_y << "\n";
                cout << "GPS_alt:  " << o_ImuFrame.global_h << "m" << "\n";
                cout << "UTC_Data:  " << o_ImuFrame.time_stamp << "\n";
                cout << "InsInfo.yaw:  " << o_ImuFrame.heading << endl;
            }
            InsInfo.work_state  = o_ImuFrame.work_state;
            InsInfo.nav_state   = o_ImuFrame.nav_state;
            InsInfo.error_state = o_ImuFrame.error_state;

            InsInfo.yaw   = o_ImuFrame.heading  *M_PI/180.0;
            InsInfo.pitch = o_ImuFrame.pitch * M_PI/180.0;
            InsInfo.roll  = o_ImuFrame.roll * M_PI/180.0;
            InsInfo.lc_x  = UTMPosition.UTMEasting;
            InsInfo.lc_y  = UTMPosition.UTMNorthing;
            InsInfo.wc_x = o_ImuFrame.global_wx;
            InsInfo.wc_y = o_ImuFrame.global_wy;
            InsInfo.wc_z = o_ImuFrame.global_wz;

            InsInfo.latitude  = o_ImuFrame.latitude_gps * M_PI / 180.0;
            InsInfo.longitude = o_ImuFrame.longitude_gps * M_PI / 180.0;

            InsInfo.latitude_ins  = o_ImuFrame.latitude_ins * M_PI / 180.0;
            InsInfo.longitude_ins = o_ImuFrame.longitude_ins * M_PI / 180.0;

            InsInfo.latitude_bd = o_ImuFrame.global_y * M_PI / 180.0;
            InsInfo.longitude_bd = o_ImuFrame.global_x * M_PI / 180.0;

            InsInfo.velocity_x = o_ImuFrame.global_vx;
            InsInfo.velocity_y = o_ImuFrame.global_vy;
            InsInfo.velocity_z = o_ImuFrame.global_vz;
            InsInfo.velocity_all = o_ImuFrame.Speed;
            InsInfo.altitude = o_ImuFrame.global_h;
            //InsInfo.omega_x=o_ImuFrame.global_wx;
            //InsInfo.omega_y=o_ImuFrame.global_wy;
            InsInfo.omega_z = o_ImuFrame.global_wz;
            InsInfo.GPS_state = o_ImuFrame.zone;
            InsInfo.header.message_type = cngicuvc::messages::MessageType::LOCATOR_DATA;
            if (o_ImuFrame.zone == 0){
                cout << "The GPS is invalid" << endl;
                InsInfo.GPS_valid = 0;
                InsInfo.Time_valid = 0;
            }
            else{
                InsInfo.GPS_valid = 1;
                InsInfo.Time_valid = 1;
            }

            InsInfo.bversion  = o_ImuFrame.b_version;
            InsInfo.mversion  = o_ImuFrame.m_version;
            InsInfo.lversion  = o_ImuFrame.l_version;
            InsInfo.ver_year  = o_ImuFrame.vyear;
            InsInfo.ver_month = o_ImuFrame.vmonth;
            InsInfo.ver_day   = o_ImuFrame.vday;
            InsInfo.ver_check = o_ImuFrame.versioncheck;
            InsInfo.mileage   = static_cast<int32_t>(o_ImuFrame.mileage * 10);

            InsInfo.Yaw_valid = 1;
            InsInfo.Speed_valid = 1;
            ToDate(O_ImuFrame.time_stamp * 1e3, &InsInfo);
            printf("%d年%d月%d日  %d时%d分%d秒\n", InsInfo.year, InsInfo.month, InsInfo.day, InsInfo.hour, InsInfo.min, InsInfo.sec);

            UTC_Time(&InsInfo); ///解算时间发送给HMI
            printf("After %d年%d月%d日  %d时%d分%d秒\n", InsInfo.year, InsInfo.month, InsInfo.day, InsInfo.hour, InsInfo.min, InsInfo.sec);

            printf("Version : V%d.%d.%d/%d年%d月%d日\n", o_ImuFrame.b_version, o_ImuFrame.m_version, 
                                              o_ImuFrame.l_version, o_ImuFrame.vyear, o_ImuFrame.vmonth, o_ImuFrame.vday);

            Last_ImuFrame = o_ImuFrame;
	        InsInfo_back = InsInfo;
	    	snd_msg.re_size(sizeof(InsInfo) - sizeof(InsInfo.header));
	    	memcpy(snd_msg.data(), &InsInfo.wc_x, sizeof(InsInfo) - sizeof(InsInfo.header));
            //snd_msg.re_data(&InsInfo.wc_x, sizeof(InsInfo) - sizeof(InsInfo.header));
            snd_msg_hmi.re_data(&InsInfo.wc_x, sizeof(InsInfo) - sizeof(InsInfo.header));

            //int num_send = publisher.send_pack(&InsInfo.header, sizeof(InsInfo.header), &snd_msg);

            int num_send = publisher_hmi.send_pack(&InsInfo.header, sizeof(InsInfo.header), &snd_msg);
            //dnet_msleepx(10);
			printf("********************** numsend :  %d  **************\n",num_send);
            first = 0;
            second = 0;
            i = 0;

            send_result = true;
            // int delay_time = 20 - timer0.elapse_ms(); //update time: 20ms
            // if (delay_time > 0)
            //     dnet_msleep(delay_time);
            // timer0.reset();
        }
    }

    if(save_flag){
        if(!creat_file){
            struct timespec tn;
            clock_gettime(CLOCK_REALTIME, &tn);
            uint64_t computer_time = tn.tv_sec*1e9 +tn.tv_nsec;
            string  ctimestr = toDateTime(computer_time);
            string folder_name = ctimestr.substr(0, 19);
            string save_path = data_path + "/" + folder_name;
            nav_dir_path = boost::filesystem::path(save_path)
                            / folder_nav;
            boost::filesystem::create_directories(nav_dir_path);

            nav_data_path = boost::filesystem::path(save_path)
                            / folder_nav /"nav_data.txt";

            nav_timestamp_path = boost::filesystem::path(save_path)
                            / folder_nav /"nav_timestamp.txt"; 
            creat_file = true;    
        }

		fstream nav_data_file;
		nav_data_file.open(nav_data_path.c_str(), fstream::out|fstream::app);
		nav_data_file<<fixed<<setprecision(10)<<Lon_deg<<" "<<Lat_deg<<" "<<Height_INS<<
                            " "<<o_ImuFrame.global_x<<" "<<o_ImuFrame.global_y<<" "<<o_ImuFrame.global_h <<" ";

		nav_data_file<<o_ImuFrame.heading<<" "<<o_ImuFrame.pitch<<" "<<o_ImuFrame.roll<<" "<<UTMPosition.UTMEasting<<" "<<
								 UTMPosition.UTMNorthing<<" "<<o_ImuFrame.global_vy<<" "<<o_ImuFrame.global_vx<<" "<<o_ImuFrame.Speed<<" "<<
								 o_ImuFrame.global_wz<<" "<<static_cast<int>(o_ImuFrame.work_state)<<" "<<static_cast<int>(o_ImuFrame.nav_state)<<" "<<static_cast<int>(o_ImuFrame.error_state)<<"\n";
		nav_data_file.close();

		timeval time;
		gettimeofday(&time, 0);
		fstream nav_timestamp_file;
		nav_timestamp_file.open(nav_timestamp_path.c_str(), fstream::out|fstream::app);
		uint64_t nav_time = time.tv_sec*1e9 +time.tv_usec*1e3;
		string  ctimestr  = toDateTime(nav_time);
		nav_timestamp_file<<ctimestr<<"\n";
		nav_timestamp_file.close();
    }

    return send_result;
}

// void InsInfomodule::send_heartBeatData()
// {
//     //
//     mHeart_header.message_type = cngicuvc::messages::MessageType::SUTENG_LIDAR_HEART_BEAT;
//     mHeart_header.seq++;
//     mSnd_msg1.re_data((void *)&mHeart_data, sizeof(mHeart_data));
//     printf("mHeart_data.status = 0x%x\n", mHeart_data.status);
//     mHeartBeat.send_pack((void *)&mHeart_header, sizeof(mHeart_header), &mSnd_msg1);
// }

void InsInfomodule::Send_HeartBeat()
{
    mHeart_header.message_type = cngicuvc::messages::MessageType::XWGI_HEART_BEAT;
    mHeart_header.seq++;
    // printf("mHeart_data.status = 0x%x\n", mHeart_data.status);
    timeval time;
    gettimeofday(&time, 0);
    mHeart_header.time_stamp = time.tv_sec * 1000 + time.tv_usec/1000;    
    mMsgData0.re_data((void *)&mHeart_data, sizeof(mHeart_data));
    mHeartBeat.send_pack((void *)&mHeart_header, sizeof(mHeart_header), &mMsgData0);
}

void InsInfomodule::Collect_state()
{
    dnet_msg_t mrecv_msg1;

    cngicuvc::messages::InsOperation INSalignmentoperation;

    int recv_size =subINSalignment.recv_pack(&INSalignmentoperation.header, sizeof(INSalignmentoperation.header), mrecv_msg1);

    if (recv_size >= 1)
    {
        if(INSalignmentoperation.header.message_type==cngicuvc::messages::MessageType::INSOPERATION){

            memcpy(&INSalignmentoperation.operation_num, mrecv_msg1.data(), 
                    sizeof(INSalignmentoperation)- sizeof(INSalignmentoperation.header));                   
            if(INSalignmentoperation.flag == 1){
                naviclass_opt.send(self_check,2); 
            }else if(INSalignmentoperation.flag == 2){
                naviclass_opt.send(find_north,2);   
            }else if(INSalignmentoperation.operation_num == 1){
                
                printf("\033[40;33m[INFO] 坐标装订，精度: %ld, 纬度: %ld , 高程: %ld \033[0m \n",
                INSalignmentoperation.longitude,INSalignmentoperation.latitude,INSalignmentoperation.altitude);

                unsigned char* send = new unsigned char[14];
                send[0]  = 0xF6;
                send[1]  = INSalignmentoperation.longitude>>0  & 0xFF;
                send[2]  = INSalignmentoperation.longitude>>8  & 0xFF;
                send[3]  = INSalignmentoperation.longitude>>16 & 0xFF;
                send[4]  = INSalignmentoperation.longitude>>24 & 0xFF;
                send[5]  = INSalignmentoperation.latitude>>0   & 0xFF;
                send[6]  = INSalignmentoperation.latitude>>8   & 0xFF;
                send[7]  = INSalignmentoperation.latitude>>16  & 0xFF;
                send[8]  = INSalignmentoperation.latitude>>24  & 0xFF;
                send[9]  = INSalignmentoperation.altitude>>0   & 0xFF;
                send[10] = INSalignmentoperation.altitude>>8   & 0xFF;
                send[11] = INSalignmentoperation.altitude>>16  & 0xFF;
                send[12] = INSalignmentoperation.altitude>>24  & 0xFF;
                send[13] = 0xF6;
                for(int i=1; i<13; ++i){
                    send[13] ^= send[i];
                }
                naviclass_opt.send(send,14); 
                delete[] send;
            }

            //send mode 收： 0 组合 1 无卫星 发：1 惯性/里程 2 组合卫星
            unsigned char* send = new unsigned char[3];
            send[0] = 0xFA;
            if(INSalignmentoperation.navigation_mode == 0){
                send[1]  = 2;
            }else if(INSalignmentoperation.navigation_mode == 1){
                send[1]  = 1;
            }
            send[2] = 0xFA;
            send[2] ^= send[1];
            naviclass_opt.send(send,3); 
            delete[] send;
       }
    }
}

int main(int argc, char **argv)
{
    InsInfomodule module;
    module.start(3);

    cv::Mat img_no_save = cv::Mat::zeros(200,500, CV_8UC1);
    string st = "press 's' to save IMU & GPS data";
    cv::putText(img_no_save, st, cv::Point2d(20,20), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255,255,255), 1);

    cv::Mat img_save = cv::Mat::zeros(200,500, CV_8UC1);
    string st_save = "press 'q' to stop logging";
    cv::putText(img_save, st_save, cv::Point2d(20,20), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255,255,255), 1);
    
    char *buffer;
    string buffers;
    if((buffer = getcwd(NULL, 0)) == NULL){
		perror("getcwd error");
    }
    else{
        printf("%s\n", buffer);
		buffers = buffer;
		free(buffer);
    }

    boost::char_separator<char> sep { "/" };
    tokenizer tokn(buffers, sep);
    vector<string> path(tokn.begin(), tokn.end());

	for(int i=0; i<path.size()-1; ++i){
		data_path += "/" + path[i];
	}
    data_path = "log Ins data to: " + data_path;
    cv::putText(img_no_save, data_path, cv::Point2d(50,50), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255,255,255), 1);
    cv::putText(img_save, data_path, cv::Point2d(50,50), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255,255,255), 1);

    while (1)
    {
        if(!save_flag)
	        cv::imshow("key", img_no_save);
        else
            cv::imshow("key", img_save);
		char k = cv::waitKey(1);
		switch(k)
		{
		    case 's':
		        save_flag = true;
		        break;
		    case 'q':
		        save_flag = false;
		        creat_file = false;
		        break;
		    default:
		        break;
		}
        dnet_msleepx(100);
        // g_Logger.LogEvent(3, "HMI_main.cpp", "a communication period completed!");
    }

    module.stop();
    return 0;
}
