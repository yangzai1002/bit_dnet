/*YXW*/

#ifndef LOCATION_MODULE_H
#define LOCATION_MODULE_H

#include <sys/types.h>
#include <sys/socket.h>

#include <errno.h>
#include <string>
#include <unistd.h>
#include <netinet/in.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <stdarg.h>
#include <fcntl.h>
#include <sys/time.h>
#include <fstream>

#include "common/ugv_topics.h"
// #include "common/road_topic.h"
#include <shudao.h>

// #include "InsInfo.h"
// #include "ScanInfo.h"
// #include "PlatInfo.h"
// #include "TrackTarget.h"
// #include "PlanResult.h"
// #include "GISInfo.h"

#include <chrono>
#include <thread>
#include <mutex>
#include <deque>
#include "avoidobstacle.h"
#include "para_plan.h"
#include "sensor.h"
#include "para.h"
#include "structure.h"
#include "MThread.h"
#include "frame.h"

#include <opencv2/opencv.hpp>   //图像处理库
// #include <opencv2/calib3d.hpp>   //图像处理库
#define NET_MTU_LEN 1472
#define BUFFER_SIZE 2048


using namespace cngicuvc::messages;
using namespace cngicuvc;
using namespace std;
// using namespace cngicuvc::common;

// #define ADDR_PUBLISH_PLAN_IPC "ipc://ADDR_PUBLISH_PLAN_IPC"

// namespace cngicuvc
// {

    class planModule: public dnet_task_t, public sensor {	
		public:
            planModule();       //构造函数
            ~planModule();      //析构函数
			void task0_loop();      //线程1
			void task1_loop();      //线程2
			//void task2_loop();      //线程3
            void display(int gis_status_tmp);
		    void plan(int gis_status_tmp, double Dis2End);
		    void send_plan_results();			
		    void CheckStatus();       //检查各消息状态

            para_plan para_plan_;
            cngicuvc::avoidobstacle navCircle;

            /*跟车 PID*/
            PID pid;
            void PID_Arg_Init(PID *sptr);
            double PID_Contrl(PID *sptr, double L_cur);
            /*跟车 抗积分饱和PID*/
            PID_Anti_inte pid_anti_inte;
            void PID_Anti_inte_Arg_Init(PID_Anti_inte* sptr);
            double PID_Contrl_Anti_inte(PID_Anti_inte* sptr, double L_cur, double V_cur);
            //计算跟车距离，模糊表
            float* V_table;
            float* L_table;
            float set_track_dis(double v_now);
            float TwoPointLine(float x1, float y1, float x2, float y2, float x);
            double acc_pid;   //pid控制计算的加速度  m/s2
            double kp;
            double ki;
            double kd;
            double delta_v;
            std::deque<double> delta_v_deq;
            bool stop_now;
            bool check_stop(float V_now, double L_cur, double delta_v_);

            scaninfo myScaninfo;
            Net_context net_context;
            Net_context udp_send;

            CvPoint gis_center_line[301];
            int gis_para_interval;
            int gis_left_len;
            int gis_right_len;
            CvPoint gis_para_lines[100][301];
            int gis_para_num;
            int gis_center_id;
            int gis_para_speed_limit;
            int gis_nearest_id;
            float gis_sent_id;
            std::string current_working_directory;

            bool stop_flag;

		private:
			void onInit();
            void putpic(cv::Mat& srcImage1,cv::Point pt1,cv::Point pt2,const std::string &sttr)
            {
                    std::string address = current_working_directory + "/../plan/file/" + sttr;

                    // std::string address = "/dnet/file/" + sttr;
                    // std::cout << address << std::endl;
                    cv::Mat logoImage1 = cv::imread(address);
                    if (!logoImage1.data || logoImage1.channels() != 3) {
                        fprintf(stderr, "read image fail\n");
                        return;
                    }
                    cv::Mat mask1 = cv::imread(address, 0);
                    // std::cout << "size is "<<logoImage1.size() << std::endl;
                    int cols = abs(pt2.x-pt1.x);
                    int rows = abs(pt2.y-pt1.y);
                    cv::Mat logoImage(rows,cols, CV_8UC3, cv::Scalar(128, 128, 128));
                    cv::Mat mask(rows,cols, CV_8UC1);

                    cv::resize(logoImage1, logoImage, logoImage.size());
                    cv::resize(mask1, mask, mask.size());

                    cv::Mat imageROI = srcImage1(cv::Rect(pt1.x, pt1.y, logoImage.cols, logoImage.rows));
                    // std::cout << logoImage.cols<<"-------"<<logoImage.rows << std::endl;
                    logoImage.copyTo(imageROI, mask);
            }
            void drawLine(CvPoint *line, int num, Scalar color, int width) {
                for (int i = 0; i < num - 1; i++)
                //    circle(img_show, Point(line[i].x / SQ_TO_IMG, (2999 - line[i].y) / SQ_TO_IMG), width, color, -1);
                cv::line(img_show,Point(line[i].x / SQ_TO_IMG, (2999 - line[i].y) / SQ_TO_IMG),Point(line[i+1].x / SQ_TO_IMG, (2999 - line[i+1].y) / SQ_TO_IMG),color,width);
            }
            void drawDotedLine(CvPoint *line, int num, Scalar color, int width) {
                for (int i = 0; i < num - 1; i+=3)
                //    circle(img_show, Point(line[i].x / SQ_TO_IMG, (2999 - line[i].y) / SQ_TO_IMG), width, color, -1);
                cv::line(img_show,Point(line[i].x / SQ_TO_IMG, (2999 - line[i].y) / SQ_TO_IMG),Point(line[i+1].x / SQ_TO_IMG, (2999 - line[i+1].y) / SQ_TO_IMG),color,width);
            }
            void drawLine_send(cv::Mat& plan_img_send, CvPoint *line, int num, Scalar color, int width) {
                for (int i = 0; i < num - 1; i++)
                //    circle(img_show, Point(line[i].x / SQ_TO_IMG, (2999 - line[i].y) / SQ_TO_IMG), width, color, -1);
                cv::line(plan_img_send,Point(line[i].x / SQ_TO_IMG, (2999 - line[i].y) / SQ_TO_IMG),Point(line[i+1].x / SQ_TO_IMG, (2999 - line[i+1].y) / SQ_TO_IMG),color,width);
            }

            void NetInit(char* DstIP, unsigned short DstPort, Net_context* net_cntx);
            int NetWrite(char *data,unsigned int len, Net_context* net_cntx);

            /////draw para/////
            /// //  defien color  //
            const cv::Scalar RED;
            const cv::Scalar GREEN;
            const cv::Scalar BLUE;
            const cv::Scalar YELLOW;
            const cv::Scalar PURPLE;
            const cv::Scalar CYAN;
            const cv::Scalar WHITE;
            const cv::Scalar BLACK;
            const cv::Scalar BACKGROUND;
            const cv::Scalar FOREGROUND;
            const int IMG_SHOW_HEIGHT;
            const int IMG_SHOW_WIDTH;
            const int CAR_LENGTH;
            const int CAR_WIDTH;
            const int SENT_LINE_WIDTH;
            const int SQ_TO_IMG;
            const int Image_L;
            cv::Mat img_show;
            cv::Mat img_back;
            cv::Mat img_sum;
            /// *** gis信息接受 *** ///

            bool NetFlag = false;
                
            const int speedfiler; //速度变化率

            /// *** 规划结果 *** ///
            CvPoint roadpts_Sent[301];//发送的路点
            CvPoint roadpts[301];
            long speedsent; //速度规划
            long speedsent_last;// 上一帧的规划模块发送的速度

            // ******* 图像传输 ****** //
            int ret;
            int RGB24_len;
            char aaaaa[10];
            bool image_sent_flag;

            void checkDriveMode();      //驾驶模式查询函数
            void getVariance();
            double LineFit();
            float GetDist_p2L(cv::Point P, cv::Point a, cv::Point b);
            double variance_threshold1;
            double variance_threshold2;
            double variance;
            int DriveMode;
            cv::Point point_start, point_end;
            //创建互斥锁并初始化互斥锁
            pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
            // ***人员信息
            //x.y 转换成3000坐标系
            float position_x;
            float position_y;
            float position_z;
            float velocity_x;
            float velocity_y;
            float velocity_z; 
                
            //lidar坐标系下的值
            float position_lidar_x;
            float position_lidar_y;
            bool track_miss;//停车目标丢失 2022.1.4 yuan add
            cv::Point persion_pos;
            float chase_sp_goal;//目标跟踪最大速度
            float persion_dis;//跟随人员距离
            float persion_sp;
            float stop_dis;
            // float back_dis;
            //跟踪偏差
            //plantoHMI plantoHMIdata;
            short int cal_tracking_deviation();
            //车辆底盘速度
            float vehicle_speed;
            float *speed_plat;
            float ave_plat_speed();
            float speed_smooth;
            //惯导车速
            double speed_from_ins;
            long long int plan_time;

        // private:
            // //topic to publish
            // common::PlanResult plan_result;

            // //topics to subscribe
            // common::GISInfo     gis_info;
            // common::TrackTarget track_target;
            // common::ScanInfo    scan_info;
            // common::PlatInfo    plat_info;
            // common::INSInfo     ins_info;

            //callback functions
            void transferScanInfo();
            void transferGIS();
            void transferTrackTarget();
            void transferPlatInfo();
            void transferInsInfo();
            // void transferRoadEdge();

            // void ReadTransMatrix();
            //send plan picture to taiwu
            void SendPlanPic(int gis_status_send_thread, int deratedflag_send_thread);
            void draw_plan_state(cv::Mat& plan_img_send, int gis_status_send_thread, int deratedflag_send_thread);
            //send thread
            void send_thread();
            void HeartBeat();
            std::thread* controlThread;
        
        public:
            //雷达旋转角度
            double m_theta;
            double target_theta;

            bool display_debug;
            bool scan_filter_flag;

            int limit(int value);
            long long int getCurrentTime();

            void receive_local_data();

            cngicuvc::messages::Header header;

            dnet_socket_t sub_localdata;
            dnet_socket_t pub_PlanCmd;
            dnet_socket_t pub_HeartCmd;

            cngicuvc::messages::LocatorData ins_info;
            cngicuvc::messages::ScanInfo scan_info;
            cngicuvc::messages::GISInfo gis_info;//7个标志位+局部路径点[301]
            cngicuvc::messages::PlatformSteeringCommand plat_info;
            // cngicuvc::messages::RoadEdgeResult roadedge_result;

            // TrackTarget track_target;
            cngicuvc::messages::PersonTracking track_target;
            PlanResult plan_result;
            cngicuvc::messages::Header mHeart_header;
            cngicuvc::messages::HeartBeat mHeart_data;

            dnet_msg_t mMsgHead0, mMsgData0;
            // dnet_msg_t mMsgHead1, mMsgData1;
            // dnet_msg_t mMsgHead2, mMsgData2;
            // dnet_msg_t mMsgHead3, mMsgData3;
            // dnet_msg_t mMsgHead4, mMsgData4;
			dnet_msg_t msgInfo;
            // cv::Mat Trans_;
			
	};

// }//end cngicuvc
#endif

