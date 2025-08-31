#include "plan_module.h"
#include <sys/time.h>
#include <cstdlib>
#include <cstring>
#include <opencv2/opencv.hpp>

using namespace cngicuvc::messages;
using namespace cngicuvc;
using namespace std;

/* 定义全局变量用于参数传递
 * 包括降级标志、gis状态、距离起点的距离、
 * OCU下发的最大限速
*/
char deratedflag_ = 0;
int gis_status_ = 0;
double dis2end = 10000;
double dis2start = 100;
double maxspeed_ocu = 0.0;
char deratedflag_temp = 1;
unsigned char far2start = 0;
//绕圈标志位
char DriveCircle = 0;//0:非绕圈，终点停车 1：绕圈跑
//feng0521
uint8_t obstacle_flag_ = 0; //障碍物标志   0：非障碍物， 1：障碍物
uint8_t hole_location_flag_ = 0;  //弹坑标志   0：非弹坑， 1：弹坑
int8_t accelerator_ = 0;    //路点油门
int32_t turn_ = 0;          //路点转向曲率
bool follow_gis_navCircle = false;

planModule::planModule():
gis_para_interval{10},gis_left_len{400},gis_right_len{400},
gis_sent_id{-1.0}, RED{CV_RGB(255, 0, 0)},GREEN{CV_RGB(0, 255, 0)},BLUE{CV_RGB(0, 0, 255)},
YELLOW{CV_RGB(255, 255, 0)}, PURPLE{CV_RGB(255, 0, 255)},CYAN{CV_RGB(0, 255, 255)},
WHITE{CV_RGB(255, 255, 255)},BLACK{CV_RGB(0, 0, 0)},BACKGROUND{CV_RGB(220, 220, 220)},
FOREGROUND{CV_RGB(30, 30, 30)},IMG_SHOW_HEIGHT{750},IMG_SHOW_WIDTH{750},CAR_LENGTH{120},
CAR_WIDTH{60},SENT_LINE_WIDTH{1},SQ_TO_IMG{4},Image_L{300},speedfiler{30},speedsent_last{0},
ret{0}, RGB24_len{307200},image_sent_flag{false},variance_threshold1{100.0},
variance_threshold2{500.0},variance{0.0},DriveMode{1},persion_dis{3.0},stop_dis{3.0},stop_flag{false}
{
	// std::cout << "\033[0;31mctor\033[0m\n";
	controlThread = new std::thread(&planModule::send_thread, this);
	speed_plat = new float[6]{0.0};
	// ReadTransMatrix();
	// 车辆跟随的速度和距离模糊表
	V_table = new float[6]{0.0, 2.0, 4.0, 6.0, 8.0, 10.0};
	// L_table = new float[6]{6.0, 9.0, 10.0, 13.2, 20.0, 29.0};
	L_table = new float[6]{6.0, 10.0, 14.0, 18.0, 22.0, 29.0};

	onInit();
	// std::cout << "\033[0;31monInit()\033[0m\n";
  	// 雷达安装偏置角度
	m_theta = 0.0;
	// 人员探测目标偏置角度
	target_theta = 0.0;
	// 车辆跟随PID控制参数
	kp = 0.0;
	ki = 0.0;
	kd = 0.0;
	// 通过读取cfg.yaml文件，获取参数
	std::string filename = "../plan/config/cfg.yaml";
	cv::FileStorage fs(filename, cv::FileStorage::READ);
    m_theta = (double)fs["m_theta"];
	target_theta = (double)fs["target_theta"];
	kp = (double)fs["kp"];
	ki = (double)fs["ki"];
	kd = (double)fs["kd"];
	display_debug = (int)fs["viusal_debug"];
	scan_filter_flag = (int)fs["scan_filter_flag"];

	obstacle_hole_speed = (double)fs["obstacle_hole_speed"];
	fs.release();
	std::cout<<"[config] plan 雷达旋转角度: "<<target_theta<<std::endl;
	std::cout<<"[config] plan Kp KI Kd: "<<kp<<"  "<<ki<<"  "<<kd<<std::endl;
	// 局部局部地图尺寸
	int mImageWidth = 3000;
	int mImageLength = 3000;
	cv::Mat mImageLocal = cv::Mat(mImageWidth, mImageLength, CV_8UC3);
	/*跟车PID初始化*/
	PID_Arg_Init(&pid);
	PID_Anti_inte_Arg_Init(&pid_anti_inte);
	acc_pid = 0.0;
	speed_smooth = 0.0;
	delta_v = 0.0;
	delta_v_deq = std::deque<double> (4,0.0);
	stop_now = false;
	// onInit();
	// publishRecorder(size);
	// printf("init speedfiler*** %d \n", speedfiler);
	
	// 720个激光雷达点进行初始化
	for (int i = 0; i < 710; i++) {
		myScaninfo.ScanInfoX[i] = 0;
		myScaninfo.ScanInfoY[i] = 0;
	}

	// UDP通信初始化
	NetInit("192.1.2.23", 3802, &udp_send);
	// 常用变量的初始化
	img_show = Mat::zeros(IMG_SHOW_HEIGHT, IMG_SHOW_WIDTH, CV_8UC3);
	char buff[250];
	getcwd(buff, 250);
	current_working_directory = buff;
	img_sum = Mat::zeros(IMG_SHOW_HEIGHT, IMG_SHOW_WIDTH, CV_8UC3);
}

void planModule::onInit()
{
    //sub
    if( sub_localdata.sock_init(DNET_SUB, 100))
        std::cout<<"sockinit ok"<<std::endl;
    // TODO: modify address
    if( sub_localdata.sock_addr((char *)ADDR_LOCATOR_DRIVER_IPC, false))
		std::cout<<"socket addr ok"<<std::endl; 
    if( sub_localdata.sock_addr((char *)ADDR_GISINFO_IPC, false))
		std::cout<<"socket addr ok"<<std::endl; 
    if( sub_localdata.sock_addr((char *)ADDR_PERSON_TRACKING_IPC, false))
		std::cout<<"socket addr ok"<<std::endl; 
    if( sub_localdata.sock_addr((char *)ADDR_SCANINFO_IPC, false))
		std::cout<<"socket addr ok"<<std::endl; 
    if( sub_localdata.sock_addr((char *)ADDR_PLATFORM_DATA_IPC, false))
		std::cout<<"socket addr ok"<<std::endl; 
    // if( sub_localdata.sock_addr((char *)ADDR_ROADEDGE_DETECT_CAMBRICON_IPC, false))
    //		std::cout<<"socket addr ok"<<std::endl; 
    //pub
    pub_PlanCmd.sock_init(DNET_PUB, 100);
    pub_PlanCmd.sock_addr((char *)ADDR_PLANRESULT_IPC, true);
	//心跳相关
	pub_HeartCmd.sock_init(DNET_PUB, 100);
    pub_HeartCmd.sock_addr((char *)ADDR_HEART_BEAT_IPC, false);
    mHeart_data.status = 0xff;      //状态为1
    plan_time = getCurrentTime(); //计算频率时间
}


/**
 * @brief: 雷达扫描点消息订阅回调函数
 * @description: 订阅common::ScanInfo，处理激光点数据
 * @param {const} common
 * @return {*}
 */
void planModule::transferScanInfo() {

    auto start_t = getCurrentTime();
	//cout<<"时间是"<<now_str2()<<endl;
	int gis_status_tmp;
	double dis2end_;
	//新增录点障碍，弹坑标志，录点的速度曲率
	uint8_t obstacle_flag_temp;
	uint8_t hole_location_flag_temp;
	int8_t accelerator_temp;    //路点油门
	int32_t turn_temp;          //路点转向曲率


	pthread_mutex_lock(&mutex);//上锁
	deratedflag_temp = deratedflag_;
	//gis_status_tmp = 2;
    gis_status_tmp = gis_status_;
	dis2end_ = dis2end;
	obstacle_flag_temp = obstacle_flag_;
	hole_location_flag_temp = hole_location_flag_;
	accelerator_temp = accelerator_;
	turn_temp = turn_;
	pthread_mutex_unlock(&mutex);//解锁
    std::cout<<"TRan"<<std::endl;
	if (deratedflag_temp != deratedflag_)
		return;

	//feng 191124 降级模式,不避障,不接收lidar数据
	if (deratedflag_temp == 0)
		return;
	if(gis_status_tmp == 1) 
	    return;
	// cout << "gis_status_tmp   " << gis_status_tmp << endl;
	#if 0
		for (int i = 0; i < 720; i++) {
			myScaninfo.ScanInfoX[i] = 1500 + 500 * sin(i * 2 * 3.14 / 720);
			myScaninfo.ScanInfoY[i] = 1000 + 2000 * cos(i * 2 * 3.14 / 720);
		}
	#endif

#if 1
	int min_x1 = 0;
    int max_x1 = 0;
	for (int i = 0; i < 720; i++) {
		// myScaninfo.ScanInfoX[i] = 1500 + 500 * sin(i * 2*3.14/720);
		// myScaninfo.ScanInfoX[i] = -scan_info.ScanInfoY[i]+1500;
		// myScaninfo.ScanInfoY[i] = scan_info.ScanInfoX[i]+1000;
		// myScaninfo.ScanInfoX[i] = myScaninfo.ScanInfoX[i] *50.0+1500;
		// myScaninfo.ScanInfoY[i] = myScaninfo.ScanInfoY[i] *50.0+1000;

		myScaninfo.ScanInfoX[i] = -limit(scan_info.ScanInfoY[i])*50.0+1500;
		myScaninfo.ScanInfoY[i] = limit(scan_info.ScanInfoX[i])*50.0+1000;
		myScaninfo.ScanInfoY[i] = myScaninfo.ScanInfoY[i] + 0.6 / 0.02;
		//std::cout<<myScaninfo.ScanInfoX[i]<<std::endl;
        
		if (scan_info.ScanInfoX[i]< min_x1)
            min_x1 = scan_info.ScanInfoX[i];
        if (scan_info.ScanInfoX[i]> max_x1)
            max_x1 = scan_info.ScanInfoX[i];
	}
    std::cout<<"MAXMIN"<<min_x1<<','<<max_x1<<std::endl;
#endif
	// HeartBeat();
	// *** 路径规划 *** //
	plan(gis_status_tmp, dis2end_);
	// track_miss = true;
	// *** 发送规划结果->底层控制 *** //
	send_plan_results();
	//image_sent_flag = true;
	if (gis_status_tmp>0 && gis_status_tmp <= 10)
	{
	    if(gis_status_tmp == 2 || gis_status_tmp == 3) gis_status_tmp = 1;
	    if(gis_status_tmp >= 4 && gis_status_tmp <= 6) gis_status_tmp = 2;
		display(gis_status_tmp);
    }
	auto end_t = getCurrentTime();
	std::cout << "Planning time： "<<  end_t - start_t << " ms";
}

/**
 * @brief: 限幅函数
 * @description: 限制激光雷达数值,避免奇异值
 * @param {const} common
 * @return {*}
 */
int planModule::limit(int value)
{
    if(value<-100)
    {
        value = -100;
    }
    else
        if(value > 100)
        value = 100;
    return value;
}
/**
 * @brief: 订阅目标跟踪信息回调函数
 * @description: 订阅common::TrackTarget信息，处理跟随目标
 * @param {const} common
 * @return {*}
 */
void planModule::transferTrackTarget() {
	pthread_mutex_lock(&mutex);//上锁
	double theta_ = target_theta; //-3.5;
	double x_tmp, y_tmp;
	//lidar坐标系下的值
	position_lidar_x = track_target.position_x;
	position_lidar_y = track_target.position_y;
	stop_flag = track_target.eStopCount;
	char flg = track_target.track_state;
	// 2022.1.4 yuan add
    // printf("position_lidar_x = %d;position_lidar_y = %d;",position_lidar_x,position_lidar_y);
    // std::cout<<"track_state = " <<int(flg)<<std::endl;
    if (int(flg) == 3)
    {
        track_miss = false;
    } else {track_miss = true;}
	//position_x = 1500 - track_target.position_x / 0.02;
	//position_y = 1000 - track_target.position_y / 0.02 + 1.0 / 0.02;
	x_tmp = - (double)track_target.position_x / 0.02;
	y_tmp = - (double)track_target.position_y / 0.02; //+ 1.0 / 0.02;
	/* 人员跟随的信息
	 * x y z方向相对于车体的位置于速度信息
	 */
	position_x = (x_tmp)*cos(theta_/180.0*3.1415926) - (y_tmp)*sin(theta_/180.0*3.1415926) + 1500.0;
	position_y = (x_tmp)*sin(theta_/180.0*3.1415926) + (y_tmp)*cos(theta_/180.0*3.1415926) + 1000.0;
	position_z = track_target.position_z;
	// velocity_x = track_target.velocity_x;//m/s
	velocity_y = track_target.Relative_velocity;
	// velocity_z = track_target.velocity_z;
	pthread_mutex_unlock(&mutex);//解锁
	// cout << "position_x: " << position_x << endl;
	// cout << "position_y: " << position_y << endl;
	// cout << "position_z: " << position_z << endl;
	// cout << "velocity_x: " << velocity_x << endl;
	// cout << "velocity_y: " << velocity_y << endl;
	// cout << "velocity_z: " << velocity_z << endl;
	// cout << "persion_dis: " << persion_dis << endl;
	/*跟踪相对速度滤波*/
	delta_v_deq.pop_front();
	delta_v_deq.push_back(velocity_y);
	double delta_v_sum = 0.0;
	for(int i = 0; i < delta_v_deq.size(); i++) {
		delta_v_sum += delta_v_deq[i];
	}
	delta_v = delta_v_sum/delta_v_deq.size();
}

/**
 * @brief: 处理GIS信息回调函数
 * @description: {}
 * @param {const} 订阅common::GISInfo消息
 * @return {*}
 */
void planModule::transferGIS() {

	pthread_mutex_lock(&mutex);//上锁
	//0:初始；  1，4:自主；  2，3：跟人  5:暂停模式   6:纯跟gis
	//gis_sub_msg.status = 4;
	//printf("MaxSpeedGoal: %f.\n",gis_sub_msg.maxspeed);
	for (int i = 0; i < 301; i++) {
		gis_center_line[i].x = (int)gis_info.x[i];
		gis_center_line[i].y = (int)gis_info.y[i];
	}
	deratedflag_ = gis_info.deratedflag;
	gis_status_ = gis_info.status;
	dis2end = gis_info.enddistance;
	dis2start = gis_info.startdistance;
	maxspeed_ocu = gis_info.maxspeed;
	DriveCircle = gis_info.circling;
	obstacle_flag_ = gis_info.obstacle;
	hole_location_flag_ = gis_info.hole_location;
	accelerator_ = gis_info.accelerator;
	turn_ = gis_info.turn;
	far2start = gis_info.far_point_flag;
	
	//导航圆中的路点障碍物、弹坑减速标志  feng0521
	/*
	if(hole_location_flag_ == 1) {
		maxspeed_ocu = obstacle_hole_speed;
		avoidobstacle_hole_flag = 1;
	}
	else
		avoidobstacle_hole_flag = 0;

	if(obstacle_flag_ == 1)
		follow_gis_navCircle = true;
	else
		follow_gis_navCircle = false;
		*/
    if(hole_location_flag_ == 1) {
		maxspeed_ocu = obstacle_hole_speed;
		follow_gis_navCircle = true;
	}
	else {
	    follow_gis_navCircle = false;
	}
	
	if(obstacle_flag_ == 1) {
	    maxspeed_ocu = obstacle_hole_speed;
	    avoidobstacle_hole_flag = 1;
	}
	else
		avoidobstacle_hole_flag = 0;
		
	pthread_mutex_unlock(&mutex);//解锁

	para_plan_.MaxSpeedGoal = maxspeed_ocu * 3600;
	navCircle.speed_limit = maxspeed_ocu * 3600;

	//用于在导航圆中根据模式调节导航圆限速
	avoidobstacle_gis_status = gis_status_;
	switch (gis_status_) {
	case 0:
		printf("Navigation Status : 0\n");
		deratedflag_ = 1;
		break;
	case 1:
		printf("Navigation Status : 1 路点记录\n");
		break;
	case 2:
		printf("Navigation Status : 2 路径跟踪行驶\n");
		//deratedflag_ = 1;
		break;
	case 3:
		printf("Navigation Status : 3 一键返航\n");
		//deratedflag_ = 1;
		break;
	case 4:
		printf("Navigation Status : 4 人员低速跟随\n");
		deratedflag_ = 1;
		break;
	case 5:
		printf("Navigation Status : 5 人员绕桩跟随\n");
		deratedflag_ = 1;
		break;
	case 6:
		printf("Navigation Status : 6 人员目标远距离探测\n");
		deratedflag_ = 1;
		break;
	case 7:
	    printf("Navigation Status : 7 车辆目标跟随\n");
		deratedflag_ = 1;
		break;
	case 8:
	    printf("Navigation Status : 8 暂停\n");
		deratedflag_ = 1;
		break;
	case 9:		
	    printf("Navigation Status : 9 恢复自动驾驶功能\n");
		deratedflag_ = 1;
		break;	
	case 10:		
	    printf("Navigation Status : 10 停止自动驾驶功能\n");
		deratedflag_ = 1;
		break;	
		
	default:
		printf("**Status Error**   非法状态\n");
		deratedflag_ = 1;
		break;
	}
	if (deratedflag_ == 1)
		printf("deratedflag: 1  不降级  避障\n");
	else
		printf("deratedflag: 0  降级  不避障\n");
	/*
	* feng 191124
	* 处理“降级模式”,高速不避障,
	*/
	if(gis_status_ == 4 || gis_status_ == 7){
		auto time_now_ = getCurrentTime();
		if((((time_now_ - track_target.header.time_stamp) / 1000.0 >= 1.0)) || track_miss) {
			for (int i = 0; i<301; i++) {
				roadpts_Sent[i].x = 1500;
				roadpts_Sent[i].y = 1000;
			}
			speedsent = 0;
			send_plan_results();

		}
	}

	cout<<"现在车速是："<<speedsent<<endl;

	// if (deratedflag_temp != deratedflag_)
	// 	return;
	if (deratedflag_ == 0) {
        auto start_t = getCurrentTime();
		//最大限速 maxspeed_ocu单位为m/s, para_plan_.MaxSpeedGoal 单位为 m/h
		//para_plan_.MaxSpeedGoal = 45000;
		para_plan_.MaxSpeedGoal = maxspeed_ocu * 3600;
		for (int i = 0; i<301; i++)
		{
			//发送的路点
			roadpts_Sent[i].x = (int)gis_info.x[i];
			roadpts_Sent[i].y = (int)gis_info.y[i];

			//用于规划速度的路点
			para_plan_.sent_pts[i] = roadpts_Sent[i];
		}

		//速度规划
		Mat cost_map_temp = Mat::zeros(600, 600, CV_8UC1);
		para_plan_.updateMap(cost_map_temp);
		speedsent = para_plan_.processGisSpeed();

		cout << "Distance to end: " << dis2end << " m" << endl;
		// *** 终点停车 *** //

		if (DriveCircle == 0)//是否绕圈跑标志位，此为非绕圈，终点停车
		{
			if (dis2end >= 60) {
				speedsent = speedsent;
			}
			else if (dis2end <= 4) {
				speedsent = 0;
			}
			else {
				speedsent = speedsent * (dis2end - 4) / ((60 - 4)); //线性减速
				if (speedsent < 2500)
					speedsent = 2500;
			}
		}
		// *** 发送规划结果->底层控制 *** //
		send_plan_results();
		auto end_t = getCurrentTime();
		printf("#################  Planning time： %f ms", (end_t-start_t));
	}

	printf("para_plan_  MaxSpeedGoal: %d m/h\n", para_plan_.MaxSpeedGoal);
}

/**
 * @brief: 规划函数
 * @description: 输入gis状态值和终点距离进行规划
 * @param {int} gis_status_tmp
 * @param {double} Dis2End
 * @return {*}
 */
void planModule::plan(int gis_status_tmp, double Dis2End)
{	
	auto time_now = getCurrentTime();
	float dis_tmp;
	double theta_tmp = m_theta; //-2.5;
	double x_tmp, y_tmp;
	//旋转 720
	for(int i = 0; i < 720; i++){
		x_tmp = myScaninfo.ScanInfoX[i] - 1500.0;
		y_tmp = myScaninfo.ScanInfoY[i] - 1000.0;
		myScaninfo.ScanInfoX[i] = (x_tmp)*cos(theta_tmp/180.0*3.1415926) - (y_tmp)*sin(theta_tmp/180.0*3.1415926) + 1500.0;
		myScaninfo.ScanInfoY[i] = (x_tmp)*sin(theta_tmp/180.0*3.1415926) + (y_tmp)*cos(theta_tmp/180.0*3.1415926) + 1000.0;	
	}
	// //障碍物中剔除跟踪人员
	if(gis_status_tmp == 4 || gis_status_tmp == 5 || gis_status_tmp == 6 || gis_status_tmp == 7) {
		for (int i = 0; i < 720; i++) {
			dis_tmp = (myScaninfo.ScanInfoX[i] - position_x) * (myScaninfo.ScanInfoX[i] -
						position_x) + (myScaninfo.ScanInfoY[i] - position_y) * (myScaninfo.ScanInfoY[i] - position_y);
			if (dis_tmp <= 100.0 * 100.0)//2.0m//yuan75*75yxw0303
			{
				myScaninfo.ScanInfoX[i] = (myScaninfo.ScanInfoX[i] - 1500) * 2 + 1500;
				myScaninfo.ScanInfoY[i] = (myScaninfo.ScanInfoY[i] - 1000) * 2 + 1000;
			}
			
		}
	}
	
	//处理720个点，生成代价地图
	processScan(myScaninfo);
	para_plan_.updateMap(cost_map);
	switch (gis_status_tmp)
	{
	case 2:   //路径跟踪
	{
		/*平行线+导航圆*/
		/*		
		checkDriveMode();

		getParaLines(gis_center_line,
			gis_para_interval, gis_left_len, gis_right_len,
			gis_para_lines, gis_para_num,
			gis_center_id, gis_para_speed_limit);
		gis_nearest_id = para_plan_.SelectNearestWay(gis_para_lines, gis_para_num);
		para_plan_.SelectSentWay(gis_para_lines, gis_para_num,
			gis_nearest_id, gis_center_id);
		speedsent = para_plan_.processGisSpeed();
		for (int i = 0; i<301; i++) {
			roadpts_Sent[i] = para_plan_.sent_pts[i];
			roadpts[i] = roadpts_Sent[i];
		}
		
		if (DriveMode == 1) {//
			navCircle.RoamDirection = 3;
			navCircle.variance_ = variance;
			for (int i = 0; i<720; i++) {
				navCircle.fused_scan[i].y = -(myScaninfo.ScanInfoX[i] - 1500) / 50.0;
				navCircle.fused_scan[i].x = (myScaninfo.ScanInfoY[i] - 1000) / 50.0;
			}
			//导航圆规划
			navCircle.processLaser(roadpts);

			for (int i = 0; i<301; i++)
			{
				roadpts_Sent[i] = navCircle.roadpts_laser[i];
			}
			speedsent = navCircle.speed_laser;
			//speedsent = (speedsent*speedfiler + speedsent_last*(100-speedfiler))/100;
			
		}
		*/		
		checkDriveMode();

		getParaLines(gis_center_line,
						gis_para_interval, gis_left_len, gis_right_len,
						gis_para_lines, gis_para_num,
						gis_center_id, gis_para_speed_limit);

		gis_nearest_id = para_plan_.SelectNearestWay(gis_para_lines, gis_para_num);

		para_plan_.SelectSentWay(gis_para_lines, gis_para_num,
									gis_nearest_id, gis_center_id);

		speedsent = para_plan_.processGisSpeed();
		for (int i = 0; i<301; i++) {
			roadpts_Sent[i] = para_plan_.sent_pts[i];
			roadpts[i] = roadpts_Sent[i];
		}

		navCircle.follow_gis_navCircle_ = follow_gis_navCircle;
		if(avoidobstacle_hole_flag ==1 || navCircle.follow_gis_navCircle_)
		        DriveMode = 1;

		if (DriveMode == 1 || navCircle.follow_gis_navCircle_) {//
			navCircle.RoamDirection = 3;
			navCircle.variance_ = variance;
			for (int i = 0; i<720; i++) {
				navCircle.fused_scan[i].y = -(myScaninfo.ScanInfoX[i] - 1500) / 50.0;
				navCircle.fused_scan[i].x = (myScaninfo.ScanInfoY[i] - 1000) / 50.0;
			}
			//导航圆规划
			if(follow_gis_navCircle)
				navCircle.processLaser(gis_center_line);
			else
				navCircle.processLaser(roadpts);
			for (int i = 0; i<301; i++)
			{
				roadpts_Sent[i] = navCircle.roadpts_laser[i];
			}
			speedsent = navCircle.speed_laser;

			//speedsent = (speedsent*speedfiler + speedsent_last*(100-speedfiler))/100;
		}

		speedsent = (speedsent * 30 + speedsent_last*(100 - 30)) / 100;
		// speed min limitation

		speedsent_last = speedsent;
		cout << "Distance to end: " << Dis2End << endl;
		// *** 终点停车 *** //
		if (DriveCircle == 0)//是否绕圈跑标志位，此为非绕圈，终点停车
		{
			if (Dis2End >= 30) {
				speedsent = speedsent;
			}
			else if (Dis2End <= 4.0) {
				speedsent = 0;
			}
			else {
				speedsent = speedsent * sqrt((Dis2End - 4.0) / ((30.0 - 4.0))); //线性减速
				if (speedsent < 3000)
					speedsent = 3000;
			}
		}
		break;
	}
	case 3:   //一键返航
	{
		/*平行线+导航圆*/
/*		
		checkDriveMode();

		getParaLines(gis_center_line,
			gis_para_interval, gis_left_len, gis_right_len,
			gis_para_lines, gis_para_num,
			gis_center_id, gis_para_speed_limit);
		gis_nearest_id = para_plan_.SelectNearestWay(gis_para_lines, gis_para_num);
		para_plan_.SelectSentWay(gis_para_lines, gis_para_num,
			gis_nearest_id, gis_center_id);
		speedsent = para_plan_.processGisSpeed();
		for (int i = 0; i<301; i++) {
			roadpts_Sent[i] = para_plan_.sent_pts[i];
			roadpts[i] = roadpts_Sent[i];
		}
		
		if (DriveMode == 1) {//
			navCircle.RoamDirection = 3;
			navCircle.variance_ = variance;
			for (int i = 0; i<720; i++) {
				navCircle.fused_scan[i].y = -(myScaninfo.ScanInfoX[i] - 1500) / 50.0;
				navCircle.fused_scan[i].x = (myScaninfo.ScanInfoY[i] - 1000) / 50.0;
			}
			//导航圆规划
			navCircle.processLaser(roadpts);

			for (int i = 0; i<301; i++)
			{
				roadpts_Sent[i] = navCircle.roadpts_laser[i];
			}
			speedsent = navCircle.speed_laser;
			//speedsent = (speedsent*speedfiler + speedsent_last*(100-speedfiler))/100;
			
		}
*/		
		checkDriveMode();

		getParaLines(gis_center_line,
						gis_para_interval, gis_left_len, gis_right_len,
						gis_para_lines, gis_para_num,
						gis_center_id, gis_para_speed_limit);
		gis_nearest_id = para_plan_.SelectNearestWay(gis_para_lines, gis_para_num);
		para_plan_.SelectSentWay(gis_para_lines, gis_para_num,
									gis_nearest_id, gis_center_id);

		speedsent = para_plan_.processGisSpeed();
		for (int i = 0; i<301; i++) {
			roadpts_Sent[i] = para_plan_.sent_pts[i];
			roadpts[i] = roadpts_Sent[i];
		}

		navCircle.follow_gis_navCircle_ = follow_gis_navCircle;
        if(avoidobstacle_hole_flag ==1 || navCircle.follow_gis_navCircle_)
		        DriveMode = 1;
		        
		if (DriveMode == 1 || navCircle.follow_gis_navCircle_) {//
			navCircle.RoamDirection = 3;
			navCircle.variance_ = variance;
			for (int i = 0; i<720; i++) {
				navCircle.fused_scan[i].y = -(myScaninfo.ScanInfoX[i] - 1500) / 50.0;
				navCircle.fused_scan[i].x = (myScaninfo.ScanInfoY[i] - 1000) / 50.0;
			}
			//导航圆规划
			if(follow_gis_navCircle)
				navCircle.processLaser(gis_center_line);
			else
				navCircle.processLaser(roadpts);
			for (int i = 0; i<301; i++)
			{
				roadpts_Sent[i] = navCircle.roadpts_laser[i];
			}
			speedsent = navCircle.speed_laser;
			//speedsent = (speedsent*speedfiler + speedsent_last*(100-speedfiler))/100;
			
		}

		speedsent = (speedsent * 30 + speedsent_last*(100 - 30)) / 100;
		speedsent_last = speedsent;
		cout << "Distance to end: " << Dis2End << endl;
		// *** 终点停车 *** //
		if (DriveCircle == 0)//是否绕圈跑标志位，此为非绕圈，终点停车
		{
			if (Dis2End >= 30) {
				speedsent = speedsent;
			}
			else if (Dis2End <= 4.0) {
				speedsent = 0;
			}
			else {
				speedsent = speedsent * sqrt((Dis2End - 4.0) / ((30.0 - 4.0))); //线性减速
				if (speedsent < 3000)
					speedsent = 3000;
			}
		}
		break;
	}
	case 4:    //人员低速跟随
	{
		//障碍物，弹坑清零
		avoidobstacle_hole_flag = 0;
		navCircle.follow_gis_navCircle_ = false;

		// 跟踪目标丢失判断， 未接收到目标信息，停车操作
		// header: time_stamp: microsecond; time_now: getCurrentTime:millisecond
		if((time_now - track_target.header.time_stamp)/1000.0 >= 1.0 || track_miss) {
		// if(track_miss){
			std::cout << "\033[0;31mNo Track_target info received!duration = " << (float)(time_now - track_target.header.time_stamp) << "\033[0m\n";
			printf("timenow = %f\n",(float)time_now);
			printf("tracktime = %f\n",(float)track_target.header.time_stamp);
			DriveMode = 1;
			for (int i = 0; i<301; i++) {
				roadpts_Sent[i].x = 1500;
				roadpts_Sent[i].y = 1000;
			}
			speedsent = 0;
			// if(speedsent_last >= 4000)
			// 	speedsent = (speedsent*speedfiler + speedsent_last*(100 - speedfiler)) / 100;

			speedsent_last = speedsent;
		}
		else {
			DriveMode = 1;
			navCircle.RoamDirection = 3;
			for (int i = 0; i<720; i++)
			{
				navCircle.fused_scan[i].y = -(myScaninfo.ScanInfoX[i] - 1500) / 50.0;
				navCircle.fused_scan[i].x = (myScaninfo.ScanInfoY[i] - 1000) / 50.0;
			}
			//
			for (int i = 0; i < 301; i++) {
				roadpts[i].x = position_x;
				roadpts[i].y = position_y;
			}
			//导航圆规划
			navCircle.processLaser(roadpts);

			for (int i = 0; i<301; i++)
			{
				roadpts_Sent[i] = navCircle.roadpts_laser[i];
			}

			chase_sp_goal = 15000;//0303yxw,人员跟随模式下的跟随速度：目标跟踪最大速度8km/h，3km/h跟踪距离10m
			persion_dis = sqrt(position_lidar_x * position_lidar_x + position_lidar_y * position_lidar_y);//跟随人员距离
			stop_dis = 3.0;		//停车距离
			if (persion_dis <= stop_dis) 
				persion_dis = stop_dis;
			if (persion_dis >= 20) {
				speedsent = chase_sp_goal;
			}
			//2022.2.28 yuan add
			else if (persion_dis <= stop_dis)
			{
				speedsent = 0;
			}
			else {
				auto tmp_ = (persion_dis - stop_dis) / (15 - stop_dis);
				speedsent = chase_sp_goal * tmp_ * tmp_; //二次减速
				//speedsent = 4* chase_sp_goal * (persion_dis - stop_dis) * (persion_dis - stop_dis) / ((20 - stop_dis) * (20 - stop_dis));  //二次减速
				if (speedsent < 1500) //1500
					speedsent = 1500;

			}
			//speedsent = navCircle.speed_laser;
			speedsent = (speedsent*speedfiler + speedsent_last*(100 - speedfiler)) / 100;
			if (speedsent > 20000)
				speedsent = 20000;
			speedsent_last = speedsent;
			//cout << "speedsent: "<< speedsent << endl;
		}
		break;
	}
	case 5:    //人员绕桩跟随
	{
		//障碍物，弹坑清零
		avoidobstacle_hole_flag = 0;
		navCircle.follow_gis_navCircle_ = false;

		DriveMode = 1;
		navCircle.RoamDirection = 3;
		for (int i = 0; i<720; i++)
		{
			navCircle.fused_scan[i].y = -(myScaninfo.ScanInfoX[i] - 1500) / 50.0;
			navCircle.fused_scan[i].x = (myScaninfo.ScanInfoY[i] - 1000) / 50.0;
		}
		//
		for (int i = 0; i < 301; i++) {
			roadpts[i].x = position_x;
			roadpts[i].y = position_y;
		}
		//导航圆规划
		navCircle.processLaser(roadpts);

		for (int i = 0; i<301; i++)
		{
			roadpts_Sent[i] = navCircle.roadpts_laser[i];
		}
		
		//
		for(int i=0; i<301;i++){
			if(i < 200){
				roadpts_Sent[i].x = 1500;
				roadpts_Sent[i].y = i*5;				
			}else{
					
				roadpts_Sent[i].x = (i-200)*(position_x - 1500)/100.0 + 1500.0;
				roadpts_Sent[i].y = (i-200)*(position_y - 1000)/100.0 + 1000.0;		
			}		
		}
		chase_sp_goal = 8000;//0303yxw,目标跟踪最大速度8km/h，3km/h跟踪距离10m
		persion_dis = sqrt(position_lidar_x * position_lidar_x + position_lidar_y * position_lidar_y);
		stop_dis = 1.5;
		cout << "persion_dis: "<< persion_dis << endl;
		if (persion_dis <=stop_dis) persion_dis = stop_dis;
		if (persion_dis >= 20) {  //20
			speedsent = chase_sp_goal;
		}
		//2022.2.28 yuan add
		else if (persion_dis <= stop_dis)
		{
			speedsent = 0;
		}
		else {
			speedsent = chase_sp_goal * (persion_dis - stop_dis) / ((20 - stop_dis)); //线性减速
			//speedsent = 4* chase_sp_goal * (persion_dis - stop_dis) * (persion_dis - stop_dis) / ((20 - stop_dis) * (20 - stop_dis));  //二次减速
			if (speedsent < 2500)
				speedsent = 2500;

		}
		//speedsent = navCircle.speed_laser;
		speedsent = (speedsent*speedfiler + speedsent_last*(100 - speedfiler)) / 100;
		if (speedsent > 20000)
			speedsent = 20000;
		speedsent_last = speedsent;
		//cout << "speedsent: "<< speedsent << endl;
		break;
	}
	case 6:    //人员目标远距离探测
	{
		//障碍物，弹坑清零
		avoidobstacle_hole_flag = 0;
		navCircle.follow_gis_navCircle_ = false;

		//if((time_now - track_target.header.time_stamp) / 1000.0 >= 3.0) {
		if(0){
			// ROS_WARN("No Track_target info received!");
			std::cout << "\033[0;31mNo Track_target info received!\033[0m\n";
			DriveMode = 1;
			for (int i = 0; i<301; i++) {
				roadpts_Sent[i].x = 1500;
				roadpts_Sent[i].y = 1000;
			}
			speedsent = 0;
			if(speedsent_last >= 2500)
				speedsent = (speedsent*speedfiler + speedsent_last*(100 - speedfiler)) / 100;

			speedsent_last = speedsent;
		}
		else {
			DriveMode = 1;
			navCircle.RoamDirection = 3;
			for (int i = 0; i<720; i++)
			{
				navCircle.fused_scan[i].y = -(myScaninfo.ScanInfoX[i] - 1500) / 50.0;
				navCircle.fused_scan[i].x = (myScaninfo.ScanInfoY[i] - 1000) / 50.0;
			}
			//
			for (int i = 0; i < 301; i++) {
				roadpts[i].x = position_x;
				roadpts[i].y = position_y;
			}
			//导航圆规划
			navCircle.processLaser(roadpts);

			for (int i = 0; i<301; i++)
			{
				roadpts_Sent[i] = navCircle.roadpts_laser[i];
			}

			chase_sp_goal = 8000;//0303yxw,目标跟踪最大速度8km/h，3km/h跟踪距离10m
			persion_dis = sqrt(position_lidar_x * position_lidar_x + position_lidar_y * position_lidar_y);
			stop_dis = 3.0;
			if (persion_dis <= stop_dis) 
				persion_dis = stop_dis;
			if (persion_dis >= 20) {
				speedsent = chase_sp_goal;
			}
			else if (persion_dis <= stop_dis) {
				speedsent = 0;
			}
			else {
				speedsent = chase_sp_goal * (persion_dis - stop_dis) / ((20 - stop_dis)); //线性减速
				//speedsent = 4* chase_sp_goal * (persion_dis - stop_dis) * (persion_dis - stop_dis) / ((20 - stop_dis) * (20 - stop_dis));  //二次减速
				if (speedsent < 2500)
					speedsent = 2500;

			}
			//speedsent = navCircle.speed_laser;
			speedsent = (speedsent*speedfiler + speedsent_last*(100 - speedfiler)) / 100;
			if (speedsent > 20000)
				speedsent = 20000;
			speedsent_last = speedsent;
			//cout << "speedsent: "<< speedsent << endl;
		}
		break;
	}
	case 7:    //车辆目标跟随
	{
		//障碍物，弹坑清零
		avoidobstacle_hole_flag = 0;
		navCircle.follow_gis_navCircle_ = false;
		
		double dis_min = 1000000000.0;
		int minIndex = 0;
		
		//障碍物中剔除跟踪人员
		if(scan_filter_flag){
			for (int i = 0; i < 720; i++) {
				if(i>320 && i< 400){
					myScaninfo.ScanInfoX[i] = (myScaninfo.ScanInfoX[i] - 1500) * 100 + 1500;
					myScaninfo.ScanInfoY[i] = (myScaninfo.ScanInfoY[i] - 1000) * 100 + 1000;
				}
			}
		}

		processScan(myScaninfo);
		para_plan_.updateMap(cost_map);	
		if((((time_now - track_target.header.time_stamp) / 1000.0 >= 1.0)) || track_miss) {
		// if(track_miss){
			std::cout << "\033[0;31mNo Track_target info received!\033[0m\n";
			DriveMode = 1;
			for (int i = 0; i<301; i++) {
				roadpts_Sent[i].x = 1500;
				roadpts_Sent[i].y = 1000;
			}
			speedsent = 0;
			// if(speedsent_last >= 4000)
			// 	speedsent = (speedsent*speedfiler + speedsent_last*(100 - speedfiler)) / 100;
			speedsent_last = speedsent;
		}
		else {

			DriveMode = 1;
			navCircle.RoamDirection = 3;
			for (int i = 0; i<720; i++)
			{
				navCircle.fused_scan[i].y = -(myScaninfo.ScanInfoX[i] - 1500) / 50.0;
				navCircle.fused_scan[i].x = (myScaninfo.ScanInfoY[i] - 1000) / 50.0;
			}
			//
			for (int i = 0; i < 301; i++) {
				roadpts[i].x = position_x;
				roadpts[i].y = position_y;
			}
			//导航圆规划
			navCircle.processLaser(roadpts);

			for (int i = 0; i<301; i++)
			{
				roadpts_Sent[i] = navCircle.roadpts_laser[i];
			}
			persion_dis = sqrt(position_lidar_x * position_lidar_x + position_lidar_y * position_lidar_y);


			// chase_sp_goal = navCircle.speed_laser; 
			// persion_dis = sqrt(position_lidar_x * position_lidar_x + position_lidar_y * position_lidar_y);
			// stop_dis = 6.0;
			// if (persion_dis <= stop_dis)
			// 	persion_dis = stop_dis;
			// if (persion_dis >= 20) {
			// 	speedsent = chase_sp_goal;
			// }
			// else if(persion_dis <= 8.0){
			// 	speedsent = 0;
			// }	
			// else{
			// 	speedsent = chase_sp_goal * (persion_dis - stop_dis) / ((16 - stop_dis)); //线性减速
			// 	//speedsent = 4* chase_sp_goal * (persion_dis - stop_dis) * (persion_dis - stop_dis) / ((20 - stop_dis) * (20 - stop_dis));  //二次减速
			// 	if (speedsent < 2500)
			// 		speedsent = 2500;
			// }

			/***跟车PID***/
			

			pid.L_tar = set_track_dis(speed_smooth);  //待计算
			acc_pid = PID_Contrl(&pid, persion_dis);
			speedsent = (int)((speed_smooth+acc_pid)*3600);

			/***抗积分饱和PID***/
			// pid_anti_inte.L_tar = set_track_dis(vehicle_speed);
			// acc_pid = PID_Contrl_Anti_inte(&pid_anti_inte, persion_dis, vehicle_speed);
			// speedsent = (int)((vehicle_speed+acc_pid)*3600);

			/*{
				
				if (vehicle_speed >= 15.0 && persion_dis <= 10.0) {
					speedsent = 0;
				}
				if (vehicle_speed >= 10.0 && persion_dis <= 9.0) {
					speedsent = 0;
				}
				if (persion_dis <= 8.0) {
					speedsent = 0;
				}
			}*/
			//speedsent = navCircle.speed_laser;
			speedsent = (speedsent*speedfiler + speedsent_last*(100 - speedfiler)) / 100;
			cout << "\033[1;31m相对速度： " << delta_v << "\033[0m\n";
			stop_now = check_stop(speed_smooth, persion_dis, delta_v);
			if(stop_now){
				speedsent = 1000;
				std::cout << "\033[0;31mEmergency Stop\n\033[0m";
			}
			// if (persion_dis < 6.0)
 			// 	speedsent = 1000;
			if(persion_dis < 4.0){//小于2m/s
				speedsent = 0;
				std::cout << "\033[0;31mNormal Stop\n\033[0m";
			}

			if(stop_flag){
				speedsent = 0;
				std::cout << "\033[0;31mObstacle Stop\n\033[0m";
			}
 			//if(persion_dis < 6.0 && persion_dis >= 5.0)
 			//	speedsent = 1000;
 			//if(persion_dis < 5.0)
 			//	speedsent = 0;
			if (speedsent > maxspeed_ocu * 3600)
				speedsent = maxspeed_ocu * 3600;
			if (speedsent <= 0)
				speedsent = 0;
			speedsent_last = speedsent;
		}
		break;
	}
	case 8:    //暂停
	{
		DriveMode = 0;
		for (int i = 0; i<301; i++) {
			roadpts_Sent[i].x = 1500;//(int)gis_sub_msg.x[i];
			roadpts_Sent[i].y = i * 300;//(int)gis_sub_msg.y[i];
		}
		speedsent = 0;
		break;
	}
	case 9:    //恢复自动驾驶功能
	{
		DriveMode = 0;
		for (int i = 0; i<301; i++) {
			roadpts_Sent[i].x = 1500;//(int)gis_sub_msg.x[i];
			roadpts_Sent[i].y = i * 300;//(int)gis_sub_msg.y[i];
		}
		speedsent = 0;
		break;
	}
	case 10:   //停止自动驾驶功能
	{
		DriveMode = 0;
		for (int i = 0; i<301; i++) {
			roadpts_Sent[i].x = 1500;//(int)gis_sub_msg.x[i];
			roadpts_Sent[i].y = i * 300;//(int)gis_sub_msg.y[i];
		}
		speedsent = 0;
		break;
	}
	default:
		break;
	}
}

/**
 * @brief: 发送心跳
 * @description: 
 * @param {*}
 * @return {*}
 */
void planModule::HeartBeat()
{
    // printf("HeartBeat\n");
    mHeart_header.time_stamp = getCurrentTime();
    mHeart_header.seq++;
    mHeart_header.message_type = cngicuvc::messages::MessageType::PLAN_HEART_BEAT;
    printf("mHeart_data.status = 0x%x\n",mHeart_data.status);
    dnet_msg_t send_msg2((void*)&mHeart_data,sizeof(mHeart_data));
    pub_HeartCmd.send_pack((void*)&mHeart_header,sizeof(mHeart_header),&send_msg2);
	// printf("finish heartBeat\n");
    // printf("Done");
}

/**
 * @brief: 发送规划结果
 * @description: 
 * @param {*}
 * @return {*}
 */
void planModule::send_plan_results()
{
	//HEADER
	// plan_result.header.frame_id = "PLANRESULT";
	plan_result.header.frame_id = 'P';
	plan_result.header.time_stamp = getCurrentTime();
	plan_result.header.seq++;
	//目标轨迹
	for (int j = 0; j<301; j++)
	{
		plan_result.RoadPoints[j].x = roadpts_Sent[j].x;
		plan_result.RoadPoints[j].y = roadpts_Sent[j].y;
		//planresult.ptsy[j]=roadpts_Sent[j].y;
		//cout << "GIS y ：" << planresult.ptsx[j] << endl;
	}
	//目标速度、降级、行驶状态标志位
	plan_result.SpeedLimit = speedsent;
	plan_result.deratedflag = deratedflag_;
	plan_result.gis_status = gis_status_;
	plan_result.startdis = dis2start;
	plan_result.far_to_start = far2start;// 不过远:0 过远：1
	/*feng 20200322 增加规划状态和跟踪偏差*/
	unsigned char Planner_status = 1; // 无路径:0 有路径：1
	if (speedsent == 0) 
		Planner_status = 0;
	plan_result.Planner_status = Planner_status;

	unsigned int tracking_deviation;
	tracking_deviation = cal_tracking_deviation();
	plan_result.tracking_deviation = tracking_deviation;

	//publish the topic
	// plan_result_pub_.publish(plan_result);
	//  pub plan_result;
	plan_result.header.time_stamp = getCurrentTime();
	plan_result.header.seq++;
	plan_result.header.message_type = cngicuvc::messages::MessageType::PlanResultType;
	unsigned int sz_big = (unsigned int)sizeof(PlanResult);
	auto sz_small = (unsigned int)sizeof(cngicuvc::messages::Header);
	dnet_msg_t send_msg3;
	send_msg3.re_size(sz_big - sz_small);
	memcpy(send_msg3.data(), &plan_result.SpeedLimit, sz_big - sz_small);
	int send_num3 = pub_PlanCmd.send_pack(&plan_result.header, sz_small, &send_msg3);
	printf("plan result  speedsent: %ld m/h \n", speedsent);
	
	long long int nowtime = getCurrentTime();
	printf("\033[40;33m plan result sent frequency: %lf Hz \033[0m \n", 1./(static_cast<double>(nowtime - plan_time)*1e-3));
	plan_time = nowtime;

	// HeartBeat();
	//cout << "planresult.speed ：" << planresult.speed << endl;
	//cout << sizeof(planresult)<< endl;
	//snd_msg(&planresult, sizeof(planresult));
	
	// *** 发送规划状态->HMI *** //
	// unsigned char Planner_status = 1; // 无路径:0 有路径：1
	// if (speedsent == 0) Planner_status = 0;
		
	//
	//将规划状态及控制偏差发送给监控模块
	//plantoHMIdata.planresult = Planner_status;
	//plantoHMIdata.tracking_deviation = cal_tracking_deviation();
}

/**
 * @brief: 显示规划界面
 * @description: 
 * @param {int} gis_status_tmp
 * @return {*}
 */
void planModule::display(int gis_status_tmp) {
	///COST MAP///
	//img_show = Mat::zeros(IMG_SHOW_HEIGHT, IMG_SHOW_WIDTH, CV_8UC3);
	Mat mat_255(IMG_SHOW_HEIGHT, IMG_SHOW_WIDTH, CV_8UC1, Scalar(255, 255, 255));
	Mat mat_255_L(Image_L, Image_L, CV_8UC1, Scalar(255, 255, 255));
	Mat mattemp[3];
	Mat mat_tmp(IMG_SHOW_HEIGHT, IMG_SHOW_WIDTH, CV_8UC1);
	Mat mat_tmp_L(Image_L, Image_L, CV_8UC1);
	subtract(mat_255_L, para_plan_.cost_map, mat_tmp_L);
	resize(mat_tmp_L, mat_tmp, mat_tmp.size());
	mat_tmp.copyTo(mattemp[0]);
	mat_255.copyTo(mattemp[1]);
	mat_255.copyTo(mattemp[2]);
	merge(mattemp, 3, img_show);

	/// CAR ///
	putpic(img_show,cvPoint((1500 - CAR_WIDTH / 2) / SQ_TO_IMG, (2000 - CAR_LENGTH / 2) / SQ_TO_IMG),
	 	cvPoint((1500 + CAR_WIDTH / 2) / SQ_TO_IMG, (2000 + CAR_LENGTH / 2) / SQ_TO_IMG),"car.png");

	// rectangle(img_show, cvPoint((1500 - CAR_WIDTH / 2) / SQ_TO_IMG, (2000 - CAR_LENGTH / 2) / SQ_TO_IMG),
	// cvPoint((1500 + CAR_WIDTH / 2) / SQ_TO_IMG, (2000 + CAR_LENGTH / 2) / SQ_TO_IMG),
	// FOREGROUND, 3);//color:FOREGROUND
	// circle(img_show, cvPoint((1500 - CAR_WIDTH / 2) / SQ_TO_IMG, (2000 + CAR_LENGTH / 3) / SQ_TO_IMG), 4, FOREGROUND, -1);
	// circle(img_show, cvPoint((1500 - CAR_WIDTH / 2) / SQ_TO_IMG, (2000 - CAR_LENGTH / 3) / SQ_TO_IMG), 4, FOREGROUND, -1);
	// circle(i_show, cvPoint((1500 + CAR_WIDTH / 2) / SQ_TO_IMG, (2000 + CAR_LENGTH / 3) / SQ_TO_IMG), 4, FOREGROUND, -1);
	// circle(img_show, cvPoint((1500 + CAR_WIDTH / 2) / SQ_TO_IMG, (2000 - CAR_LENGTH / 3) / SQ_TO_IMG), 4, FOREGROUND, -1);
	// TODO:改为带有方向箭头的车辆示意图
	/// ****** GIS LINE ****** ///
	drawDotedLine(gis_center_line, 301, BLUE, 6);//TODO:改为与红色区分度高的加粗虚线显示
	/// ****** PARA LINES ****** ///
	// if (DriveMode == 0 && (gis_status_tmp == 1 || gis_status_tmp == 4)) {
	// 	for (int i = 0; i < gis_para_num; i++)
	// 		drawLine(gis_para_lines[i], 301, GREEN, 1);
	// }

	/// ****** SENT LINE ****** ///
	drawLine(roadpts_Sent, 301, RED, 3);
	//TODO:叠加人员目标、车辆目标标识
	/// ****** NEW SCAN ****** ///
	drawLine(new_scan_3000, 720, BLACK, 2);
	/// ****** NAVIGATION CIRCLE ****** ///
	if (gis_status_tmp == 2 || gis_status_tmp == 3 || gis_status_tmp == 6 || (DriveMode == 1 && (gis_status_tmp == 1 || gis_status_tmp == 4))) {
		circle(img_show, Point(navCircle.gps_x / SQ_TO_IMG, (2999 - navCircle.gps_y) / SQ_TO_IMG), 8, PURPLE, -1);//color:PURPLE
	}//TODO:跟踪提示信息
	
	//目标点
	
	// addWeighted(img_show,1.0,img_back,1.0,0,img_show);
	/// ****** NAVIGATION CIRCLE ****** ///
	//if (gis_status_tmp == 1 || gis_status_tmp == 4) {
	//	cv::line(img_show, Point(point_start.x / SQ_TO_IMG, (2999 - point_start.y) / SQ_TO_IMG), Point(point_end.x / SQ_TO_IMG, (2999 - point_end.y) / SQ_TO_IMG), CV_RGB(0, 0, 255), 3);
	//}
	/// ****** DRAW TXT ****** ///
	int fontFace = CV_FONT_HERSHEY_COMPLEX;
	double fontScale = 0.8;
	int thickness = 2;
	char strtemp[100];

	// sent speed
	// if(display_debug){
	sprintf(strtemp, "S_SPEED: %ld", speedsent);
	putText(img_show, strtemp, Point(20, 50), fontFace, fontScale, RED, thickness);
	// }

	// g_distancefront
	if (DriveMode == 0 && (gis_status_tmp == 1 || gis_status_tmp == 4) && display_debug)
	{
		sprintf(strtemp, "g_distancefront: %.2lfm", para_plan_.g_distancefront / 50.0);
		putText(img_show, strtemp, Point(20, 75), fontFace, fontScale, RED, thickness);
	}
	// 跟人显示g_distancefront
	if ((gis_status_tmp == 1 || gis_status_tmp == 4) && display_debug) {
		sprintf(strtemp, "variance: %.2lf", variance);
		putText(img_show, strtemp, Point(20, 100), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "Dis2End: %.2lf", dis2end);
		putText(img_show, strtemp, Point(20, 200), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "Dis2Start: %.2lf", dis2start);
		putText(img_show, strtemp, Point(20, 225), fontFace, fontScale, RED, thickness);
	}
	
	if(display_debug){
		sprintf(strtemp, "DriveMode: %d", DriveMode);
		putText(img_show, strtemp, Point(20, 125), fontFace, fontScale, RED, thickness);
	}

	if ((gis_status_tmp == 2 || gis_status_tmp == 3 || gis_status_tmp == 6) && display_debug) {
		sprintf(strtemp, "chase_sp_goal: %.2f", chase_sp_goal);
		putText(img_show, strtemp, Point(20, 75), fontFace, fontScale, RED, thickness);

		sprintf(strtemp, "persion_dis: %.2f", persion_dis);
		putText(img_show, strtemp, Point(20, 150), fontFace, fontScale, RED, thickness);

		sprintf(strtemp, "stop_dis: %.2f", stop_dis);
		putText(img_show, strtemp, Point(20, 175), fontFace, fontScale, RED, thickness);
	}

	if(display_debug){
		sprintf(strtemp, "M_SPEED: %.2f km/h", maxspeed_ocu*3.6);
		putText(img_show, strtemp, Point(20, 180), fontFace, fontScale, RED, thickness);

		sprintf(strtemp, "V_SPEED: %.2f km/h", vehicle_speed * 3.6);
		putText(img_show, strtemp, Point(20, 250), fontFace, fontScale, RED, thickness);
	}

	//跟车PID显示
	if(gis_status_tmp == 7 && display_debug) {
		sprintf(strtemp, "vehicle_dis: %.2f", persion_dis);
		putText(img_show, strtemp, Point(20, 150), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "Ins speed: %.2f km/h", speed_from_ins*3.6);
		putText(img_show, strtemp, Point(20, 200), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "smooth speed: %.2f km/h", speed_smooth*3.6);
		putText(img_show, strtemp, Point(20, 225), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "acc pid: %.2f km/h", acc_pid*3.6);
		putText(img_show, strtemp, Point(20, 270), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "L_err: %.2f m", pid.LastError);
		putText(img_show, strtemp, Point(20, 300), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "target L: %.2f m", pid.L_tar);
		putText(img_show, strtemp, Point(20, 320), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "delta_V: %.2f m/s", delta_v);
		putText(img_show, strtemp, Point(20, 340), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "stop_check: %d", (int)stop_now);
		putText(img_show, strtemp, Point(20, 360), fontFace, fontScale, RED, thickness);
	}
	
	// namedWindow("plan_map", 0);
	if(display_debug){
		// img_back = img_show.clone();
		draw_plan_state(img_show, 0, 0);
		// addWeighted(img_show,0.5,img_back,0.5,3,img_sum);
		putpic(img_show,Point(130, 640),Point(220, 700),"ins.png");
		putpic(img_show,Point(263, 640),Point(353, 700),"lidar.png");
		putpic(img_show,Point(395, 640),Point(485, 700),"platform.png");
		putpic(img_show,Point(527, 640),Point(617, 700),"track.png");
	}

	if((gis_status_tmp == 7 ||gis_status_tmp == 4 || gis_status_tmp == 6 || gis_status_tmp == 2) && track_miss) {
		putpic(img_show,Point(195, 460),Point(555, 540),"trackmiss.png");//    360-80
	}

	// for(int k=0; k<roadedge_result.road_param.size(); ++k){
	// 	vector<cv::Point> road_points;
	// 	for(int i=0; i<roadedge_result.road_param[k].left_points.size(); ++i){
	// 		cv::Mat rpoint = cv::Mat_<double>(3,1);
	// 		rpoint.at<double>(0,0) = (roadedge_result.road_param[k].left_points[i][0]);
	// 		rpoint.at<double>(1,0) = (roadedge_result.road_param[k].left_points[i][1]);
	// 		rpoint.at<double>(2,0) = 1;
	// 		cout<<"\033[40;32m****************  *************\033[0m"<<endl;
	// 		cv::Mat projectpoint =  cv::Mat_<double>(3,1);
	// 		cout<<"\033[40;32m****************  1 *************\033[0m"<<endl;
	// 		projectpoint = Trans_*rpoint;
	// 		float px = (projectpoint.at<double>(0,0)/projectpoint.at<double>(0,2))/5 - 100/2;
	// 		float py = (projectpoint.at<double>(0,1)/projectpoint.at<double>(0,2))/5 - 100;
	// 		cout<<"\033[40;32m**************** "<<px<<" "<<py<<" *************\033[0m"<<endl;

	// 		cv::circle(img_sum, cv::Point((int)(px/0.08 + 375), (int)(py/0.08 + 500)), 5, cv::Scalar(0,0,255), -1);
	// 		road_points.push_back(cv::Point((int)(px/0.08 + 375), (int)(py/0.08 + 500)));			
	// 		cout<<"\033[40;32m**************** "<<(int)(px/0.08 + 375)<<" "<<(int)(py/0.08 + 500)<<" *************\033[0m"<<endl;		
	// 	}
	// 	if(road_points.size()>1){
	// 		for(int i =1 ; i<road_points.size()-1 ;++i){
	// 				if(road_points[i-1].x < 0 || road_points[i-1].x >= 750 ||
	// 					road_points[i-1].y<0 || road_points[i-1].y>=750 ||
	// 					road_points[i].x < 0 || road_points[i].x >= 750 ||
	// 					road_points[i].y<0 || road_points[i].y>=750 )
	// 					continue;
	// 				cv::line(img_sum, road_points[i-1], road_points[i], cv::Scalar(211,0,148), 3 );
	// 		}
	// 	}

	// 	vector<cv::Point> road_points_r;
	// 	for(int i=0; i<roadedge_result.road_param[k].right_points.size(); ++i){
	// 		cv::Mat rpoint = cv::Mat_<double>(3,1);
	// 		rpoint.at<double>(0,0) = (roadedge_result.road_param[k].right_points[i][0]);
	// 		rpoint.at<double>(1,0) = (roadedge_result.road_param[k].right_points[i][1]);
	// 		rpoint.at<double>(2,0) = 1;
	// 		cv::Mat projectpoint =  cv::Mat_<double>(3,1);
	// 		projectpoint = Trans_*rpoint;
	// 		float px = (projectpoint.at<double>(0,0)/projectpoint.at<double>(0,2))/5 - 100/2;
	// 		float py = (projectpoint.at<double>(0,1)/projectpoint.at<double>(0,2))/5 - 100;
	// 		cout<<"\033[40;32m**************** "<<px<<" "<<py<<" *************\033[0m"<<endl;
	// 		road_points_r.push_back(cv::Point((int)(px/0.08 + 375), (int)(py/0.08 + 500)));			
	// 		cv::circle(img_sum, cv::Point((int)(px/0.08 + 375), (int)(py/0.08 + 500)), 5, cv::Scalar(0,0,255), -1);
	// 		cout<<"\033[40;32m**************** "<<(int)(px/0.08 + 375)<<" "<<(int)(py/0.08 + 500)<<" *************\033[0m"<<endl;		
	// 	}
	// 	if(road_points_r.size()>1){
	// 		for(int i =1 ; i<road_points_r.size() ;++i){
	// 				if(road_points_r[i-1].x < 0 || road_points_r[i-1].x >= 750 ||
	// 					road_points_r[i-1].y<0 || road_points_r[i-1].y>=750 ||
	// 					road_points_r[i].x < 0 || road_points_r[i].x >= 750 ||
	// 					road_points_r[i].y<0 || road_points_r[i].y>=750 )
	// 					continue;
	// 				cv::line(img_sum, road_points_r[i-1], road_points_r[i], cv::Scalar(211,0,148), 3 );
	// 		}
	// 	}
	// }
	// imshow("plan_map", img_show);
	// // imshow("plan_back", img_back);
	waitKey(1);
}

/**
 * @brief: 选择规划算法--0.平行线算法 或者 1.导航圆
 * @description: 
 * @param {*}
 * @return {*}
 */
void planModule::checkDriveMode() {
//	if (variance == 0) variance = LineFit();
//	else variance = LineFit() * 0.05 + variance * 0.95;
    if (variance < 5e-4 && variance > -5e-4) {
        variance = LineFit();
    }
    else {
        variance = LineFit() * 0.05 + variance * 0.95;
    }
	//variance = LineFit();
	switch (DriveMode) {
	case 0:
		if (variance > variance_threshold2)
			DriveMode = 1;
		break;
	case 1:
		if (variance < variance_threshold1)
			DriveMode = 0;
		break;
	}
	//printf("variance: %lf, DriveMode: %d.\n",variance,DriveMode);

}

/**
 * @brief: 直线拟合进行方差求解
 * @description: 
 * @param {*}
 * @return {*}
 */
double planModule::LineFit() {

	int start_id = 0;
	int end_id = 0;
	double distance1, distancefront;
	double distancemin1;
	distancemin1 = 1000000;
	for (int j = 0; j < 301; j++) {
		distance1 = ((double)gis_center_line[j].x - 1500.0) * ((double)gis_center_line[j].x - 1500.0) +
			((double)gis_center_line[j].y - 1000.0) * ((double)gis_center_line[j].y - 1000.0);
		if (distance1 < distancemin1)
		{
			distancemin1 = distance1;
			start_id = j;
		}
	}
	for (int i = (start_id + 1); i<301; i++)
	{
		if (gis_center_line[i].y<1)
			gis_center_line[i].y = 1;
		if (gis_center_line[i].y>2999)
			gis_center_line[i].y = 2999;
		if (gis_center_line[i].x<1)
			gis_center_line[i].x = 1;
		if (gis_center_line[i].x>2999)
			gis_center_line[i].x = 2999;

		distancefront += sqrt(((double)gis_center_line[i].x - (double)gis_center_line[i - 1].x)
						*((double)gis_center_line[i].x - (double)gis_center_line[i - 1].x) 
						+ ((double)gis_center_line[i].y - (double)gis_center_line[i - 1].y)
						*((double)gis_center_line[i].y - (double)gis_center_line[i - 1].y));

		if (distancefront <= 3000) {
			end_id = i;
		}
		else { break; }
	}

	std::vector<cv::Point> points;
	cv::Vec4f line_para;
	cv::Point point0;
	double k;
	for (int i = start_id; i < end_id; i++)
	{
		points.push_back(gis_center_line[i]);
	}
	if (points.size()<1) return(variance);
	cv::fitLine(points, line_para, 2, 0, 1e-2, 1e-2);
	point0.x = line_para[2];
	point0.y = line_para[3];
	if (line_para[0] == 0) {
		point_start.x = 1500;
		point_start.y = 1000;
		point_end.x = 1500;
		point_end.y = 2999;
	}
	else
	{
		k = line_para[1] / line_para[0];
		point_start.x = 1500;
		point_start.y = 1000;

		if (k > 0)
			point_end.x = 2000;
		else
			point_end.x = 1000;
		point_end.y = k * (point_end.x - point_start.x) + point_start.y;
		if (point_end.y > 2999)
		{
			point_end.y = 2500;
			point_end.x = (point_end.y - point_start.y) / k + point_start.x;
		}
	}

	points.clear();
	double var = 0, mean = 0;
	std::vector<float> dis;
	for (int i = start_id; i < end_id; i++) {
		dis.push_back(GetDist_p2L(gis_center_line[i], point_start, point_end));
		mean += dis[i - start_id];
	}
	mean = mean / (end_id - start_id + 1);
	//get var
	for (int i = 0; i < dis.size(); i++) {
		var += (dis[i] - mean) * (dis[i] - mean);
	}
	if (dis.size() == 0)
	{
		var = 10000;
	}
	else {
		var /= dis.size();
	}
	dis.clear();
	printf("mean: %f, vat: %f, k: %lf \n", mean, var, k);
	return var;
}

/**
 * @brief: 两点距离计算公式
 * @description: 
 * @param {Point} P
 * @param {Point} a
 * @param {Point} b
 * @return {*}
 */
float planModule::GetDist_p2L(Point P, Point a, Point b) {
	int A = 0, B = 0, C = 0;
	A = a.y - b.y;
	B = b.x - a.x;
	C = a.x * b.y - a.y * b.x;
	float dis = 0;
	dis = ((float)abs(A * P.x + B *P.y + C)) / ((float)sqrtf(A*A + B*B));
	return dis;
}

/**
 * @brief: 计算车辆于参考路线的距离偏差
 * @description: 
 * @param {*}
 * @return {*}
 */
short int planModule::cal_tracking_deviation() {
	float dis;
	float min_dis = 100000;
	///\brief: 添加计算偏差程序，将GIS下发的车体3000系301个点转换至x-y系，计算最短距离.
	for (int i = 0; i < 301; i++) {
		float x_1 = (float)(gis_center_line[i].x - 1500) / 50.;
		float y_1 = (float)(gis_center_line[i].y - 1000) / 50.;
		dis = sqrt((float)(x_1*x_1) + (float)(y_1 * y_1));
		if (dis < min_dis)
			min_dis = dis;
	}
	//short int min_dis_shortint = (short int)(min_dis * 100);
	return (short int)(min_dis * 10);   //单位为分米
}
/**
 * @brief: 发送规划结果道OCU
 * @description: 
 * @param {*}
 * @return {*}
 */
void planModule::SendPlanPic(int gis_status_send_thread, int deratedflag_send_thread) {
	int fontFace = CV_FONT_HERSHEY_COMPLEX;
	double fontScale = 0.7;
	int thickness = 2;
	char strtemp[100];
	cv::Mat plan_img_send(IMG_SHOW_HEIGHT, IMG_SHOW_WIDTH, CV_8UC3, Scalar(255, 255, 255));
	Mat resizemap(320, 320, CV_8UC3, Scalar(128, 128, 128));
	if(gis_status_send_thread > 1 && gis_status_send_thread <= 10 && deratedflag_send_thread == 1) {
		img_show.copyTo(plan_img_send);
	}
	else {
		/// CAR ///
		rectangle(plan_img_send, cvPoint((1500 - CAR_WIDTH / 2) / SQ_TO_IMG, (2000 - CAR_LENGTH / 2) / SQ_TO_IMG),
		cvPoint((1500 + CAR_WIDTH / 2) / SQ_TO_IMG, (2000 + CAR_LENGTH / 2) / SQ_TO_IMG),
		FOREGROUND, 3);//color:FOREGROUND
		/// ****** Scan ****** ///
		drawLine_send(plan_img_send, new_scan_3000, 720, BLACK, 2);
		/// ****** GIS LINE ****** ///
		drawLine_send(plan_img_send, roadpts_Sent, 301, RED, 3);
	}
	
	if(display_debug){
		sprintf(strtemp, "GIS_STATUS: %d", gis_status_send_thread);
		putText(plan_img_send, strtemp, Point(20, 500), fontFace, fontScale, RED, thickness);
		sprintf(strtemp, "DERATED_FLAG: %d", deratedflag_send_thread);
		putText(plan_img_send, strtemp, Point(20, 530), fontFace, fontScale, RED, thickness);
	}
	// sprintf(strtemp, "INS");
	// putText(plan_img_send, strtemp, Point(160, 670), fontFace, fontScale, RED, thickness*2);
	// sprintf(strtemp, "Lidar");
	// putText(plan_img_send, strtemp, Point(280, 670), fontFace, fontScale, RED, thickness*2);
	// sprintf(strtemp, "Platform");
	// putText(plan_img_send, strtemp, Point(395, 670), fontFace, fontScale, RED, thickness*2);
	// sprintf(strtemp, "Track");
	// putText(plan_img_send, strtemp, Point(540, 670), fontFace, fontScale, RED, thickness*2);
	// draw_plan_state(plan_img_send, gis_status_send_thread, deratedflag_send_thread);

	cv::resize(plan_img_send, resizemap, Size(320, 320));
	// imshow("out_map", resizemap);

	//if(NetFlag){
	// NetWrite((char*)resizemap.data, RGB24_len, &udp_send);
	//}else{
	//NetInit("127.0.0.1", 13802, &udp_send);
	//}
	cv::namedWindow("plan_map2", CV_WINDOW_NORMAL);
	imshow("plan_map2", plan_img_send);
	waitKey(1);
	//定时发送，100ms发送一次
	//dnet_msleepx(100);
	return;
}

/**
 * @brief: 自主计算机的规划状态显示
 * @description: 
 * @param {int} gis_status_send_thread
 * @param {int} deratedflag_send_thread
 * @return {*}
 */
void planModule::draw_plan_state(cv::Mat& plan_img_send, int gis_status_send_thread, int deratedflag_send_thread) {
//TODO:所有标注文字改为直观中文；色块透明处理，以简易中文标注状态	
	auto now = getCurrentTime();
	double scan_duration  = (now - scan_info.header.time_stamp) / 1000.0;
	double plat_duration  = (now - plat_info.header.time_stamp) / 1000.0;
	/*惯导状态---红色:未对准，不可用；蓝色：正在对准；绿色：差分状态；黑色：非差分状态，状态较差*/
	switch (ins_info.GPS_state)
	{
	case 1:  //导航状态 //yu有卫星状态
	{	
		// if(ins_info.SatUseNum == 0)
		// 	cv::rectangle(plan_img_send, cv::Point(210, 580), cv::Point(150, 640), cv::Scalar(0,0,255), -1);
		// else if(ins_info.SatUseNum == 4 || ins_info.SatUseNum == 5)
		// 	cv::rectangle(plan_img_send, cv::Point(210, 580), cv::Point(150, 640), cv::Scalar(0,255,0), -1);
		// else
		// 	cv::rectangle(plan_img_send, cv::Point(210, 580), cv::Point(150, 640), cv::Scalar(0,0,0), -1);
		cv::rectangle(plan_img_send, cv::Point(210, 580), cv::Point(150, 640), cv::Scalar(0,255,0), -1);//绿色
		break;
	}
	// case 1:  //对准状态
	// 	cv::rectangle(plan_img_send, cv::Point(210, 580), cv::Point(150, 640), cv::Scalar(255,0,0), -1);
	// 	break;
	case 0:  //不可用状态
		cv::rectangle(plan_img_send, cv::Point(210, 580), cv::Point(150, 640), cv::Scalar(0,0,255), -1);//正在
		break;
	default:
		break;
	}
	/*雷达状态 红色无雷达信息，绿色有雷达信息*/
	if(scan_duration >= 3.0)
		cv::rectangle(plan_img_send, cv::Point(340, 580), cv::Point(280, 640), cv::Scalar(0,0,255), -1);
	else
		cv::rectangle(plan_img_send, cv::Point(340, 580), cv::Point(280, 640), cv::Scalar(0,255,0), -1);
	
	/*底盘状态*/
	if(plat_duration >= 3.0)
		cv::rectangle(plan_img_send, cv::Point(470, 580), cv::Point(410, 640), cv::Scalar(0,0,255), -1);
	else
		cv::rectangle(plan_img_send, cv::Point(470, 580), cv::Point(410, 640), cv::Scalar(0,255,0), -1);

	/*跟踪状态-- 红色：坐标为0,未初始化；绿色：有目标*/
	if(track_target.position_x == 0 && track_target.position_y == 0)
		cv::rectangle(plan_img_send, cv::Point(600, 580), cv::Point(540, 640), cv::Scalar(0,0,255), -1);
	else
		cv::rectangle(plan_img_send, cv::Point(600, 580), cv::Point(540, 640), cv::Scalar(0,255,0), -1);

}

/**
 * @brief: 
 * @description: UDP协议传送至OCU
 * @param {char} *data
 * @param {unsignedint} len
 * @param {Net_context} *
 * @return {*}
 * NetWrite((char*)resizemap.data, RGB24_len, &udp_send);
 */
int planModule::NetWrite(char *data, unsigned int len, Net_context * net_cntx)
{
	int ret = 0;
	int end_flag = htonl(0x42525653);
	int payload_len = 0;
	int stream_size = len;
	char * stream_addr = data;
	struct sockaddr_in addr;
	int addrlen = sizeof(struct sockaddr_in);
	//printf("---111---streamsize:%d----\n", stream_size);
	while (stream_size > 0) {
		payload_len = stream_size > NET_MTU_LEN ? NET_MTU_LEN : stream_size;
		ret += sendto(net_cntx->sockfd, stream_addr, payload_len, 0, (struct sockaddr*)&net_cntx->from_addr, addrlen);
		//printf("payload_len: %d, ret: %d. \n", payload_len,ret);
		stream_size -= payload_len;
		stream_addr += payload_len;
		usleep(200);
		//printf("payload_len: %d, stream_size: %d, ret: %d. \n", payload_len,stream_size,ret);
	}
	sendto(net_cntx->sockfd, (char*)&end_flag, sizeof(int), 0, (struct sockaddr*)&net_cntx->from_addr, addrlen);
	//printf("===222======ret:%d====\n",ret);
	return ret;
}

/**
 * @brief: UDP传输初始化
 * @description: 
 * @param {unsignedshort} DstPort
 * @param {Net_context} *
 * @return {*}
 */
void planModule::NetInit(char* DstIP, unsigned short DstPort, Net_context * net_cntx)
{
	int sock;
	int nSendBuf = 1024 * 1024;
	struct sockaddr_in from_addr;
	/*
	- 其中 “int domain”参数表示套接字要使用的协议簇，协议簇的在“linux/socket.h”里有详细定义，常用的协议簇：
	AF_UNIX（本机通信）
	AF_INET（TCP/IP – IPv4）
	AF_INET6（TCP/IP – IPv6）

	- 其中 “type”参数指的是套接字类型，常用的类型有：
	SOCK_STREAM（TCP流）
	SOCK_DGRAM（UDP数据报）
	SOCK_RAW（原始套接字）

	- 最后一个 “protocol”一般设置为“0”，也就是当确定套接字使用的协议簇和类型时，这个参数的值就为0，但是有时候创建原始套接字时，并不知道要使用的协议簇和类型，也就是domain参数未知情况下，这时protocol这个参数就起作用了，它可以确定协议的种类。
	socket是一个函数，那么它也有返回值，当套接字创建成功时，返回套接字，失败返回“-1”，错误代码则写入“errno”中。
*/
	sock = socket(AF_INET, SOCK_DGRAM, 0);

	setsockopt(sock, SOL_SOCKET, SO_SNDBUF, (char *)&nSendBuf, sizeof(int));
	/*
	sin_family表示地址类型，对于基于TCP/IP传输协议的通信，该值只能是AF_INET；
	sin_prot表示端口号，例如：21 或者 80 或者 27015，总之在0 ~ 65535之间；
	sin_addr表示32位的IP地址，例如：192.168.1.5 或 202.96.134.133；
	sin_zero表示填充字节，一般情况下该值为0；
	Socket数据的赋值实例：
	*/
	from_addr.sin_family = AF_INET;
	from_addr.sin_port = htons(DstPort);
	from_addr.sin_addr.s_addr = inet_addr(DstIP);

	net_cntx->sockfd = sock;
	net_cntx->from_addr = from_addr;

	if(bind(sock, ( struct  sockaddr *)&from_addr, sizeof (from_addr)) != 0){
		NetFlag = false;
	}else{
		NetFlag = true;
	}
}

/**
 * @brief: 25ms thread,发送线程
 * @description: 
 * @param {*}
 * @return {*}
 */
long int cNum = 0;
void planModule::send_thread() {
	int gis_status_send_thread, deratedflag_send_thread;
	while (1) {
		// std::cout << "while loop for send to dipan\n";
		std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
		///\brief please write your code here:
		///\code
		pthread_mutex_lock(&mutex);//上锁
		gis_status_send_thread = gis_status_;
		deratedflag_send_thread = deratedflag_;
		pthread_mutex_unlock(&mutex);//解锁
		SendPlanPic(gis_status_send_thread, deratedflag_send_thread);
		///\endcode

		cNum++;
		if (cNum > 10000) 
			cNum = 0;
		// if (cNum % 40 == 0)
		// 	std::cout << "[1] control thread: " << ((float)cNum / 40.) << std::endl;

		std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
		auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count();
		// printf("Control module process time=%d ms.\n", (int)duration);
		int delta_T = 100 - (int)duration;
		// sleep every interval and do the task again and again until times up
		if (delta_T <= 0);
		else
			std::this_thread::sleep_for(std::chrono::milliseconds(delta_T));//100ms  ~10Hz

	}
}

/**
 * @brief: 检查订阅的消息正常接收情况
 * @description: 
 * @param {*}
 * @return {*}
 */
void planModule::CheckStatus() {
	auto now = getCurrentTime();
	double gis_duration   = (now - gis_info.header.time_stamp) / 1000.0;
	double scan_duration  = (now - scan_info.header.time_stamp) / 1000.0;

	if(gis_duration > 3.0)
		// ROS_WARN("No Gis info received!  %f", gis_duration);
		std::cout << "\033[0;31mNo Gis info received! " << gis_duration << " \033[0m\n";
	if(scan_duration > 3.0)
		// ROS_WARN("No Lidar info received!   %f", scan_duration);
		std::cout << "\033[0;31mNo Lidar info received! " << scan_duration << " \033[0m\n";
	if(gis_status_ == 2 || gis_status_ == 3 || gis_status_ == 6) {
		if((now - track_target.header.time_stamp) / 1000.0 > 3.0)
			// ROS_WARN("No Track_target info received!");
			std::cout << "\033[0;31mNo Track_target info received!\033[0m\n";
	}
}


void planModule::transferPlatInfo() {
	vehicle_speed = plat_info.trans_vel / 3.6;
	speed_smooth = ave_plat_speed();
	std::cout << "speed_smooth is " << speed_smooth << "\033[0m\n";
	std::cout << "\033[0;31m" << plat_info.trans_vel << " km/h\033[0m\n";
}	

void planModule::transferInsInfo() {
	// speed_from_ins = (double)sqrt(ins_info.velocity_x * ins_info.velocity_x + 
	// ins_info.velocity_y * ins_info.velocity_y  + ins_info.velocity_z * ins_info.velocity_z);
	speed_from_ins = ins_info.velocity_all;
	//if( ins_info.longitude ==0 || ins_info.latitude ==0 )
		//std::abort();
}


/**
 * @brief 车辆跟随的增量式PID控制算法
*/
//PID初始化
void planModule::PID_Arg_Init(PID *sptr)
{
	sptr->L_err = 0.0;            //偏差
	sptr->LastError = 0.0;        //上次偏差值
	sptr->integral = 0.0;        //积分项
	sptr->inte_limit = 0.0;      //积分限幅

	sptr->P = kp;                //比例常数
	sptr->I = ki;                //积分常数
	sptr->D = kd;                //微分常数
	sptr->L_tar = 7.0;			  //目标值
}

//PID控制函数
double planModule::PID_Contrl(PID *sptr, double L_cur)
{
	double acc_pid;
	sptr->L_err = sptr->L_tar - L_cur;	//当前误差  设定的目标值和实际值的偏差
	if(sptr->L_err < 0){
		sptr->P = -0.3;
	}else{
		sptr->P = -0.7;
	}
	sptr->integral +=  sptr->L_err;
	sptr->integral = min(sptr->integral, sptr->inte_limit);
	acc_pid = sptr->P * sptr->L_err				//增量计算
			  + sptr->I * sptr->integral
			  + sptr->D * (sptr->L_err - sptr->LastError);
	/*存储误差  用于下次计算*/
	sptr->LastError = sptr->L_err;
	return acc_pid;							//返回速度
}

/**
 * @brief 车辆跟随的抗积分饱和PID算法
*/
void planModule::PID_Anti_inte_Arg_Init(PID_Anti_inte* sptr) {
	sptr->P = 0.0;
	sptr->I = 0.0;
	sptr->D = 0.0;
	sptr->L_err = 0.0;
	sptr->LastError = 0.0;
	sptr->integral = 0.0;
	sptr->umax = 35000;      //最大速度
	sptr->umin = 0;
	sptr->L_tar = 7.0;
}

/**
 * @brief: 车辆跟随的抗积分饱和PID算法
 * @description: 
 * @param {double} L_cur
 * @param {double} V_cur
 * @return {*}
 */
double planModule::PID_Contrl_Anti_inte(PID_Anti_inte* sptr, double L_cur, double V_cur) {
	int index = 0;
	double V_pid;
	sptr->L_err = sptr->L_tar - L_cur;
	if(V_cur > sptr->umax) {
		if(abs(sptr->L_err) > 5.0) {
			index = 0;
		}
		else {
			index = 1;
			if(sptr->L_err < 0) {
				sptr->integral += sptr->L_err;
			}
		}
	}
	else if(V_cur < sptr->umin) {
		if(abs(sptr->L_err) > 5.0) {
			index = 0;
		}
		else {
			index = 1;
			if(sptr->L_err > 0) {
				sptr->integral += sptr->L_err;
			}
		}
	}
	else {
		if(abs(sptr->L_err) > 5.0) {
			index = 0;
		}
		else {
			index = 1;
			sptr->integral += sptr->L_err;
		}
	}
	V_pid = sptr->P*sptr->L_err + index*sptr->I*sptr->integral + sptr->D*(sptr->L_err - sptr->LastError);
	sptr->LastError = sptr->L_err;
	return V_pid;
}

/**
 * @brief: 设置跟踪距离
 * @description: 
 * @param {double} v_now
 * @return {*}
 */
float planModule::set_track_dis(double v_now) {
	float target_dis;
	int index = 0;
	if(v_now < 0)
		v_now = 0;
	else if(v_now >= V_table[0] && v_now <= V_table[5]) {
		for (; index < 5; index++) {
			if(v_now >= V_table[index] && v_now <= V_table[index+1])
				break;
		}
	}
	else {
		target_dis = 10.0 * (v_now-V_table[5]) + L_table[5];
		return target_dis;
	}
	target_dis = TwoPointLine(V_table[index], L_table[index], V_table[index+1], L_table[index+1], v_now);
	return target_dis;
}

/**
 * @brief: 两点连线
 * @description: 
 * @param {float} x1
 * @param {float} y1
 * @param {float} x2
 * @param {float} y2
 * @param {float} x
 * @return {*}
 */
float planModule::TwoPointLine(float x1, float y1, float x2, float y2, float x) {
	float y = (y2 - y1) / (x2 - x1) * (x - x1) + y1;
	return y;
}

/**
 * @brief: 底盘车速举均值滤波
 * @description: 
 * @param {*}
 * @return {*}
 */
float planModule::ave_plat_speed() {
	int index = 0;
	int num=sizeof(speed_plat) /sizeof(speed_plat[0]);
	float speed_sum = 0.0;
	for (; index < num - 1; index++) {
		speed_plat[index] = speed_plat[index+1];
		speed_sum += speed_plat[index];
	}
	speed_plat[index] = vehicle_speed;
	speed_sum += speed_plat[index];
	return speed_sum/num;
}

/**
 * @brief: 判断急停情况
 * @description: 
 * @param {float} V_now
 * @param {double} L_cur
 * @param {double} delta_v_
 * @return {bool}
 */
bool planModule::check_stop(float V_now, double L_cur, double delta_v_){
	double check = 0.0;
	double collision_time = 0.0;
	if(abs(delta_v_) <= 0.5)
		delta_v_ = 0.5;
	collision_time = L_cur/abs(delta_v_);
	if(collision_time <= 2.0 && V_now > 4.0 && delta_v_ < 0)
		return true;
	return false;
}

/// 返回当前ms值
long long int planModule::getCurrentTime()
{
   struct timeval tv;
   gettimeofday(&tv,NULL);
   return tv.tv_sec * 1000 + tv.tv_usec / 1000;
}



planModule::~planModule()
{
}

//线程0:持续接受dnet信息
void planModule::task0_loop()
{

	is_stopped[0] = false;
	while (!is_stopping[0])
	{
		receive_local_data();//接收信息
	}	
	is_stopped[0] = true;
}

void planModule::task1_loop()
{
	is_stopped[1] = false;
	while (!is_stopping[1])
	{
		HeartBeat();
		dnet_msleep(100);
	}
	is_stopped[1] = true;
}

// void  planModule::ReadTransMatrix(){
// 	string trans_path= "/home/kylin/program/bit_dnet/trans.txt";
// 	ifstream intrans(trans_path.c_str());
// 	Trans_ = cv::Mat_<double>(3,3);
// 	for(int i = 0;i<3;i++){
// 		for(int j = 0;j<3;j++){
// 			string data;            
// 			intrans>>data;
// 			Trans_.at<double>(i,j) = atof(data.c_str());
// 		}
// 	}
// 	cout<<"############################# trans "<<Trans_<<endl;
// 	intrans.close();
// }



void planModule::receive_local_data(){
	cngicuvc::messages::Header header;
    int recv_size = sub_localdata.recv_pack(&header, sizeof(header), msgInfo);
	std::cout << "receive local data size: " << recv_size << std::endl;
    if(recv_size <= 0)
        return ;
    // std::cout<<header.message_type<<std::endl;
    switch(header.message_type){
        case cngicuvc::messages::MessageType::LOCATOR_DATA:
            std::memcpy(&ins_info.wc_x, msgInfo.data(), msgInfo.size());
			transferInsInfo();
            break;
        case cngicuvc::messages::MessageType::GISInfoType:
            std::memcpy(&gis_info.status, msgInfo.data(), msgInfo.size());
//          std::cout<<"TRan"<<std::endl;
			transferGIS();
            break;
         case cngicuvc::messages::MessageType::ScanInfoType:
            std::memcpy(&scan_info.ScanInfoX, msgInfo.data(), msgInfo.size());
			scan_info.header.time_stamp = header.time_stamp;
		 	transferScanInfo();
            break;
        case cngicuvc::messages::MessageType::PERSON_TRACKING:
            std::memcpy(&track_target.position_x, msgInfo.data(), msgInfo.size());
			track_target.header.time_stamp = header.time_stamp;
			transferTrackTarget();
            break;
        case cngicuvc::messages::MessageType::PLATFORM_STEERING_COMMAND:
            std::memcpy(&plat_info.trans_vel, msgInfo.data(), msgInfo.size());
			plat_info.header.time_stamp = header.time_stamp;
			transferPlatInfo();
            break;
		// case cngicuvc::messages::MessageType::RoadEdgeResultType:{
		// 	memcpy(&roadedge_result.road_num, (u_char *)msgInfo.data(), sizeof(int));
		// 	cout<<"************************* "<<roadedge_result.road_num<<endl;
		// 	roadedge_result.road_param.clear();

		// 	roadedge_result.road_param.resize(roadedge_result.road_num);
		// 	int offset = sizeof(int);
		// 	int num_size = roadedge_result.road_num * sizeof(int);

		// 	int datasize = 0;

		// 	for(int i=0; i<roadedge_result.road_num; ++i){

		// 		cout<<"******************** "<< i <<"******************* "<<endl;
		// 		memcpy(&roadedge_result.road_param[i].confidence, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].confidence<<endl;

		// 		memcpy(&roadedge_result.road_param[i].vanish_point_x, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].vanish_point_x<<endl;

		// 		memcpy(&roadedge_result.road_param[i].vanish_point_y, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].vanish_point_y<<endl;

		// 		memcpy(&roadedge_result.road_param[i].left_theta, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].left_theta<<endl;

		// 		memcpy(&roadedge_result.road_param[i].right_theta, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].right_theta<<endl;

		// 		memcpy(&roadedge_result.road_param[i].coefficient_num, (u_char *)msgInfo.data() + offset, sizeof(int));
		// 		offset += sizeof(int);
		// 		cout<<roadedge_result.road_param[i].coefficient_num<<endl;

		// 		memcpy(&roadedge_result.road_param[i].left_point_num, (u_char *)msgInfo.data() + offset, sizeof(int));
		// 		offset += sizeof(int);
		// 		cout<<roadedge_result.road_param[i].left_point_num<<endl;

		// 		memcpy(&roadedge_result.road_param[i].right_point_num, (u_char *)msgInfo.data() + offset, sizeof(int));
		// 		offset += sizeof(int);
		// 		cout<<roadedge_result.road_param[i].right_point_num<<endl;

		// 		memcpy(&roadedge_result.road_param[i].left_max_x, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].left_max_x<<endl;

		// 		memcpy(&roadedge_result.road_param[i].left_max_y, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].left_max_y<<endl;

		// 		memcpy(&roadedge_result.road_param[i].right_max_x, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].right_max_x<<endl;

		// 		memcpy(&roadedge_result.road_param[i].right_max_y, (u_char *)msgInfo.data() + offset, sizeof(float));
		// 		offset += sizeof(float);
		// 		cout<<roadedge_result.road_param[i].right_max_y<<endl;

		// 		roadedge_result.road_param[i].left_coefficient.resize(roadedge_result.road_param[i].coefficient_num);
		// 		memcpy(&roadedge_result.road_param[i].left_coefficient.front(), (u_char *)msgInfo.data() + offset, roadedge_result.road_param[i].coefficient_num * sizeof(float));
		// 		offset += roadedge_result.road_param[i].coefficient_num * sizeof(float);
		// 		for(int k=0; k<roadedge_result.road_param[i].coefficient_num; ++k){
		// 			cout<<roadedge_result.road_param[i].left_coefficient[k]<<" ";
		// 		}
		// 		cout<<endl;

		// 		roadedge_result.road_param[i].right_coefficient.resize(roadedge_result.road_param[i].coefficient_num);
		// 		memcpy(&roadedge_result.road_param[i].right_coefficient.front(), (u_char *)msgInfo.data() + offset,roadedge_result.road_param[i].coefficient_num * sizeof(float));
		// 		offset += roadedge_result.road_param[i].coefficient_num * sizeof(float);
		// 		for(int k=0; k<roadedge_result.road_param[i].coefficient_num; ++k){
		// 			cout<<roadedge_result.road_param[i].right_coefficient[k]<<" ";
		// 		}
		// 		cout<<endl;

	
		// 		roadedge_result.road_param[i].left_points.resize(roadedge_result.road_param[i].left_point_num);
		// 		for(int k=0; k<roadedge_result.road_param[i].left_point_num; ++k){
		// 			roadedge_result.road_param[i].left_points[k].resize(2);
		// 			memcpy( &roadedge_result.road_param[i].left_points[k].front(), (u_char *)msgInfo.data() + offset, roadedge_result.road_param[i].left_points[k].size()* sizeof(float));
		// 			offset += roadedge_result.road_param[i].left_points[k].size()  * sizeof(float);
		// 		}

		// 		roadedge_result.road_param[i].right_points.resize(roadedge_result.road_param[i].left_point_num);
		// 		for(int k=0; k<roadedge_result.road_param[i].right_points.size(); ++k){
		// 			roadedge_result.road_param[i].right_points[k].resize(2);
		// 			memcpy( &roadedge_result.road_param[i].right_points[k].front(), (u_char *)msgInfo.data() + offset, roadedge_result.road_param[i].right_points[k].size()* sizeof(float));
		// 			offset += roadedge_result.road_param[i].right_points[k].size()  * sizeof(float);
		// 		}

		// 		for(int k=0; k<roadedge_result.road_param[i].left_point_num; ++k){
		// 			cout<<roadedge_result.road_param[i].left_points[k][0]<<" "<<roadedge_result.road_param[i].left_points[k][1]<<" # ";
		// 		}
		// 	}
        //     break;
		// }
        default:
            cout <<"\033[0;31mError receiving type\033[0m\n";
    }
}
