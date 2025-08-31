/**
 * \brief A module that generates the control from  locator data, velocity profile and local path,
 * \and publish it in PlatformSteeringCommand message.
 * \author ZBSu
 * Histrory:
 * data	    Author  	Version     Description
 * 5.10     Yanyx       V1.01       1.修改了message_type, 从mReceiveBuf[2]获取1个字节。修改判断switch(message_type)，
 *                                  case 0x01:为心跳，case 0x02为路径规划
 *     		                        2.修改mAutoMode
 * 5.15		Liubin  				1.在主线程中增加了往监控模块发送心跳程序
 * 									2.增加 MONITOR_SEND_TO_HMI 消息类型 接收监控模块发送的各个模块状态信息
 * 8.21	    liub					增加给上装载荷发送本地时间及测试其他值0x5A
 *
 * 10.8     lh                      1.加入分帧序号的判断，确定收到的点与发送的点数目一致，否则重新收，清空容器。
 *									2.更改经纬度精度到小数点后第七位
 * 11.1     liub					检查并修改与上装通信数据，未详细调试

	11.5     lh                      1.加入降级标记

	3.3      lh                      1.更改心跳帧内模式
									2.姿态帧中加入人员跟随模式反馈给ocu的状态
									3.任务帧中添加内容，标记及扩展位，保留位等等
	4.7		    lb						1.Situation Enhancement 态势增强
	4.10-4.15   lh                      1.加入态势帧（关闭，开启）
									2.更改人员初始化任务帧
									3.增加录点记录任务帧
									4.任务帧模式改变，每次接到任务必须回复任务回复，根据任务号对比，OCU若没有收到回复帧，则会一直发送上一帧，则一直回复，直到确保不丢帧
									5.更改优先级，从platfrom接收底盘的优先级信息，发送至HMI，HMI依据这个信息判断接收运载操控车还是OCU信息

**/
#include "HMI_module.h"
#include <common/globalvariables.h>
#include <common++/global_logger.h>

#include <iomanip>

int useTestData = 0;

using namespace std;
using namespace cngicuvc::common;

namespace cngicuvc
{
// CRC算法
uint32_t UCCMPCalcChecksum(uint8_t *buffer, uint32_t len);



void HMIModule::task0_loop()
{
	is_stopped[0] = false;
	// timer0.start();
	while (!is_stopping[0])
	{
		task0_recv_mission(); //接收任务
		dnet_msleep(20);
	}
	fclose(mFilePtr);
	fclose(mModFilePtr);
	is_stopped[0] = true;
}

void HMIModule::task1_loop()
{
	is_stopped[1] = false;
	while (!is_stopping[1])
	{
		task1_collect_state(); //接收状态
	}
	is_stopped[1] = true;
}

void HMIModule::task2_loop()
{
	mtimer.start();
	is_stopped[2] = false;
	// timer0.start();
	while (!is_stopping[2])
	{
		task2_Recv_PersonTracking(); //人员跟踪
		send_heartBeatData();		 // axy
		int endtime = mtimer.elapse_ms();
		u_int need_delay_ms = 100 - endtime;
		// std::cout << "need sleep ================== : " << need_delay_ms << std::endl;
		dnet_msleep(need_delay_ms);
		mtimer.reset();
	}
	is_stopped[2] = true;
}

void HMIModule::task3_loop()
{
	is_stopped[3] = false;
	// timer0.start();
	while (!is_stopping[3])
	{
		task3_send_weaponload(); //武器载荷
		dnet_msleep(500);
	}
	is_stopped[3] = true;
}

void HMIModule::task4_loop() //态势增强
{
	int DalayTime = 0;
	is_stopped[4] = false;
	mtimer2.start();
	while (!is_stopping[4])
	{
		task4_send_Situation();
		HMItoOCU_mileageFeedbackInfo();
		int endtime = mtimer2.elapse_ms();
		u_int need_delay_ms = 100 - endtime;
		dnet_msleep(need_delay_ms);
		mtimer2.reset();
	}
	is_stopped[4] = true;
}

void HMIModule::RecvAndReply_heartbeatframe()
{

	u_char check_sum = 0;
	///mReceivedTime = getDoubleTime();
	mStartBeat = true;
	short int autotype_temp = 0;

	HeartBeatResponseFrame frame;

	// if(mOCUmark == PROTABLE_OCU)
	// mOCU1ReceivedTime = getDoubleTime();

	unsigned short nbytes = 0;
	memcpy(&nbytes, &mReceiveBuf[4], 2); //接收的字节数
	if (nbytes != num_rece_byte){
		g_Logger.LogEvent(4, "HMI_module.cpp", "received AUTO message length is error.");
		// cout<<"nbytes "<<nbytes<<" "<<num_rece_byte<<"\n";
		return;
	}

	check_sum = 0;
	//std::cout << "nbyte=" << nbytes << std::endl;
	for (int i = 0; i < nbytes - 1; i++)
	{
		check_sum += mReceiveBuf[i];
	}
	check_sum = check_sum & 0xff;

	if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
	{
		g_Logger.LogEvent(4, "HMI_module.cpp", "HeartFrame check sum is wrong.");
		printf("HeartFrame check sum is wrong.\n");
		return;
	}

	// 0 不使能 1 使能
	unsigned char mission_valid = 0;
	memcpy(&mission_valid, &mReceiveBuf[6], 1);
	mission_valid_g_ = mission_valid;
	// cout<<(int)mission_valid<<endl;
	if (!mission_valid)
		return;

	// 0 自主待机 1 路径跟踪 2 自主返航 3 跟随引导人员 4 跟随引导车辆
	unsigned char navigation_mode = 0;
	memcpy(&navigation_mode, &mReceiveBuf[7], 1);
	nav_mode_g_ = navigation_mode;
	memcpy(&mMissionCount, &mReceiveBuf[8], 2);

	// 0 不暂停 1 暂停
	unsigned char navigation_stop_flag = 0;
	memcpy(&navigation_stop_flag, &mReceiveBuf[10], 1);
	navigation_stop_state = navigation_stop_flag;

	// 0-250
	unsigned char speed_limit = 0;
	memcpy(&speed_limit, &mReceiveBuf[11], 1);

	// 0-100
	unsigned char low_speed_value = 0;
	memcpy(&low_speed_value, &mReceiveBuf[12], 1);

	// 0 1 降级使用
	unsigned char downgrade_flag = 0;
	memcpy(&downgrade_flag, &mReceiveBuf[13], 1);

	// 0 正常模式 1 跑圈
	unsigned char nav_setting = 0;
	memcpy(&nav_setting, &mReceiveBuf[14], 1);

	// 0 停止记录 1 记录 2 清除所有路点
	unsigned char record_path = 0;
	memcpy(&record_path, &mReceiveBuf[15], 1);

	//跟随人员是否倒车 0 不倒 1 允许倒车
	unsigned char back_flag = 0;
	memcpy(&back_flag, &mReceiveBuf[16], 1);

	//起点出发
	unsigned char start_id_flag = 0;
	memcpy(&start_id_flag, &mReceiveBuf[17], 1);

	//目标x
	int select_x = -1;
	memcpy(&select_x, &mReceiveBuf[18], 4);
	
	//目标y
	int select_y = -1;
	memcpy(&select_y, &mReceiveBuf[22], 4);
	
	int select_count = 0;
	memcpy(&select_count, &mReceiveBuf[26], 1);
	
	if (select_count != select_count_g){
		std::cout << "选择目标点x: "<<select_x<<std::endl;
		std::cout << "选择目标点y: "<<select_y<<std::endl;
	}
	// cout<<"select_count "<<select_count<<"\n";

	time_t t;
	struct tm *lt;
	time(&t);
	lt = localtime(&t);

	unsigned char now_mode_sum = 0xff;
	// 0 nav_mod 1 downgrad 2 nav setting 3 record 4 back
	// if(pre_navmode != navigation_mode){
	// 	now_mode_sum ^= (1<<0);
	// }

	//cout<<(int)navigation_mode<<endl;
	if(!downgrade_flag){
		now_mode_sum &= ~(1<<1);
	}

	if(!nav_setting){
		now_mode_sum &= ~(1<<2);
	}

	if(!record_path){
		now_mode_sum &= ~(1<<3);
	}
	
	if(!back_flag){
		now_mode_sum &= ~(1<<4);
	}

	if(!start_id_flag){
		now_mode_sum &= ~(1<<5);
	}

	// cout << (int)mission_valid << " " << (int)navigation_mode << " " 
	// << (int)navigation_stop_flag << " " << (int)speed_limit << " " 
	// << (int)low_speed_value << " " << (int)downgrade_flag << " " 
	// << (int)nav_setting << " " << (int)record_path << " " << (int)back_flag << endl;

	// cout<<mode_sum<<" "<<now_mode_sum<<endl;

	if(mode_sum != now_mode_sum || pre_navmode != navigation_mode){
		mode_sum = now_mode_sum;
		pre_navmode = navigation_mode;
		switch (navigation_mode)
		{
		case 0:
			/* code */
			printf("自主待机\n");
			break;
		case 1:
			if (!nav_setting)
			{
				if (!downgrade_flag)
					std::cout << "路径跟随普通模式\n"<< std::endl;
				else
					std::cout << "路径跟随行驶普通模式降级\n"<< std::endl;

				if (start_id_flag)
					std::cout << "路径跟随普通模式从起点出发\n"<< std::endl;
				else
					std::cout << "路径跟随行驶普通模式不从起点出发\n"<< std::endl;
			}
			else
			{
				if (!downgrade_flag)
					std::cout << "路径跟随行驶绕圈模式\n"<< std::endl;
				else
					std::cout << "路径跟随行驶绕圈模式降级\n"<< std::endl;

				if (start_id_flag)
					std::cout << "路径跟随行驶绕圈模式从起点出发\n"<< std::endl;
				else
					std::cout << "路径跟随行驶绕圈模式不从起点出发\n"<< std::endl;
			}
			break;
		case 2:
			if (!nav_setting)
			{
				if (!downgrade_flag)
					std::cout << "一键返航普通模式\n"<< std::endl;
				else
					std::cout << "一键返航行驶普通模式降级\n"<< std::endl;

				if (start_id_flag)
					std::cout << "一键返航行驶普通模式从起点出发\n"<< std::endl;
				else
					std::cout << "一键返航行驶普通模式不从起点出发\n"<< std::endl;
			}
			else
			{
				if (!downgrade_flag)
					std::cout << "一键返航行驶绕圈模式\n"<< std::endl;
				else
					std::cout << "一键返航行驶绕圈模式降级\n"<< std::endl;

				if (start_id_flag)
					std::cout << "一键返航行驶绕圈模式从起点出发\n"<< std::endl;
				else
					std::cout << "一键返航行驶绕圈模式不从起点出发\n"<< std::endl;
			}
			break;
		case 3:
			if (!downgrade_flag)
			{
				if (!back_flag)
					std::cout << "人员低速跟随\n" << std::endl;
				else
					std::cout << "人员低速跟随（倒车）\n"<< std::endl;
			}
			else
			{
				if (!back_flag)
					std::cout << "人员低速跟随降级\n"<< std::endl;
				else
					std::cout << "人员低速跟随降级（倒车）\n"<< std::endl;
			}
			frame.type = 0x03;
			break;
		case 4:
			if (!downgrade_flag)
				std::cout << "车辆目标跟随\n"<< std::endl;
			else
				std::cout << "车辆目标跟随降级\n"<< std::endl;
			break;
		default:
			break;
		}

		switch (record_path){
			case 0:
				if (record_path_flag)
					std::cout << "录点记录停止\n"<< std::endl;
				break;
			case 1:
				std::cout << "录点记录开始\n"<< std::endl;
				break;
			case 2:
				std::cout << "录点记录清除\n"<< std::endl;
				break;
			default:
				break;
		}

		if (!navigation_stop_flag){
			if (nav_stop_flag)
				std::cout << "恢复自动驾驶功能\n"<< std::endl;
		}
		else{
			std::cout << "停止自动驾驶功能\n"<< std::endl;
		}
	}


	switch (navigation_mode)
	{
	case 0:
		/* code */
		autotype_temp = 0x0001;
		frame.type = 0x00;
		break;
	case 1:
		if (!nav_setting)
		{
			if (!downgrade_flag)
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_NORMAL;
				fprintf(mModFilePtr, "%s ", "路径跟随行驶普通模式");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				frame.type = 0x01;
			}
			else
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_DOWNGRADE;
				fprintf(mModFilePtr, "%s ", "路径跟随行驶普通模式降级");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				frame.type = 0x11;
			}

			if (start_id_flag)
			{
				if (!downgrade_flag)
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_NORMAL;
					fprintf(mModFilePtr, "%s ", "路径跟随行驶普通模式从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x01;
				}
				else
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_DOWNGRADE;
					fprintf(mModFilePtr, "%s ", "路径跟随行驶普通模式降级从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x11;
				}
			}
			else
			{
				if (!downgrade_flag)
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_NORMAL;
					fprintf(mModFilePtr, "%s ", "路径跟随行驶普通模式不从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x01;
				}
				else
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_DOWNGRADE;
					fprintf(mModFilePtr, "%s ", "路径跟随行驶普通模式降级不从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x11;
				}
			}

		}
		else
		{
			if (!downgrade_flag)
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_CIRCLE;
				fprintf(mModFilePtr, "%s ", "路径跟随行驶绕圈模式");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				frame.type = 0x01;
			}
			else
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_DOWNGRADE_CIRCLE;
				fprintf(mModFilePtr, "%s ", "路径跟随行驶绕圈模式降级");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				frame.type = 0x11;
			}

			if (start_id_flag)
			{
				if (!downgrade_flag)
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_CIRCLE;
					fprintf(mModFilePtr, "%s ", "路径跟随行驶绕圈模式从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x01;
				}
				else
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_DOWNGRADE_CIRCLE;
					fprintf(mModFilePtr, "%s ", "路径跟随行驶绕圈模式降级从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x11;
				}
			}
			else
			{
				if (!downgrade_flag)
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_CIRCLE;
					fprintf(mModFilePtr, "%s ", "路径跟随行驶绕圈模式不从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x01;
				}
				else
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_TRACKING_DOWNGRADE_CIRCLE;
					fprintf(mModFilePtr, "%s ", "路径跟随行驶绕圈模式降级不从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x11;
				}
			}

		}
		break;
	case 2:
		if (!nav_setting)
		{
			if (!downgrade_flag)
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_NOMAL;
				fprintf(mModFilePtr, "%s ", "一键返航行驶普通模式");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				frame.type = 0x02;
			}
			else
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_DOWNGRADE;
				fprintf(mModFilePtr, "%s ", "一键返航行驶普通模式降级");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				frame.type = 0x12;
			}

			if (start_id_flag)
			{
				if (!downgrade_flag)
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_NOMAL;
					fprintf(mModFilePtr, "%s ", "一键返航行驶普通模式从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x02;
				}
				else
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_DOWNGRADE;
					fprintf(mModFilePtr, "%s ", "一键返航行驶普通模式降级从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x12;
				}
			}
			else
			{
				if (!downgrade_flag)
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_NOMAL;
					fprintf(mModFilePtr, "%s ", "一键返航行驶普通模式不从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x02;
				}
				else
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_DOWNGRADE;
					fprintf(mModFilePtr, "%s ", "一键返航行驶普通模式降级不从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x12;
				}
			}

		}
		else
		{
			if (!downgrade_flag)
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_CIRCLE;
				fprintf(mModFilePtr, "%s ", "一键返航行驶绕圈模式");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				frame.type = 0x02;
			}
			else
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_DOWNGRADE_CIRCLE;
				fprintf(mModFilePtr, "%s ", "一键返航行驶绕圈模式降级");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				frame.type = 0x12;
			}

			if (start_id_flag)
			{
				if (!downgrade_flag)
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_CIRCLE;
					fprintf(mModFilePtr, "%s ", "一键返航行驶绕圈模式从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x02;
				}
				else
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_DOWNGRADE_CIRCLE;
					fprintf(mModFilePtr, "%s ", "一键返航行驶绕圈模式降级从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x12;
				}
			}
			else
			{
				if (!downgrade_flag)
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_CIRCLE;
					fprintf(mModFilePtr, "%s ", "一键返航行驶绕圈模式不从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x02;
				}
				else
				{
					autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::ONE_RETURN_DOWNGRADE_CIRCLE;
					fprintf(mModFilePtr, "%s ", "一键返航行驶绕圈模式降级不从起点出发");
					fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
					frame.type = 0x12;
				}
			}

		}
		break;
	case 3:
		if (!downgrade_flag)
		{
			if (!back_flag)
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PERSON_FOLLOWING_NORMAL;
				fprintf(mModFilePtr, "%s ", "人员低速跟随");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
			}
			else
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PERSON_FOLLOWING_NORMAL_BACK;
				fprintf(mModFilePtr, "%s ", "人员低速跟随（倒车）");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
			}
		}
		else
		{
			if (!back_flag)
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PERSON_FOLLOWING_DOWNGRADE;
				fprintf(mModFilePtr, "%s ", "人员低速跟随降级");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
			}
			else
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PERSON_FOLLOWING_DOWNGRADE_BACK;
				fprintf(mModFilePtr, "%s ", "人员低速跟随降级（倒车）");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
			}
		}
		frame.type = 0x03;
		break;
	case 4:
		if (!downgrade_flag)
		{
			autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::VEHICLE_FOLLOWING_NORMAL;
			fprintf(mModFilePtr, "%s ", "车辆目标跟随");
			fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
		}
		else
		{
			autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::VEHICLE_FOLLOWING_DOWNGRADE;
			fprintf(mModFilePtr, "%s ", "车辆目标跟随降级");
			fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
		}
		frame.type = 0x04;
		break;
	default:
		break;
	}

	switch (record_path)
	{
		case 0:
			if (record_path_flag)
			{
				autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_RECORD_STOP;
				fprintf(mModFilePtr, "%s ", "录点记录停止");
				fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
				record_path_flag = false;
			}
			break;
		case 1:
			autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_RECORD_START;
			fprintf(mModFilePtr, "%s ", "录点记录开始");
			fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
			record_path_flag = true;
			break;
		case 2:
			autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::PATH_RECORD_CLEAR;
			fprintf(mModFilePtr, "%s ", "录点记录清除");
			fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
			break;
		default:
			break;
	}

	if (!navigation_stop_flag)
	{
		if (nav_stop_flag)
		{
			autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::RESUME_AUTOPILOT;
			fprintf(mModFilePtr, "%s ", "恢复自动驾驶功能");
			fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
			nav_stop_flag = false;
		}
	}
	else
	{
		autotype_temp = cngicuvc::messages::NetStatusAndNavigateMode::STOP_AUTOPILOT;
		fprintf(mModFilePtr, "%s ", "停止自动驾驶功能");
		fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
		nav_stop_flag = true;
	}

	// mderatedflag = (message_type &  0x10) >> 4; //降级标记 负责确定是否使用避障功能
	// mcoopflag = (message_type &  0x20) >> 5;  //绕圈标记，用于确定是否绕圈
	// message_type &= 0xf;
	// printf("mderatedflag = %x\n",mderatedflag);
	int size_id, size_point, size_header, num_send;
	// dnet_msg_t snd_msg;
	mSnd_msg0.clear();

	//    time_t t;
	//    struct tm *lt;
	//    time (&t);
	//    lt = localtime (&t);

	// fprintf(mModFilePtr, "\n");
	fflush(mModFilePtr);
	locker3.lock();
	mAutoMode = autotype_temp;
	speed_limit_g = speed_limit;
	start_id_flag_g = start_id_flag;
	select_x_g = select_x;
	select_y_g = select_y;
	select_count_g = select_count;	

	locker3.unlock();
	// std::cout << "mAutoMode=" <<mAutoMode<<std::endl;

	/*
	uint16_t head;
	uint16_t type;
	uint16_t length;
	uint16_t beat_count;
	uint8_t check_sum;
	*/
	frame.head = 0xcc33;   // 2
	frame.reserve = 0x00;  //预留
	frame.length = 0x0011; // 2
	mHeartBeatNumToOCU++;
	mHeartBeatNumToOCU = mHeartBeatNumToOCU & 0xffff; // 2
	frame.beat_count = (uint16_t)mHeartBeatNumToOCU;

	memset(&mSendBuf, 0, sizeof(mSendBuf));
	memcpy(&mSendBuf, &frame, 8);

	mCurrentTime = getDoubleTime() * 1000;
	memcpy(&mSendBuf[8], &mCurrentTime, sizeof(mCurrentTime));

	check_sum = 0;
	for (int i = 0; i < 16; i++){
		check_sum += mSendBuf[i];
	}
	check_sum = check_sum & 0xff;
	frame.check_sum = check_sum;
	mSendBuf[16] = check_sum;

	if ((num_send_byte = sendto(mServerFd, mSendBuf, 17, 0, (struct sockaddr *)&mClientSocketAddr_temp, mSinSize)) == -1){
		g_Logger.LogEvent(4, "HMI_module.cpp", "send robot heart beat message failed.");
		return;
	}
	else
		g_Logger.LogEvent(3, "HMI_module.cpp", "publish a piece of heart beat responding msg.");

	if (mOCUtogetherFlag == 1){
		if ((num_send_byte = sendto(mServerFd, mSendBuf, 17, 0, (struct sockaddr *)&mRemotelyOCUSockAddr, mSinSize)) == -1){
			g_Logger.LogEvent(4, "HMI_module.cpp", "send robot heart beat message to remoteOCU failed.");
		}
	}
}

void HMIModule::Reply_missionFrame(int &mServerFd, struct sockaddr_in &mClientSocketAddr_temp, unsigned char *mSendBuf,
									socklen_t &mSinSize, short int &mAutoMode, short int &mMissionIndex, short &mRecvPathFlag, unsigned short &mSepMissionflag, unsigned short &mSepMissionID)
{
	MissionResponseFrame res_frame;
	int num_send_byte = 0;
	u_char check_sum = 0;
	res_frame.head = 0xdd33;
	res_frame.type = 0x0004;
	res_frame.length = 0x0013;
	res_frame.MissionType = mAutoMode;
	res_frame.mission_id = mMissionIndex;
	res_frame.recvMissionFlag = mRecvPathFlag;
	res_frame.SepMissionflag = mSepMissionflag;
	res_frame.SepMissionID = mSepMissionID;
	res_frame.status = 0x4f4b; //固定值
	memcpy(mSendBuf, &res_frame, 19);

	for (int i = 0; i < 18; i++)
	{
		check_sum += mSendBuf[i];
	}
	check_sum = check_sum & 0xff;
	res_frame.check_sum = check_sum;
	mSendBuf[18] = check_sum;

	for(int i=0; i<3; ++i){
		if ((num_send_byte = sendto(mServerFd, mSendBuf, 19, 0, (struct sockaddr *)&mClientSocketAddr_temp, mSinSize)) == -1) //!!!!!!!!mServerFd
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "send robot mission response message failed.");
			return;
		}
		else
			g_Logger.LogEvent(3, "HMI_module.cpp", "publish a piece of mission responding msg.");
		
		usleep(1000);
	}
	/*if ((num_send_byte = sendto(mServerFd, mSendBuf, 19, 0, (struct sockaddr *)&mRemotelyOCUSockAddr, mSinSize)) == -1)
	{
		g_Logger.LogEvent(4, "HMI_module.cpp", "send robot heart beat message to remoteOCU failed.");

	}*/
}

void HMIModule::RecvAndReply_missionframe()
{
	u_char check_sum = 0;
	unsigned short message_type = 0;
	unsigned char imuMode = 0;
	unsigned char flag = 0;

	unsigned char locatornum = 0;
	unsigned int longitude = 0;
	unsigned int latitude = 0;
	int altitude = 0;

	memcpy(&message_type, &mReceiveBuf[2], 2);
	if (message_type == 0x0003) //惯导对准指令
	{
		printf("惯导对准！！！\n");
		int INSFrameLength = 0;
		memcpy(&INSFrameLength, &mReceiveBuf[4], 2);
		check_sum = 0;
		for (int i = 0; i < INSFrameLength - 1; i++)
		{
			check_sum += mReceiveBuf[i];
		}
		check_sum = check_sum & 0xff; // deal with overflow

		printf("imu:INSFrameLength=%d check_sum=%d %d\n", (int)INSFrameLength, (int)check_sum, (int)mReceiveBuf[INSFrameLength - 1]);
		if (mReceiveBuf[INSFrameLength - 1] != check_sum) // frame check
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "INSalignmentheader check sum is wrong.");
			printf("INSalignmentheader check sum is wrong.\n");
			return;
		}

		time_t t;
		struct tm *lt;
		time(&t);			//获取Unix时间戳。
		lt = localtime(&t); //转为时间结构。

		fprintf(mModFilePtr, "%s ", "惯导对准！！");
		fprintf(mModFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec); //输出结果

		memcpy(&imuMode, &mReceiveBuf[6], 1);
		// 0 停止 1 自检 2 寻北
		memcpy(&flag, &mReceiveBuf[7], 1);

		// 0 不装订 1 装订
		memcpy(&locatornum, &mReceiveBuf[8], 1);

		memcpy(&longitude, &mReceiveBuf[9], 4);
		memcpy(&latitude, &mReceiveBuf[13], 4);
		memcpy(&altitude, &mReceiveBuf[17], 4);

		ins_operation_msg.header.seq++;
		ins_operation_msg.header.message_type = cngicuvc::messages::MessageType::INSOPERATION;
		ins_operation_msg.operation_num = locatornum;
		ins_operation_msg.flag = flag;
		ins_operation_msg.navigation_mode = imuMode;

		//    unsigned int teastlongitude = mReceiveBuf[12];
		//    teastlongitude = teastlongitude<<8 + mReceiveBuf[11];
		//    teastlongitude = teastlongitude<<16 + mReceiveBuf[10];
		//    teastlongitude = teastlongitude<<24 + mReceiveBuf[9];
		//    cout<<setprecision(10)<<fixed<<"######################### test receive longitude "<<teastlongitude<<endl;
		longitude = longitude > 180000000 ? 180000000 : longitude;
		latitude = latitude > 90000000 ? 90000000 : latitude;
		altitude = altitude > 6000 ? 6000 : altitude;
		longitude = longitude < 0 ? 0 : longitude;
		latitude = latitude < 0 ? 0 : latitude;
		altitude = altitude < -600 ? -600 : altitude;

		printf("INs:imuMode=%d flag=%d locatornum=%d longitude=%d longitude%d latitude=%d \n", imuMode, flag, locatornum, longitude, latitude, altitude);
		ins_operation_msg.longitude = longitude;
		ins_operation_msg.latitude = latitude;
		ins_operation_msg.altitude = altitude;

		mMsgData3.re_data(&ins_operation_msg.operation_num, sizeof(ins_operation_msg) - sizeof(ins_operation_msg.header));
		mINSalignment.send_pack(&ins_operation_msg.header, sizeof(ins_operation_msg.header), &mMsgData3);
	}
	else if (message_type == 0x0002) //任务路径点
	{
		std::cout << "recv mission" << std::endl;
		receive_path_num++;

		unsigned short nbytes = 0;
		memcpy(&nbytes, &mReceiveBuf[4], 2);
		if (nbytes != num_rece_byte)
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "received AUTO message length is error.");
			printf("recv byte error\n");
			return;
		}
		check_sum = 0;
		for (int i = 0; i < nbytes - 1; i++)
		{
			check_sum += mReceiveBuf[i];
		}
		check_sum = check_sum & 0xff;			  // deal with overflow
		if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "MissionFrame check sum is wrong.");
			printf("MissionFrame check sum is wrong.\n");
			return;
		}

		int size_id, size_point, size_header, num_send;
		// dnet_msg_t snd_msg;
		mSnd_msg0.clear();
		memcpy(&mMissionIndex, &mReceiveBuf[6], 2);

		memcpy(&mMaxSpeed, &mReceiveBuf[8], 2);
		float fMaxSpeed = mMaxSpeed / 10.0;

		memcpy(&mPointNum, &mReceiveBuf[10], 2);
		// printf("############################################## %d \n", mPointNum);
		g_Logger.LogEvent(3, "HMI_module.cpp", "received global waypoint number = %d", mPointNum);

		memcpy(&mSepMissionflag, &mReceiveBuf[nbytes - 5], 2); // 1: 表示中间帧0：结束帧
		memcpy(&mreserver, &mReceiveBuf[nbytes - 11], 4);
		memcpy(&mSepMissionID, &mReceiveBuf[nbytes - 7], 2); //从0开始，每帧累加1。

		// if ((mSepMissionID == 1))
		// {
		// 	// mfirstFrame = true;
		// 	mMissionPath.navi_points.clear();
		// 	mSepMissionNumber = 1;
		// 	mTempPointnum = 0;
		// }

		if((mMissionIndex_last != mMissionIndex) && (mSepMissionID == 1)){
			mMissionPath.navi_points.clear();
			mSepMissionNumber = 1;
			mTempPointnum = 0;
			mMissionIndex_last = mMissionIndex;
			mfirstFrame = true;
		}

		// mMissionPath.navi_points.resize(point_num);
		fprintf(mFilePtr, "%f\n", getDoubleTime());

		if (mPointNum == 0)
		{
			memcpy(&mRecvPathFlag, &mReceiveBuf[20], 2); //接收录点标志位
		}
		else
		{
			memcpy(&mRecvPathFlag, &mReceiveBuf[nbytes - 3], 2);
		}

		//   printf("mMaxSpeed:%f mPointNum:%d mMissionIndex:%d mSepMissionflag:%d mreserver:%d mSepMissionID:%d mRecvPathFlag:%d\n"
		//           ,mMaxSpeed,mPointNum,mMissionIndex,mSepMissionflag,mreserver,mSepMissionID,mRecvPathFlag);

		//   cout<<mMaxSpeed<<" "<<mPointNum<<" "<<(int)mMissionIndex<<" "<<(int)mSepMissionflag<<" "<<
		//          (int)mreserver<<" "<<(int)mSepMissionID<<" "<<(int)mRecvPathFlag<<endl;

		if (mSepMissionNumber == mSepMissionID && mfirstFrame) //判断帧序号是否正确，不正确则不往vector中添加点
		{
			for (int i = 0; i < mPointNum; i++)
			{
				cngicuvc::messages::NaviPoint point;
				int latitude = 0;
				int longitude = 0;
				/*******add by lh******/
				int speedgoal = 0;
				char status1 = 0;
				char status2 = 0;
				char status3 = 0;
				int param1 = 0;
				int param2 = 0;
				/**********************/
				memcpy(&longitude, &mReceiveBuf[12 + i * 23], 4);
				memcpy(&latitude, &mReceiveBuf[12 + i * 23 + 4], 4);
				/**********add by lh******************/
				memcpy(&speedgoal, &mReceiveBuf[12 + i * 23 + 8], 4);
				memcpy(&status1, &mReceiveBuf[12 + i * 23 + 12], 1);
				memcpy(&status2, &mReceiveBuf[12 + i * 23 + 13], 1);
				memcpy(&status3, &mReceiveBuf[12 + i * 23 + 14], 1);
				memcpy(&param1, &mReceiveBuf[12 + i * 23 + 15], 4);
				memcpy(&param2, &mReceiveBuf[12 + i * 23 + 19], 4);

				point.position.speedgoal = speedgoal / 10.0;
				point.position.status1 = status1;
				point.position.status2 = status2;
				point.position.status3 = status3;
				point.position.param1 = param1;
				point.position.param2 = param2;
				/************************************/
				double lat = (double)latitude * 1e-7;
				double lon = (double)longitude * 1e-7;
				// if(i<1)
				printf("i=%d:longitude = %.7f   latitude = %.7f  \n", i, lon, lat);
				common::CoordPose<common::WCoord> wc = convertLatLonToXY(lat, lon, 0.0, 0.0);

				point.position.x = lat;
				point.position.y = lon;

				// mMissionPath.navi_points.insert(mMissionPath.navi_points.end(),point);
				mMissionPath.navi_points.push_back(point);
				fprintf(mFilePtr, "%d %f %f\n", i, (float)wc.x, (float)wc.y);
				fprintf(mFilePtr, "%d %.7f %.7f\n", i, point.position.y, point.position.x);
			}
			printf("mSepMissionID = %d\n", mSepMissionID);
			printf("push_back mPointNum = %d\n", mPointNum);
			printf("push_back size = %d\n", mMissionPath.navi_points.size());
		}

		// printf("mreserver: %x\n",mreserver);
		// printf("mSepMissionID : %d\n",mSepMissionID);
		if (mSepMissionflag == 1) //判断是否分帧，若是分帧，则继续
		{
			if (mSepMissionNumber != mSepMissionID) //判断帧序号是否正确，不正确返回，等待接收正确帧
			{
				unsigned short int  temp_idx  = mSepMissionNumber - 1;
				Reply_missionFrame(mServerFd, mClientSocketAddr_temp, mSendBuf,
									mSinSize, mAutoMode, mMissionIndex, mRecvPathFlag, mSepMissionflag, temp_idx);
				return;
			}

			mSepMissionNumber++;		//如果帧序号正确，则接收此帧数据，本地维护帧序号加一，与下一帧作比较
			mTempPointnum += mPointNum; //如果帧序号正确，则接收此帧数据，vector中的路点累加
			printf("push_back mTempPointnum = %d\n", mTempPointnum);

			Reply_missionFrame(mServerFd, mClientSocketAddr_temp, mSendBuf,
								mSinSize, mAutoMode, mMissionIndex, mRecvPathFlag, mSepMissionflag, mSepMissionID);
			return;
		}
		else if (mSepMissionflag == 0) //判断是否是不分帧或者是分帧最后一帧，若是，则继续
		{
			if (mSepMissionNumber != mSepMissionID) //判断帧序号是否正确，不正确返回，等待接收正确帧
			{
				unsigned short int  temp_idx  = mSepMissionNumber - 1;
				if(!mfirstFrame){
					Reply_missionFrame(mServerFd, mClientSocketAddr_temp, mSendBuf,
						mSinSize, mAutoMode, mMissionIndex, mRecvPathFlag, mSepMissionflag, mSepMissionID);
				}else{
					Reply_missionFrame(mServerFd, mClientSocketAddr_temp, mSendBuf,
						mSinSize, mAutoMode, mMissionIndex, mRecvPathFlag, mSepMissionflag, temp_idx);
				}

				return;
			}

			mTempPointnum += mPointNum; //分帧最后一帧或者不分帧的帧
			printf("push_back mPointNum = %d\n", mTempPointnum);
			std::cout << "recv mission" << std::endl;
			std::cout << "mMaxSpeed=" << mMaxSpeed << " fMaxSpeed " << fMaxSpeed << std::endl;
			std::cout << "path point num=" << mTempPointnum << std::endl;
			std::cout << "Mission_id=" << mMissionIndex << std::endl;
			std::cout << "vector point =" << mMissionPath.navi_points.size() << std::endl;
			std::cout << "RecvPathFlag =" << mRecvPathFlag << std::endl;
			std::cout << "mSepMissionID =" << mSepMissionID << std::endl;
			// printf("mSepMissionID= %d\n",mSepMissionID);

			Reply_missionFrame(mServerFd, mClientSocketAddr_temp, mSendBuf,
				mSinSize, mAutoMode, mMissionIndex, mRecvPathFlag, mSepMissionflag, mSepMissionID);

			fprintf(mFilePtr, "\n");
			fflush(mFilePtr);

			// Pub waypoints to Log_GIS module
			mMissionPath.header.time_stamp = xtime_microseconds();
			mMissionPath.header.message_type = cngicuvc::messages::MessageType::MISSION_PATH;
			mMissionPath.header.seq++;
			mMissionPath.mission_id = mMissionIndex;
			size_id = (int)sizeof(mMissionPath.mission_id);
			size_point = mTempPointnum * (int)sizeof(cngicuvc::messages::NaviPoint);
			printf("size_point = %d\n", size_point);
			size_header = (int)(sizeof(mMissionPath.header));
			int size_speed = sizeof(fMaxSpeed);
			int size_RecvPathFlag = sizeof(mRecvPathFlag);

			mSnd_msg0.re_size(size_id + size_point + size_speed + size_RecvPathFlag);


			memcpy(mSnd_msg0.data(), &mMissionPath.mission_id, size_id);
			memcpy((u_char *)mSnd_msg0.data() + size_id, &mMissionPath.navi_points[0], size_point);
			memcpy((u_char *)mSnd_msg0.data() + size_id + size_point, &fMaxSpeed, size_speed);
			memcpy((u_char *)mSnd_msg0.data() + size_id + size_point + size_speed, &mRecvPathFlag, size_RecvPathFlag);
			num_send = publisher.send_pack(&mMissionPath.header, size_header, &mSnd_msg0);

			g_Logger.LogEvent(3, "HMI_module.cpp", "Publish a piece of mission message!");
			printf("Publish a piece of mission message!\n");

			mSepMissionNumber = 1;
			mTempPointnum = 0;
			mfirstFrame = false;
		}
	}
	else if (message_type == 0x0004) //人员跟踪初始化位置帧
	{
		printf("人员初始化\n");
		unsigned short nbytes = 0;
		memcpy(&nbytes, &mReceiveBuf[4], 2);
		if (nbytes != num_rece_byte)
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "received persion track message length is error.");
			printf("recv byte error\n");
			return;
		}
		check_sum = 0;
		for (int i = 0; i < nbytes - 1; i++)
		{
			check_sum += mReceiveBuf[i];
		}
		check_sum = check_sum & 0xff;			  // deal with overflow
		if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "persion track init check sum is wrong.");
			printf("persion Track init check sum is wrong.\n");
			return;
		}

		PersionInit persionInit;
		persionInit.persionHead.message_type = cngicuvc::messages::MessageType::PERSON_TRACKING;
		persionInit.persionHead.seq = 1;
		persionInit.persionHead.time_stamp = getDoubleTime();

		memcpy(&persionInit.persion_x, &mReceiveBuf[6], sizeof(float));
		memcpy(&persionInit.persion_y, &mReceiveBuf[10], sizeof(float));
		memcpy(&persionInit.radius, &mReceiveBuf[14], sizeof(float));
		// add by lh
		memcpy(&persionInit.missionType, &mReceiveBuf[18], sizeof(ushort));
		memcpy(&persionInit.planMaxSpeed, &mReceiveBuf[20], sizeof(ushort));

		// std::cout << "persion_x = " << persionInit.persion_x << ";persion_y = " << persionInit.persion_y << ";radius = " << persionInit.radius << std::endl;
		printf("最大规划速度 = %f\n", persionInit.planMaxSpeed / 3.6);
		if (persionInit.missionType == 0x4)
		{
			printf("人员低速跟随!!\n");
		}
		else if (persionInit.missionType == 0x5)
		{
			printf("人员绕桩跟随!!\n");
		}
		else if (persionInit.missionType == 0x6)
		{
			printf("人员目标远距离探测!!\n");
		}
		else if (persionInit.missionType == 0x7)
		{
			printf("车辆目标跟随!!\n");
		}

#if 0
	mSngPer.re_data(&persionInit.persion_x,sizeof(persionInit)-sizeof(persionInit.persionHead));
#endif
	}
	else if (message_type == 0x0005) //减速标记
	{
		printf("减速标记任务帧\n");
		unsigned short nbytes = 0; //字节数

		memcpy(&nbytes, &mReceiveBuf[4], 2);
		if (nbytes != num_rece_byte)
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "received path record mission length is error.");
			printf("recv byte error\n");
			return;
		}
		check_sum = 0;
		for (int i = 0; i < nbytes - 1; i++)
		{
			check_sum += mReceiveBuf[i];
		}
		check_sum = check_sum & 0xff;			  // deal with overflow
		if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "path record mission check sum is wrong.");
			printf("path record mission check sum is wrong.\n");
			return;
		}

		memcpy(&pathRecordFrame.slowFlag, &mReceiveBuf[6], sizeof(unsigned short));
		memcpy(&pathRecordFrame.slowFlagCount, &mReceiveBuf[8], sizeof(unsigned short));

		printf("slowFlag = %d\n", pathRecordFrame.slowFlag);
		printf("slowFlagCount = %d\n", pathRecordFrame.slowFlagCount);

		pathRecordFrame.header.time_stamp = xtime_microseconds();
		pathRecordFrame.header.message_type = cngicuvc::messages::MessageType::PATH_RECORD_FRAME; //发送给plan  记得以这个头判断
		pathRecordFrame.header.seq++;
		mMsgData6.re_data(&pathRecordFrame.slowFlag, sizeof(pathRecordFrame) - sizeof(Header));
		publisher.send_pack(&pathRecordFrame.header, sizeof(pathRecordFrame.header), &mMsgData6);
	}
	else if (message_type == 0x0006) //态势增强触发/关闭指令
	{
		printf("态势增强触发/关闭指令\n");
		unsigned short nbytes = 0; //字节数

		memcpy(&nbytes, &mReceiveBuf[4], 2);

		printf("态势增强触发/关闭指令%d\n", (int)nbytes);

		if (nbytes != num_rece_byte)
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "received Situational enhancement mission length is error.");
			printf("recv byte error\n");
			return;
		}
		check_sum = 0;
		for (int i = 0; i < nbytes - 1; i++)
		{
			check_sum += mReceiveBuf[i];
		}
		check_sum = check_sum & 0xff;			  // deal with overflow
		if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
		{
			g_Logger.LogEvent(4, "HMI_module.cpp", "Situational enhancement check sum is wrong.");
			printf("Situational enhancement mission check sum is wrong.\n");
			return;
		}

		memcpy(&SituationalFrame.conmand, &mReceiveBuf[6], 2);
		situation_flag = SituationalFrame.conmand;
		printf("SituationalFrame.conmand = %d\n", SituationalFrame.conmand);

		SituationalFrame.header.time_stamp = xtime_microseconds();
		SituationalFrame.header.message_type = cngicuvc::messages::MessageType::SITUATIONAL_ENHANCEMENT; //发送给plan  记得以这个头判断
		SituationalFrame.header.seq++;
		mMsgData7.re_data(&SituationalFrame.conmand, sizeof(SituationalFrame) - sizeof(Header));
		publisher.send_pack(&SituationalFrame.header, sizeof(SituationalFrame.header), &mMsgData7);

		if (SituationalFrame.conmand == 1)
		{
			short int temp_mode = 0x070d; //态势增强开回复固定值0x070d
			Reply_missionFrame(mServerFd, mClientSocketAddr_temp, mSendBuf,
								mSinSize, temp_mode, mMissionIndex, mRecvPathFlag, mSepMissionflag, mSepMissionID);
			return;
		}
		else if (SituationalFrame.conmand == 0)
		{
			short int temp_mode = 0x080d; //态势增强关回复固定值0x080d
			Reply_missionFrame(mServerFd, mClientSocketAddr_temp, mSendBuf,
								mSinSize, temp_mode, mMissionIndex, mRecvPathFlag, mSepMissionflag, mSepMissionID);
			return;
		}
	}

	// Respond to receive waypoints signal
	/*MissionResponseFrame res_frame;
	res_frame.head = 0xdd33;
	res_frame.type = 0x0004;
	res_frame.length = 0x0013;
	res_frame.MissionType = mAutoMode;
	res_frame.mission_id = mMissionIndex;
	res_frame.recvMissionFlag = mRecvPathFlag;
	res_frame.SepMissionflag = mSepMissionflag;
	res_frame.SepMissionID = mSepMissionID;
	res_frame.status = 0x4f4b; //固定值
	memcpy(&mSendBuf, &res_frame, 19);
	check_sum = 0;
	for (int i = 0; i < 18; i++)
	{
		check_sum += mSendBuf[i];
	}
	check_sum = check_sum & 0xff;
	res_frame.check_sum = check_sum;
	mSendBuf[18] = check_sum;


	if ((num_send_byte = sendto(mServerFd, mSendBuf, 19, 0, (struct sockaddr *)&mClientSocketAddr_temp, mSinSize)) == -1) //!!!!!!!!mServerFd
	{
		g_Logger.LogEvent(4, "HMI_module.cpp", "send robot mission response message failed.");
		return;
	}
	else
		g_Logger.LogEvent(3, "HMI_module.cpp", "publish a piece of mission responding msg.");

	if(misOCUtogether == 1)
	if ((num_send_byte = sendto(mServerFd, mSendBuf, 19, 0, (struct sockaddr *)&mRemotelyOCUSockAddr, mSinSize)) == -1)
	{
		g_Logger.LogEvent(4, "HMI_module.cpp", "send robot heart beat message to remoteOCU failed.");
		misOCUtogether = 0;
	}	*/
	Reply_missionFrame(mServerFd, mClientSocketAddr_temp, mSendBuf,
						mSinSize, mAutoMode, mMissionIndex, mRecvPathFlag, mSepMissionflag, mSepMissionID);
}

void HMIModule::SituationConnect()
{
	mSituationFd = socket(AF_INET, SOCK_DGRAM, 0);
	if ((mSituationFd = socket(AF_INET, SOCK_DGRAM, 0)) == -1)
		g_Logger.LogEvent(5, "HMI_module.cpp", "Setup socket connection error.");
	else
	{
		g_Logger.LogEvent(3, "HMI_module.cpp", "Setup socket connection succeed.");
		//std::cout << "Setup socket connection succeed!" << std::endl;
		/*
		if (bind(mServerFd, (struct sockaddr *)&mServerSocketAddr, sizeof(struct sockaddr)) == -1)
		{
			//close(mServerFd);
			int tmp = 1;
			setsockopt(mServerFd, SOL_SOCKET, SO_REUSEADDR, &tmp, sizeof(int));
			g_Logger.LogEvent(5, "HMI_module.cpp", "Bind socket connection error.");
			//std::cout << "bind socket failed!" <<std::endl;
		}
		else
		{
			mNetConnected = 1;
			g_Logger.LogEvent(3, "HMI_module.cpp", "Bind socket connection succeed.");
		}*/
	}
	dnet_msleep(100);
	mReConnect = false;
}

// Forward message to COU
void HMIModule::HMItoVideo_SituationEnhancement()
{
	if(situation_flag == 0){
		usleep(100);
		return;
	}

	int size_point = 0;
	static char identifies = 1;
	SituationEnhancementFrame SitEnhFame;
	Barrier barrier;
	unsigned char SendSitEnBuffer[65536] = {0};
	char Barrier_type;
	uint16_t point_num = 0;
	uint16_t position = 0;
	int num_send_byte = 0;
	socklen_t len;
	u_char check_sum = 0;
	// bool rightHeader = false;
	unsigned int offset = 0;
	SituationEnhancement mSituaEnhMsg;

	// 1.receive message form zizhu()
	int recv_size = mSituation_sub.recv_pack(&mSituaEnhMsg.header, sizeof(mSituaEnhMsg.header), mMsgData8);
	// if (recv_size < 1)
	// return;

	// YXW
	// cout<<"recv_size:"<<recv_size<<endl;

	// check recv_size
	// printf("type=%d\n",mSituaEnhMsg.header.header.message_type);

	//printf("mSituaEnhMsg.header.type.pedestrian  = %d\n",mSituaEnhMsg.header.type.pedestrian);
	//printf("mSituaEnhMsg.header.type.vehicle  = %d\n",mSituaEnhMsg.header.type.vehicle);
	//printf("mSituaEnhMsg.header.type.P_obstacle  = %d\n",mSituaEnhMsg.header.type.P_obstacle);
	//printf("mSituaEnhMsg.header.type.N_obstacle  = %d\n",mSituaEnhMsg.header.type.N_obstacle);
	// printf("mSituaEnhMsg.header.type.traffic_area  = %d\n",mSituaEnhMsg.header.type.traffic_area);
	// printf("mSituaEnhMsg.header.type.road_boundary  = %d\n",mSituaEnhMsg.header.type.road_boundary);

	switch (mSituaEnhMsg.header.header.message_type)
	{
		case cngicuvc::messages::MessageType::SITUATION_ENHANCEMENT:
			// std::cout<<"success"<<std::endl;
			// rightHeader = true;
			// vector memcpy
			// 1.vector.resize,  size = (mMsgData8.size() - sizeof(SituationType)) / sizeof(VertexPosition)
			size_point = mMsgData8.size() / sizeof(VertexPosition);
			// check sizeof(VertexPosition)  size_point
			// cout<<"size_point:"<<size_point<<endl;

			mSituaEnhMsg.position.resize(size_point);
			memcpy(&mSituaEnhMsg.position.front(), mMsgData8.data(), mMsgData8.size());
			//printf("recv situ!!!!!!!!!!!!!!!!!!!\n");
			// mMsgData8.data() + sizeof(mSituaEnhMsg.type)   check

			break;
		default:
			break;
	}

	// if(rightHeader == false)
	// return;

	// for(int i = 0;i < mSituaEnhMsg.position.size(); i++)
	// {
	//     //printf("point[%d] x = %d,  y = %d\n",i,mSituaEnhMsg.position.at(i).position_x,mSituaEnhMsg.position.at(i).position_y);
	//    // cout << "point" << i << " x = " << mSituaEnhMsg.position.at(i).position_x << "   point y = " << mSituaEnhMsg.position.at(i).position_y << endl;
	// }//yxw

	// 2.Reorganization message
	SitEnhFame.head = 0xee33;
	SitEnhFame.type = 0x0005;

	SitEnhFame.length = p_num * 8 + 5 +
						v_num * 8 + 5 +
						pos_num * 16 + 5 +
						neg_num * 16 + 5 +
						area_num * 4 + 5 +
						road_num * 4 + 5 + 10; // result
	//
	// SitEnhFame.length = mSituaEnhMsg.header.type.pedestrian * 8 + 5 +
	// 					mSituaEnhMsg.header.type.vehicle * 8 + 5 +
	// 					mSituaEnhMsg.header.type.P_obstacle * 16 + 5 +
	// 					mSituaEnhMsg.header.type.N_obstacle * 16 + 5 +
	// 					mSituaEnhMsg.header.type.traffic_area * 4 + 5 +
	// 					mSituaEnhMsg.header.type.road_boundary * 4 + 5 + 10; // result

	SitEnhFame.area_num = mSituaEnhMsg.header.type.pedestrian + mSituaEnhMsg.header.type.vehicle + mSituaEnhMsg.header.type.P_obstacle + mSituaEnhMsg.header.type.N_obstacle + mSituaEnhMsg.header.type.traffic_area + mSituaEnhMsg.header.type.road_boundary;
	// SitEnhFame.identifies = identifies++;

	//cout<<"xxx "<<mSituaEnhMsg.header.type.pedestrian<<" "<<mSituaEnhMsg.header.type.vehicle<<" "<<mSituaEnhMsg.header.type.P_obstacle<<" "<<mSituaEnhMsg.header.type.N_obstacle<<" "<<mSituaEnhMsg.header.type.traffic_area<<" "<<mSituaEnhMsg.header.type.road_boundary<<endl;

	memcpy(SendSitEnBuffer, &SitEnhFame, sizeof(SitEnhFame));
	position += sizeof(SitEnhFame);

	/*
	struct Barrier
	{
		char identifies;
		char type;//行人1/车辆2/正3负4障碍物/5可通行区域编号
		char num;
		uint16_t each_point;
	};
	*/
	memset(&barrier, 0, sizeof(barrier));
	barrier.identifies = identifies++;
	barrier.type = 1;
	barrier.num = mSituaEnhMsg.header.type.pedestrian;
	barrier.each_point = 2;
	memcpy(&SendSitEnBuffer[position], &barrier, sizeof(barrier));
	position += sizeof(barrier);

	if(offset > mSituaEnhMsg.position.size())
		return;

	if (barrier.num > 0){
		// memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), barrier.num * 8);
		memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), p_num * 8);
	}
	// position += barrier.num * 8;
	position +=p_num * 8;

	memset(&barrier, 0, sizeof(barrier));
	barrier.identifies = identifies++;
	barrier.type = 2;
	barrier.num = mSituaEnhMsg.header.type.vehicle;
	barrier.each_point = 2;
	memcpy(&SendSitEnBuffer[position], &barrier, sizeof(barrier));
	position += sizeof(barrier);
	offset = v_num * 2;//mSituaEnhMsg.header.type.pedestrian * 2;
	if(offset > mSituaEnhMsg.position.size())
		return;

	// for(int k = offset;  k< (offset + mSituaEnhMsg.header.type.vehicle) + 1; ++k){
	// 	cout<<"vehicle p "<<mSituaEnhMsg.position[k].position_x<<" "<<mSituaEnhMsg.position[k].position_y<<endl;
	// }

	if (barrier.num > 0)
	{
		// printf("vehicle offset  = %d\n",offset);
		// memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), barrier.num * 8);
		memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), v_num * 8);
	}
	// position += barrier.num * 8;
	position += v_num * 8;

	memset(&barrier, 0, sizeof(barrier));
	barrier.identifies = identifies++;
	barrier.type = 3;
	barrier.num = mSituaEnhMsg.header.type.P_obstacle;
	barrier.each_point = 4;
	memcpy(&SendSitEnBuffer[position], &barrier, sizeof(barrier));
	position += sizeof(barrier);
	offset = p_num *2 + v_num*2;//mSituaEnhMsg.header.type.pedestrian * 2 + mSituaEnhMsg.header.type.vehicle * 2;
	if(offset > mSituaEnhMsg.position.size())
		return;
	if (barrier.num > 0)
	{
		// printf("P_obstacle offset  = %d\n",offset);
		memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), barrier.num * 16);
	}
	//position += barrier.num * 16;
	position += pos_num * 16;
	
	memset(&barrier, 0, sizeof(barrier));
	barrier.identifies = identifies++;
	barrier.type = 4;
	barrier.num = mSituaEnhMsg.header.type.N_obstacle;
	barrier.each_point = 4;
	memcpy(&SendSitEnBuffer[position], &barrier, sizeof(barrier));
	position += sizeof(barrier);
	offset = p_num *2 + v_num *2 + pos_num *4;
	if(offset > mSituaEnhMsg.position.size())
		return;	
	//mSituaEnhMsg.header.type.pedestrian * 2 + mSituaEnhMsg.header.type.vehicle * 2 + mSituaEnhMsg.header.type.P_obstacle * 4;
	if (barrier.num > 0)
	{
		// printf("N_obstacle offset  = %d\n",offset);
		//memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), barrier.num * 16);
			memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), neg_num * 16);
	}
	//position += barrier.num * 16;
	position += neg_num * 16;

	memset(&barrier, 0, sizeof(barrier));
	barrier.identifies = identifies++;
	barrier.type = 5;
	if (mSituaEnhMsg.header.type.traffic_area > 0)
	{
		barrier.num = 1;
	}
	barrier.each_point = mSituaEnhMsg.header.type.traffic_area;
	memcpy(&SendSitEnBuffer[position], &barrier, sizeof(barrier));
	position += sizeof(barrier);
	offset = p_num *2 + v_num *2 + pos_num *4 + neg_num *4 ;
	if(offset > mSituaEnhMsg.position.size())
		return;	
	//mSituaEnhMsg.header.type.pedestrian * 2 + mSituaEnhMsg.header.type.vehicle * 2 + mSituaEnhMsg.header.type.P_obstacle * 4 + mSituaEnhMsg.header.type.N_obstacle * 4;
	if (barrier.num > 0){
		// printf("traffic_area offset  = %d\n",offset);
		// cout <<"traffic_area offset  = " << offset << endl;
		//memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), barrier.each_point * 4);
			memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), area_num * 4);
	}
	//position += barrier.each_point * 4;
	position += area_num * 4;

	/*add by lh   road_boundary*/
	memset(&barrier, 0, sizeof(barrier));
	barrier.identifies = identifies++;
	barrier.type = 6;
	if (mSituaEnhMsg.header.type.road_boundary > 0){
		barrier.num = 1;
	}
	barrier.each_point = 6;
	memcpy(&SendSitEnBuffer[position], &barrier, sizeof(barrier));
	position += sizeof(barrier);
	offset = p_num *2 + v_num *2 + pos_num *4 + neg_num *4 + area_num;
	if(offset > mSituaEnhMsg.position.size())
		return;	
	//mSituaEnhMsg.header.type.pedestrian * 2 + mSituaEnhMsg.header.type.vehicle * 2 + mSituaEnhMsg.header.type.P_obstacle * 4 + mSituaEnhMsg.header.type.N_obstacle * 4 + mSituaEnhMsg.header.type.traffic_area;
	if (barrier.num > 0){
		// printf("road_boundary offset  = %d\n",offset);
		// cout <<"road_boundary offset  = " << offset << endl;
		memcpy(&SendSitEnBuffer[position], &mSituaEnhMsg.position.at(offset), barrier.each_point * 4);
	}
	position += barrier.each_point * 4;
	/*************************/

	char End_Frame = 0xff;
	memcpy(&SendSitEnBuffer[position], &End_Frame, sizeof(End_Frame));
	position += sizeof(End_Frame);
	for (int i = 0; i < SitEnhFame.length; i++)
	{
		check_sum += SendSitEnBuffer[i];
	}
	check_sum = check_sum & 0xff;

	memcpy(&SendSitEnBuffer[position], &check_sum, sizeof(check_sum));

	// 3.send message
	len = sizeof(mSituationAddr);
	if ((num_send_byte = sendto(mSituationFd, SendSitEnBuffer, SitEnhFame.length, 0,
								(struct sockaddr *)&mSituationAddr, len)) == -1)
	{
		g_Logger.LogEvent(4, "HMI_module.cpp", "send a piece of Situation message failed!");
		//printf("Situation frame send error !!!\n");
		mReConnect = true;
		SituationConnect();
	}
    //cout << "!!!!!!!!!!!!!!!!!!!situ  num_send_byte  = " << num_send_byte << endl;
	memset(SendSitEnBuffer, 0, sizeof(SendSitEnBuffer));
}

void HMIModule::HMItoOCU_vehiclestatus()
{
	// Feedback the vehicle's state
	// cout<<"vehicle's state"<<endl;
	u_char check_sum = 0;

	cngicuvc::messages::LocatorData locator_data_msg;

	locker.lock();
	memcpy(&locator_data_msg, &g_locator_data_msg, sizeof(locator_data_msg));
	locker.unlock();

	MissionResponseFrame res_frame;
	res_frame.head = 0xffee;
	res_frame.type = 0x0033;
	res_frame.length = 0x4b;

	memset(mSendBuf, 0, sizeof(mSendBuf));
	memcpy(&mSendBuf, &res_frame, 5);
	if (useTestData == 1)
	{
		/*******test data*********************/
		RemoteControlState = 0x02;
	}
	else
	{
		mHeartBeatNumToOCU1++;
		mHeartBeatNumToOCU1 = mHeartBeatNumToOCU1 & 0xffff;

		// NavigationSystemStatus = 0x0;

		if(locator_data_msg.GPS_state == 0){
			SatelliteStatus = 0;
		}else if(locator_data_msg.GPS_state == 1 
						|| locator_data_msg.GPS_state == 3
						|| locator_data_msg.GPS_state == 7 ){
			SatelliteStatus = 1;
		}else if(locator_data_msg.GPS_state == 6 ){
			SatelliteStatus = 2;
		}else if(locator_data_msg.GPS_state == 2 
						|| locator_data_msg.GPS_state == 4 
						|| locator_data_msg.GPS_state == 5){
			SatelliteStatus = 3;
		}

		// 4 组合导航 5 无卫星导航
		if (locator_data_msg.work_state != 4)
		{
			InertialStatus = locator_data_msg.work_state;
		}
		else
		{
			if (locator_data_msg.nav_state == 2)
			{
				InertialStatus = 0x04;
			}
			else
			{
				InertialStatus = 0x05;
			}
		}

		InertialFaultInfo = locator_data_msg.error_state;
		Pitch = static_cast<short>(locator_data_msg.pitch * RAD_TO_DEG * 100);		  //角度：-90~90；精度0.01°
		Roll = static_cast<short>(locator_data_msg.roll * RAD_TO_DEG * 100);		  //角度：-90~90；精度0.01°
		yaw = static_cast<unsigned short>(locator_data_msg.yaw * RAD_TO_DEG* 100); //数据范围：0~360°精度0.01°
		longitude = static_cast<int32_t>(locator_data_msg.longitude * RAD_TO_DEG * 1e+7);
		latitude = static_cast<int32_t>(locator_data_msg.latitude * RAD_TO_DEG * 1e+7);
		//if(longitude ==0 || latitude ==0)
			//std::abort();

		altitude = static_cast<int16_t>(locator_data_msg.altitude); //-1000~10000

		//限幅值
		Pitch = Pitch > 9000 ? 9000 : Pitch; 
		Roll = Roll > 9000 ? 9000 : Roll; 
		yaw = yaw > 36000 ? 36000 : yaw; 
		longitude = longitude > 1800000000 ? 1800000000 : longitude;  
		latitude = latitude > 900000000 ? 900000000 : latitude;  
		altitude = altitude > 10000 ? 10000 : altitude;  

		Pitch = Pitch < -9000 ? -9000 : Pitch; 
		Roll = Roll < -9000 ? -9000 : Roll; 
		yaw = yaw < 0 ? 0 : yaw; 
		longitude = longitude < 0 ? 0 : longitude;  
		latitude = latitude < 0 ? 0 : latitude;  
		altitude = altitude < -1000 ? -1000 : altitude;  

		InertialSpeed = static_cast<int32_t>(locator_data_msg.velocity_all * 100);
		AutonomousNavigationStop = navigation_stop_state;
		INSbversion = locator_data_msg.bversion;;
		INSmversion = locator_data_msg.mversion;
		INSlversion = locator_data_msg.lversion;
		INSvyear = locator_data_msg.ver_year;
		INSvmonth = locator_data_msg.ver_month;
		INSvday = locator_data_msg.ver_day;
		INSvcheck = locator_data_msg.ver_check;
		InsMileage = locator_data_msg.mileage;

		// printf("MILAGE INS V %d.%d.%d/%d年%d月%d日 \n", INSbversion,INSmversion,INSlversion,INSvyear,INSvmonth,INSvday);
		mPlannerReturnRaw.get_pack(mMsgHead1, mMsgData1);
		unsigned char result = 0;
		// plantoHMI plantoHMIdata;
		// if (mMsgData1.size() > 0)
		// {
		// 	memcpy(&plantoHMIdata, mMsgData1.data(), sizeof(plantoHMIdata));
		// 	PathTrackingDeviation = plantoHMIdata.tracking_deviation;
		// 	//printf("PathTrackingDeviation = %d\n", PathTrackingDeviation);
		// 	time_t t;
		// 	struct tm *lt;
		// 	time(&t);			//获取Unix时间戳。
		// 	lt = localtime(&t); //转为时间结构。
		// 	fprintf(mTrackingDeviationFileSendPtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900,
		// 			lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec); //输出结果
		// 	fprintf(mTrackingDeviationFileSendPtr, "%d \n", PathTrackingDeviation);
		// 	result = plantoHMIdata.planresult;
		// 	//printf("planresult = %d\n", result);
		// }

		PlanResult plantoHMIdata;

		if (mMsgData1.size() > 0)
		{
			memcpy(&plantoHMIdata.SpeedLimit, mMsgData1.data(), mMsgData1.size());
			PathTrackingDeviation = plantoHMIdata.tracking_deviation;
			PathPlanStatus = plantoHMIdata.Planner_status;
			//printf("PathTrackingDeviation = %d\n", PathTrackingDeviation);
			time_t t;
			struct tm *lt;
			time(&t);			//获取Unix时间戳。
			lt = localtime(&t); //转为时间结构。
			fprintf(mTrackingDeviationFileSendPtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900,
					lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec); //输出结果
			fprintf(mTrackingDeviationFileSendPtr, "%d \n", PathTrackingDeviation);
			// result = plantoHMIdata.planresult;
			// printf("far_to_start = %d\n", plantoHMIdata.far_to_start);

			if(plantoHMIdata.far_to_start == 1 && nav_mode_g_ != 0 && mission_valid_g_ != 0 ){
				NavigationSystemStatus = NavigationSystemStatus & ~(1<<14);	
			}else{
				NavigationSystemStatus = NavigationSystemStatus | (1<<14);	
			}

			if(PathPlanStatus == 0 && nav_mode_g_ != 0 && mission_valid_g_ != 0){
				NavigationSystemStatus = NavigationSystemStatus & ~(1<<15);	
				// printf("Planner start distance  false!\n");
			}else{
				NavigationSystemStatus = NavigationSystemStatus | (1<<15);	
				//printf("Planner result true!\n");
			}			
		}

		if (receive_path_num > 255)
			receive_path_num = 0;

		NumberReceivedPaths = receive_path_num;
		NumberWaypoints = mPointNum;
		if(pre_navmode==3 || pre_navmode==4){
			trackdata_locker.lock();
			TargetFollowingType = mPersonTracking.track_type;
			TargetFollowingStatus = mPersonTracking.track_state;

			if(pre_navmode == 4 && static_cast<int>(Interven) == 1){
				TargetFollowingStatus = 5;
			}

			LidarTargetPosX = static_cast<int32_t>(mPersonTracking.position_x * 100);
			LidarTargetPosY = static_cast<int32_t>(mPersonTracking.position_y * 100);
			LidarTargetPosZ = static_cast<int32_t>(mPersonTracking.position_z * 100);
			RadarTargetPosX = static_cast<int32_t>(mPersonTracking.Millimeter_x * 100);
			RadarTargetPosY = static_cast<int32_t>(mPersonTracking.Millimeter_y * 100);
			TargetVehicleSpeed = static_cast<int32_t>(mPersonTracking.target_speed * 100);
			RelativeSpeedFront = static_cast<int32_t>(mPersonTracking.Relative_velocity * 100);
			DistanceObstacleFront = 17.12134 * 100;

			//限幅值
			LidarTargetPosX = LidarTargetPosX < -2000 ? -2000 : LidarTargetPosX;
			LidarTargetPosX = LidarTargetPosX > 2000 ? 2000 : LidarTargetPosX;
			LidarTargetPosY = LidarTargetPosY < -10000 ? -10000 : LidarTargetPosY;
			LidarTargetPosY = LidarTargetPosY > 10000 ? 10000 : LidarTargetPosY;
			RelativeSpeedFront = RelativeSpeedFront < -10000 ? -10000 : RelativeSpeedFront;
			RelativeSpeedFront = RelativeSpeedFront > 10000 ? 10000 : RelativeSpeedFront;

			trackdata_locker.unlock();
		}else{
			TargetFollowingStatus = 0;
			TargetFollowingType = 0;
			LidarTargetPosX = static_cast<int32_t>(0);
			LidarTargetPosY = static_cast<int32_t>(0);
			LidarTargetPosZ = static_cast<int32_t>(0);
			RadarTargetPosX = static_cast<int32_t>(0);
			RadarTargetPosY = static_cast<int32_t>(0);
			TargetVehicleSpeed = static_cast<int32_t>(0);
			RelativeSpeedFront = static_cast<int32_t>(0);	
		}

		if (static_cast<int>(isRemoveDir) == 1)
		{
			DataDestructionStatus = 0x02;
			RemoteControlState = 0x02;
		}
		else
		{
			DataDestructionStatus = isRemoveDir;
		}
	}

	////    mHeartBeatNumToOCU1++;
	////    mHeartBeatNumToOCU1 = mHeartBeatNumToOCU1 & 0xffff;
	//#if 0
	//    cout<<"************"<<endl;
	//    cout<<"mPersonTracking.position_x:"<<mPersonTracking.position_x<<endl;
	//    cout<<"mPersonTracking.position_y:"<<mPersonTracking.position_y<<endl;
	//#endif
	//    /*******add by lh************人员跟踪返回状态***测试时可以给以下这些值赋值****/
	//    locker2.lock();
	//    unsigned int Millimeter_x_temp = mPersonTracking.Millimeter_x *100;
	//    unsigned int Millimeter_y_temp = mPersonTracking.Millimeter_y *100;
	//    unsigned int temp_position_x = mPersonTracking.position_x * 100;
	//    unsigned int temp_position_y = mPersonTracking.position_y * 100;
	//    unsigned int temp_position_z = mPersonTracking.position_z * 100;
	//    unsigned int temp_target_speed = mPersonTracking.target_speed *100;
	//    unsigned int temp_Relative_velocity = mPersonTracking.Relative_velocity *100;

	//    memcpy(&mSendBuf[25], &mPersonTracking.track_type, 1);   //目标跟踪类型
	//    memcpy(&mSendBuf[26], &mPersonTracking.track_state, 1);  //目标跟踪状态
	//    memcpy(&mSendBuf[27], &temp_position_x, 4);              //人或车相对车辆x坐标
	//    memcpy(&mSendBuf[31], &temp_position_y, 4);              //人或车相对车辆y坐标
	//    memcpy(&mSendBuf[35], &temp_position_z, 4);				 //人或车相对车辆z坐标
	//    memcpy(&mSendBuf[39], &Millimeter_x_temp, 4);            //车辆跟随目标x坐标
	//    memcpy(&mSendBuf[43], &Millimeter_y_temp, 4);			 //车辆跟随目标y坐标
	//    memcpy(&mSendBuf[47], &temp_target_speed, 4);            //目标速度
	//    memcpy(&mSendBuf[51], &temp_Relative_velocity, 4);       //与前车相对速度
	//    locker2.unlock();
	//    /************************************************************************/
	//    //memcpy(&mSendBuf[55], &mHeartBeatNumToOCU1, 1); //心跳计数
	uint16_t temp_percent = (static_cast<uint16_t>(PercentageRoda));

	memcpy(&mSendBuf[5], &NavigationSystemStatus, 2);
	memcpy(&mSendBuf[7], &SatelliteStatus, 1);
	memcpy(&mSendBuf[8], &InertialStatus, 1);
	memcpy(&mSendBuf[9], &InertialFaultInfo, 4);
	memcpy(&mSendBuf[13], &Pitch, 2);
	memcpy(&mSendBuf[15], &Roll, 2);
	memcpy(&mSendBuf[17], &yaw, 2);
	memcpy(&mSendBuf[19], &longitude, 4);
	memcpy(&mSendBuf[23], &latitude, 4);
	memcpy(&mSendBuf[27], &altitude, 2);
	memcpy(&mSendBuf[29], &InertialSpeed, 4);
	memcpy(&mSendBuf[33], &AutonomousNavigationStop, 1);
	memcpy(&mSendBuf[34], &NumberReceivedPaths, 1);
	memcpy(&mSendBuf[35], &NumberWaypoints, 2);
	memcpy(&mSendBuf[37], &PathTrackingDeviation, 2);
	memcpy(&mSendBuf[39], &TargetFollowingType, 1);
	memcpy(&mSendBuf[40], &TargetFollowingStatus, 1);
	memcpy(&mSendBuf[41], &LidarTargetPosX, 4);
	memcpy(&mSendBuf[45], &LidarTargetPosY, 4);
	memcpy(&mSendBuf[49], &InsMileage, 4);
	memcpy(&mSendBuf[53], &DesiredSpeed, 4);
	memcpy(&mSendBuf[57], &DesiredCurv, 4);
	memcpy(&mSendBuf[61], &TargetVehicleSpeed, 4);
	memcpy(&mSendBuf[65], &RelativeSpeedFront, 4);
	memcpy(&mSendBuf[69], &temp_percent, 2);
	memcpy(&mSendBuf[71], &DataDestructionStatus, 1);
	memcpy(&mSendBuf[72], &RemoteControlState, 1);
	memcpy(&mSendBuf[73], &mHeartBeatNumToOCU1, 1); //心跳计数
	// add axy
	check_sum = 0;
	for (int i = 0; i < 74; i++)
		check_sum += mSendBuf[i];
	check_sum = check_sum & 0xff;
	res_frame.check_sum = check_sum;
	mSendBuf[74] = check_sum;
	if ((num_send_byte = sendto(mServerFd, mSendBuf, 75, 0, (struct sockaddr *)&mClientSocketAddr_temp, mSinSize)) == -1)
		g_Logger.LogEvent(4, "HMI_module.cpp", "send a piece of vehicle state message failed!");
	/*if ((num_send_byte = sendto(mServerFd, mSendBuf, 57, 0, (struct sockaddr *)&mRemotelyOCUSockAddr, mSinSize)) == -1)
	{
		g_Logger.LogEvent(4, "HMI_module.cpp", "send a piece of vehicle state message to remoteOCU failed!");
	}*/
}

void HMIModule::task0_recv_mission()
{
#if 1
	// cout<<"################################ task0 ####################"<<endl;
	/*if (mOCUmark == PROTABLE_OCU)    //若ocu断开，则操控权给操控车
	{
		if (getDoubleTime() - mOCU1ReceivedTime > 2.0) //after 1 second
			mOCUmark = REMOTELY_OCU;
		//std::cout << "PROTABLE_OCU" << std::endl;
	}*/

	//if ((getDoubleTime() - mOCU1ReceivedTime > 2.0) || (getDoubleTime() - mOCU2ReceivedTime > 2.0)) // after 2 second
		//mOCUtogetherFlag = 0;																		//判断是否有一个便携端或操控车其中之一断开

	// mTimeStart = xtime_microseconds();
	mCurrentTime = getDoubleTime();
	if (mCurrentTime - mReceivedTime > 4.0 && mStartBeat) // after 2 second
	{
		mNetConnected = 0;
		g_Logger.LogEvent(5, "HMI_module.cpp", "communication link disconnected.");
		printf("Communication link disconnected!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n");
	}

	if (mNetConnected == 0)
	{
		close(mServerFd);
		setUpConnection();
	}

	num_rece_byte = 0;
	num_send_byte = 0;
	u_char check_sum = 0;
	memset(mReceiveBuf, 0, sizeof(mReceiveBuf));
	memset(mSendBuf, 0, sizeof(mSendBuf));
	num_rece_byte = recvfrom(mServerFd, &mReceiveBuf, sizeof(mReceiveBuf),
									0, (struct sockaddr *)&mClientSocketAddr_temp, &mSinSize);

	if ((num_rece_byte) == -1)
	{
		g_Logger.LogEvent(4, "HMI_module.cpp", "receive data failed.");
		// std::cout << " recvfrom fail "<< recv_count<<" "<<num_rece_byte<<std::endl;
		recv_count++;
		if(recv_count > 3){
			close(mServerFd);
			setUpConnection();
			recv_count = 0;
		}
		//return;
	}
	else
	{
		g_Logger.LogEvent(2, "HMI_module.cpp", "receive data succeed.");
		//std::cout << "recv length = " << num_rece_byte << std::endl;
	}

	// add by lh    以OCU为主，若操控车与OCU同时存在，接收OCU数据
	// mOCUmark = PROTABLE_OCU:recv  Portable OCU data;  mOCUmark = REMOTELY_OCU:recv Remotely OCU data;
	//cout<<"mPriority"<<(int)mPriority<<endl;

	if(mClientSocketAddr_temp.sin_addr.s_addr == mProtableOCUSockAddr.sin_addr.s_addr ||
		mClientSocketAddr_temp.sin_addr.s_addr == mRemotelyOCUSockAddr.sin_addr.s_addr||
		mClientSocketAddr_temp.sin_addr.s_addr == mRemotelyOCUSockAddrSec.sin_addr.s_addr ||
		mClientSocketAddr_temp.sin_addr.s_addr == mDataLoggerSockAddr.sin_addr.s_addr){
			mReceivedTime =  getDoubleTime();
	}else{
		return;
	}

	bool condition_ocu = (mPriority == OCU_NUM && 
							mClientSocketAddr_temp.sin_addr.s_addr == mProtableOCUSockAddr.sin_addr.s_addr);

	bool condition_three = (mPriority == THREE_SIT_NUM && 
							mClientSocketAddr_temp.sin_addr.s_addr == mRemotelyOCUSockAddr.sin_addr.s_addr);

	bool condition_four = (mPriority == FOUR_SIT_NUM && 
							mClientSocketAddr_temp.sin_addr.s_addr == mRemotelyOCUSockAddrSec.sin_addr.s_addr);

	if(condition_ocu || condition_three || condition_four){
		if (mReceiveBuf[0] == 0xcc && mReceiveBuf[1] == 0x33) // Heart beat message
		{
			RecvAndReply_heartbeatframe();
		}
		else if (mReceiveBuf[0] == 0xdd && mReceiveBuf[1] == 0x33) // mission frame
		{
			cout<<"#################################### mission frame ##################################"<<endl;
			RecvAndReply_missionframe();
		}
		else if (mReceiveBuf[0] == 0xff && mReceiveBuf[1] == 0x33) // data destruction
		{
			memcpy(&isRemoveDir, &mReceiveBuf[4], 1);  // 0：不销毁1：启动销毁
			memcpy(&isRemoveFile, &mReceiveBuf[7], 1); // 0：否 1：遥闭
			cout << "isRemoveDir:" << (int)isRemoveDir << " "
					<< "isRemoveFile:" << (int)isRemoveFile << endl;
			if (isRemoveDir)
			{
				flagRemoveDir = rm_dir("/tmp/PlatformStatus");
			}
			if (isRemoveFile)
			{
				// flagRemoveFile=rm_dir("/tmp/vehicleStatusRecord");
			}
			cout << "flagRemoveDir:" << flagRemoveDir << endl;
		}
	}

	// Pub status to perception_plan module
	mNetStatusNaviMode.header.time_stamp = xtime_microseconds();
	mNetStatusNaviMode.header.message_type = cngicuvc::messages::MessageType::NET_STATUS_NAVI_MODE;
	mNetStatusNaviMode.header.seq++;
	mNetStatusNaviMode.control_mode = (cngicuvc::messages::NetStatusAndNavigateMode::controlMode)mAutoMode;
	mNetStatusNaviMode.net_state = (cngicuvc::messages::NetStatusAndNavigateMode::netState)mNetConnected;
	mNetStatusNaviMode.MissionCount = mMissionCount;
	mNetStatusNaviMode.speed_limit = speed_limit_g * 0.1;
	mNetStatusNaviMode.start_id_flag = start_id_flag_g;
	mNetStatusNaviMode.select_x = select_x_g;
	mNetStatusNaviMode.select_y = select_y_g;
	mNetStatusNaviMode.select_count = select_count_g;
	// int size_header = (int)sizeof(mNetStatusNaviMode.header);
	// int size_control_mode = (int)sizeof(mNetStatusNaviMode.control_mode);
	// int size_state = (int)sizeof(mNetStatusNaviMode.net_state);
	// int size_MissionCount = (int)sizeof(mNetStatusNaviMode.MissionCount);
	// int size_speed = (int)sizeof(mNetStatusNaviMode.speed_limit);
	// int size_data = size_control_mode + size_state + size_MissionCount + size_speed;
	mSnd_msg1.re_data(&mNetStatusNaviMode.control_mode, sizeof(mNetStatusNaviMode) - sizeof(mNetStatusNaviMode.header));
	// if(mAutoMode>0 && mAutoMode<6)
	int num_send = publisher.send_pack(&mNetStatusNaviMode.header, sizeof(mNetStatusNaviMode.header), &mSnd_msg1);
	g_Logger.LogEvent(2, "HMI_module.cpp", "publish a piece of status message!");
	//if (mSendSpeedCtl == 2)
	//{
	HMItoOCU_vehiclestatus();
		// HMItoOCU_mileageFeedbackInfo();
		//mSendSpeedCtl = 0;
	//}
	//mSendSpeedCtl++;

	#endif
}

void HMIModule::task1_collect_state()
{
	// dnet_msg_t tmp_msg;
	static int MonitorStatus = 0;
	uint32_t len;
	cngicuvc::messages::Header header;
	cngicuvc::messages::LocatorData locator_data;

	MonitorStatus++;
	if (MonitorStatus > 50)
	{
		MonitorStatus = 50;
		// printf("Monitor_module has been exited!\n");
		memset(&mModuleStatus, 0, sizeof(mModuleStatus));
	}
	mWaitInsInfoTimes++;
	if (mWaitInsInfoTimes > 20)
	{
		mWaitInsInfoTimes = 20;
		mInsInfoIsActive = false;

		//给上装载荷发送本机时间以及非零其他值
		mWeaponloadData.longitude = 0x5a5a5a5a;
		mWeaponloadData.latitude = 0x5a5a5a5a;
		mWeaponloadData.altitude = 0x5a5a;
		mWeaponloadData.active_flag = 0x00;
		mWeaponloadData.heading = 0x5a5a;
		mWeaponloadData.velocity = 0x5a5a;

		time_t t;
		struct tm *lt;
		time(&t);			//获取Unix时间戳。
		lt = localtime(&t); //转为时间结构。

		mWeaponloadData.year = lt->tm_year + 1900;
		mWeaponloadData.month = lt->tm_mon + 1;
		mWeaponloadData.day = lt->tm_mday;
		mWeaponloadData.hour = lt->tm_hour;
		mWeaponloadData.minute = lt->tm_min;
		mWeaponloadData.second = lt->tm_sec;
		mWeaponloadData.reserved2 = 0;
		len = sizeof(mWeaponloadData) - 8;
		mWeaponloadData.crcdata = UCCMPCalcChecksum((uint8_t *)&mWeaponloadData.type_id, len);
		// printf("%d年%d月%d日  %d时%d分%d秒\n",lt->tm_year+1900, lt->tm_mon+1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
	}

	int recv_size = subscriber.recv_pack(&header, sizeof(header), mMsgData2);
	if (recv_size < 1)
		return;

	// dnet_msg_t tmp_head(&header, sizeof(header));
	mMsgHead2.re_data(&header, sizeof(header));
	ModuleStatus *moduleStatus = NULL;

	// printf("recv_size = %d! HEAD=%d\n", recv_size, (int)header.message_type);
	time_t t;
	struct tm *lt;
	static int TestFreq = 0;
	// time (&t);                   //获取Unix时间戳。
	// lt = localtime (&t);         //转为时间结构。

	double locatorSpeed = 0.0, longitude = 0.0, latitude = 0.0;
	unsigned short GPS_state = 0;
	float temp_yaw = 0.0, speed = 0.0;
	switch (header.message_type)
	{
	case cngicuvc::messages::MessageType::LOCATOR_DATA:
		// printf("HMI locator data timestamp = %lld\n", header.time_stamp);
		// mLocatorDataRaw.set_pack(&mMsgHead2, &mMsgData2);
		// memcpy(&locator_data_msg + size_header, msg_data.data(), msg_data.size());

		mInsInfoIsActive = true;
		mWaitInsInfoTimes = 0;

		locker.lock();
		// memcpy(&locator_data.wc_x, mMsgData2.data(), mMsgData2.size());
		memcpy(&g_locator_data_msg.wc_x, mMsgData2.data(), mMsgData2.size());
		longitude = g_locator_data_msg.longitude * RAD_TO_DEG;
		latitude = g_locator_data_msg.latitude * RAD_TO_DEG;
		//if(longitude == 0 | latitude ==0)
			//std::abort();

		GPS_state = g_locator_data_msg.GPS_state;
		//cout<<longitude<<" "<<latitude<<endl;
		mWeaponloadData.longitude = g_locator_data_msg.longitude * 1e+6 * RAD_TO_DEG;
		mWeaponloadData.latitude = g_locator_data_msg.latitude * 1e+6 * RAD_TO_DEG;
		mWeaponloadData.altitude = g_locator_data_msg.altitude;
		// if (GPS_state == 1)
		// {
		// 	g_locator_data_msg.GPS_valid = 0;
		// 	g_locator_data_msg.Time_valid = 0;
		// }
		mWeaponloadData.active_flag = (g_locator_data_msg.GPS_valid << 0) |
										(g_locator_data_msg.Time_valid << 1) |
										(g_locator_data_msg.Yaw_valid << 2) |
										(g_locator_data_msg.Speed_valid << 3);
		temp_yaw = g_locator_data_msg.yaw * RAD_TO_DEG;
		if (temp_yaw > 180)
			mWeaponloadData.heading = (temp_yaw - 360.0) * 100;
		else
			mWeaponloadData.heading = temp_yaw * 100;

		mWeaponloadData.velocity = g_locator_data_msg.velocity_all * 10 * 3.6;
		speed = g_locator_data_msg.velocity_all;

		mWeaponloadData.year = g_locator_data_msg.year;
		mWeaponloadData.month = g_locator_data_msg.month;
		mWeaponloadData.day = g_locator_data_msg.day;
		mWeaponloadData.hour = g_locator_data_msg.hour;
		mWeaponloadData.minute = g_locator_data_msg.min;
		mWeaponloadData.second = g_locator_data_msg.sec;
		mWeaponloadData.reserved2 = 0;
		len = sizeof(mWeaponloadData) - 8;
		mWeaponloadData.crcdata = UCCMPCalcChecksum((uint8_t *)&mWeaponloadData.type_id, len);

		INSbversion = g_locator_data_msg.bversion;;
		INSmversion = g_locator_data_msg.mversion;
		INSlversion = g_locator_data_msg.lversion;
		INSvyear = g_locator_data_msg.ver_year;
		INSvmonth = g_locator_data_msg.ver_month;
		INSvday = g_locator_data_msg.ver_day;
		INSvcheck = g_locator_data_msg.ver_check;
		InsMileage = g_locator_data_msg.mileage;
		// printf("INS V %d.%d.%d/%d年%d月%d日 \n", INSbversion,INSmversion,INSlversion,INSvyear,INSvmonth,INSvday);
		// cout<<"INSvcheck "<<(int)INSvcheck<<endl;
		/*
		cout << "locator_data.longitude" << g_locator_data_msg.longitude*RAD_TO_DEG <<endl;
		cout << "locator_data.latitude" << g_locator_data_msg.latitude*RAD_TO_DEG<<endl;
		cout << "g_locator_data_msg.altitude: " << g_locator_data_msg.altitude<< endl;
		cout << "InsInfo.Yaw: " << g_locator_data_msg.yaw*RAD_TO_DEG << endl;
		cout << "InsInfo.Speed_valid: " << g_locator_data_msg.velocity_all << "km/h" << endl;
		printf("%d年%d月%d日  %d时%d分%d秒\n",g_locator_data_msg.year,
												g_locator_data_msg.month,
												g_locator_data_msg.day,
												g_locator_data_msg.hour,
												g_locator_data_msg.min,
												g_locator_data_msg.sec);
		*/
		locker.unlock();
		/*
		cout << "send longitude" << mWeaponloadData.longitude <<endl;
		cout << "send latitude" << mWeaponloadData.latitude <<endl;
		cout << "send altitude: " << mWeaponloadData.altitude << endl;
		cout << "send active_flag: " << mWeaponloadData.active_flag<< endl;
		cout << "send Yaw: " << mWeaponloadData.heading << endl;
		cout << "send Speed_valid: " << mWeaponloadData.velocity << endl << endl << endl;
		*/
		// g_locator_data_msg.header.time_stamp = xtime_microseconds();
		time(&t);
		lt = localtime(&t);

		// fprintf(mLocatorFilePtr, "longitude %.7f latitude %.7f GPS_state %d temp_yaw %f speed %f m/s time_stamp %lld ",	longitude,
		// 																									latitude,
		// 																									GPS_state,
		// 																									temp_yaw,
		// 																									speed,
		// 																									header.time_stamp);
		// fprintf (mLocatorFilePtr, "%d/%d/%d %d:%d:%d\n",lt->tm_year+1900,
		// 												lt->tm_mon+1,
		// 												lt->tm_mday,
		// 												lt->tm_hour,
		// 												lt->tm_min,
		// 												lt->tm_sec);
		fflush(mLocatorFilePtr);
		g_locator_data_msg.header = header;

		/*
					if((TestFreq++)%20 == 0)
						printf("longitude:%.7f  latitude:%.7f \n", longitude, latitude);
		*/
		break;
	case cngicuvc::messages::MessageType::PlanResultType: // PLAN发送的跟踪偏差
		mPlannerReturnRaw.set_pack(&mMsgHead2, &mMsgData2);
		// printf("PLANNER_RETURNED_VALUE timestamp = %lld\n", header.time_stamp);
		break;
	case cngicuvc::messages::MessageType::PLANNER_RETURNED_VALUE: // PLAN发送的跟踪偏差
		memcpy(&plantoHMIdata.planresult, mMsgData2.data(), mMsgData2.size());
		TotalRoadPoints = plantoHMIdata.total_points_num;
		PresentPointsIndex = plantoHMIdata.present_points_index;
		PercentageRoda = (float)PresentPointsIndex/(float)TotalRoadPoints * 100;
		// cout<<"TotalRoadPoints "<<TotalRoadPoints<<" PresentPointsIndex "<<PresentPointsIndex<<" PercentageRoda "<<PercentageRoda<<" %"<<endl;
		// printf("PLANNER_RETURNED_VALUE timestamp = %lld\n", header.time_stamp);
		break;
	case cngicuvc::messages::MessageType::DESIRED_SPEED_CURV:
		memcpy(&mPlatformData.trans_vel, mMsgData2.data(), mMsgData2.size());
		DesiredSpeed = static_cast<uint32_t>(mPlatformData.trans_vel);
		DesiredCurv =  static_cast<int32_t>(mPlatformData.curvature);
		// cout<<"DesiredCurv "<<DesiredCurv<<" DesiredSpeed "<<DesiredSpeed<<endl;
		break;
	case cngicuvc::messages::MessageType::MONITOR_SEND_TO_HMI: //监控模块发送给HMI模块状态
		// recv module status and deal with
		// printf("MONITOR_SEND_TO_HMI timestamp = %lld\n", header.time_stamp);
		MonitorStatus = 0;
		moduleStatus = (ModuleStatus *)mMsgData2.data();

		locker1.lock();
		mCtrlSystemStatus = (unsigned short)moduleStatus->Bit_module_status;
		locker1.unlock();

		if (!(mModuleStatus.Bit_module_status == moduleStatus->Bit_module_status))
		{
			printf("Monitor_module is working!\n");
			memcpy(&mModuleStatus, moduleStatus, sizeof(mModuleStatus));
			Decode_status(moduleStatus);
		}
		break;

	case cngicuvc::messages::MessageType::PLATFORM_SEND_TO_HMI: //操控权信息
		memcpy(&priority_msg.Priority, mMsgData2.data(), mMsgData2.size());
		mPriority = priority_msg.Priority;
		Interven = priority_msg.interven_flag;
		// printf("mPriority = %d\n",mPriority);
		// printf("Interven = %d\n",Interven);
		break;
	case cngicuvc::messages::MessageType::MileageInfo:
		memcpy(&mMileageFeedbackInfo.mileage, mMsgData2.data(), sizeof(mMileageFeedbackInfo));
		// printf("data record:%d %d %d %d %d\n", mMileageFeedbackInfo.mileage,
		// 		mMileageFeedbackInfo.working_time_total, mMileageFeedbackInfo.working_time_power,
		// 		mMileageFeedbackInfo.working_time_generation, mMileageFeedbackInfo.working_time_load);
		flag_MileageFeedbackInfo = true;
		break;

	default:
		break;
	}
}

void HMIModule::Decode_status(ModuleStatus *moduleStatus)
{
	//用于解析模块状态
	printf("##################################################\n");

	if (moduleStatus->PlatformHeartBeat_status != 0xff)
	{
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<7);	
		printf("platform_steering_module has been exited!\n");
	}
	else
	{
		NavigationSystemStatus = NavigationSystemStatus |(1<<7);	
		printf("platform_steering_module is working!\n");
	}

	if (moduleStatus->HMIHeartBeat_status != 0xff)
	{
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<0);	
		printf("HMI_module has been exited!\n");
	}
	else
	{
		NavigationSystemStatus = NavigationSystemStatus | (1<<0);	
		printf("HMI_module is working!\n");
	}

	if (moduleStatus->XWGIHeartBeat_status != 0xff)
	{
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<3);	
		printf("XWGI_module has been exited!\n");
	}
	else
	{
		NavigationSystemStatus = NavigationSystemStatus | (1<<3);	
		printf("XWGI_module is working!\n");
	}
	if (moduleStatus->PlanHeartBeat_status != 0xff)
	{
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<5);	
		printf("Plan_module has been exited!\n");
	}
	else
	{
		NavigationSystemStatus = NavigationSystemStatus | (1<<5);	
		printf("Plan_module is working!\n");
	}
	if (moduleStatus->PerceptionProHeartBeat_status == 0)
	{
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<1);	
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<2);	
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<8);	
		printf("PerceptionPro_module has been exited & radar lost!\n");
	}
	else if(moduleStatus->PerceptionProHeartBeat_status == 0xff)
	{
		NavigationSystemStatus = NavigationSystemStatus | (1<<1);	
		NavigationSystemStatus = NavigationSystemStatus | (1<<2);
		NavigationSystemStatus = NavigationSystemStatus | (1<<8);
		printf("PerceptionPro_module is working!\n");
	}else if(moduleStatus->PerceptionProHeartBeat_status == 0xee){
		NavigationSystemStatus = NavigationSystemStatus | (1<<1);	
		NavigationSystemStatus = NavigationSystemStatus | (1<<2);
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<8);	
		printf("Lost Radar data!\n");
	}

	if (moduleStatus->ControlHeartBeat_status != 0xff)
	{
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<6);	
		printf("Control_module has been exited!\n");
	}
	else
	{
		NavigationSystemStatus = NavigationSystemStatus | (1<<6);	
		printf("Control_module is working!\n");
	}

	if (moduleStatus->LOG_GISHeartBeat_status != 0xff)
	{
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<4);	
		printf("LogGis_module has been exited!\n");
	}
	else
	{
		NavigationSystemStatus = NavigationSystemStatus | (1<<4);	
		printf("LogGis_module is working!\n");
	}
	if (moduleStatus->SutengHeartBeat_status != 0xff)
	{
		NavigationSystemStatus = NavigationSystemStatus & ~(1<<9);	
		printf("Situation_module has been exited!\n");
	}
	else
	{
		NavigationSystemStatus = NavigationSystemStatus | (1<<9);	
		printf("Situation_module is working!\n");
	}

	cout<<"######### NavigationSystemStatus "<<static_cast<int>(NavigationSystemStatus)<<" #########"<<endl;
	printf("\n");
}

HMIModule::HMIModule()
{
	onInit();
	mSitTime.start();
	g_Logger.LogEvent(3, "HMI_module.cpp", "The HMIModule object is created.");
}

HMIModule::~HMIModule()
{
	close(mServerFd);
	g_Logger.LogEvent(3, "HMI_module.cpp", "The HMIModule object is destroyed.");
}

void HMIModule::onInit()
{

	flag_MileageFeedbackInfo = false;
	memset(&g_locator_data_msg, 0, sizeof(g_locator_data_msg));

	subscriber.sock_init(DNET_SUB, 100);
	subscriber.sock_addr((char *)ADDR_PPC_STATE_IPC, false);
	subscriber.sock_addr((char *)ADDR_LOCATOR_DRIVER_IPC, false);
	subscriber.sock_addr((char *)ADDR_MODULE_STATUS_IPC, false);
	subscriber.sock_addr((char *)ADDR_PLATFROM_TO_HMI_IPC, false);
	subscriber.sock_addr((char *)ADDR_PLANRESULT_IPC, false);
	subscriber.sock_addr((char *)ADDR_SPEED_CURV_TO_HMI_IPC, false);

	// send to plan
	publisher.sock_init(DNET_PUB, 100);
	publisher.sock_addr((char *)ADDR_MISSION_PATH_IPC, true); //发给plan，没必要绑定两个地址 。
	publisher.sock_addr((char *)ADDR_NETSTATUS_NAVIMODE_IPC, true);
	/*INSalignment pub*/
	mINSalignment.sock_init(DNET_PUB, 100);
	mINSalignment.sock_addr((char *)ADDR_INSALIGNMENT_PUB_IPC, true);
#if 0
/***************原来浙大模块使用TCP****收到后还要转发给plan*******现在不用***************/
	//persontracking_pub sock_init(lzd)
	persontracking_pub.sock_init(DNET_PUB, 100);
	persontracking_pub.sock_addr((char *)ADDR_PERSON_TRACKING_IPC, true);

//PersonTracking sock_init
	mSock_PersonTracking.sock_init(DNET_PAIR, 10);
	mSock_PersonTracking.sock_addr((char *)PERSONTRACKING_TCP, true);
/******************************************************************************/
#else
	mSock_PersonTracking.sock_init(DNET_SUB, 10);
	mSock_PersonTracking.sock_addr((char *)ADDR_PERSON_TRACKING_IPC, false);
#endif

	// situation enhanement
	mSituation_sub.sock_init(DNET_SUB, 10);
	mSituation_sub.sock_addr((char *)ADDR_SITUATION_ENHANCEMENT_IPC, false);

	mMissionIndex = -1;
	mCtrlSystemStatus = 0;
	mHeartBeatNumFromOCU = 0;
	mHeartBeatNumToOCU = 0;
	mStartBeat = false;
	mPointNum = 0;
	mOCUmark = 0;
	num_rece_byte = 0;
	num_send_byte = 0;
	mTempPointnum = 0;
	mSepMissionNumber = 1;
	pre_navmode = -1;
	mderatedflag = 0;
	mcoopflag = 0;
	mMissionCount = 0;
	mRecvPathFlag = 0;
	mPriority = 0;
	Interven = 0;
	mfirstFrame = false;

	mode_sum = 0xff;
	/********add by lh**************/
	mOCUtogetherFlag = 0;
	mOCU1ReceivedTime = 0;
	mOCU2ReceivedTime = 0;

	mProtableSendSpeedCtl = 0;
	mRemoteSendSpeedCtl = 0;
	mSendSpeedCtl_NoCtr = 0;
	mSendSpeedCtl = 0;

	INSbversion = 0;
	INSmversion = 0;
	INSlversion = 0;
	INSvyear = 0;
	INSvmonth = 0;
	INSvday = 0;
	INSvcheck = 0;

	InsMileage = 0.0;

	PathPlanStatus = 0;

	situation_flag = 0;

	TotalRoadPoints = 0;
	PresentPointsIndex = 0;
	PercentageRoda = 0;
	DesiredSpeed = 0;
	DesiredCurv = 0;

	memset(&SituationalFrame, 0, sizeof(SituationalFrame));
	/*******************************/
	memset(&mPersonTracking, 0, sizeof(mPersonTracking));

	time_t t;
	struct tm *lt;
	time(&t);			//获取Unix时间戳。
	lt = localtime(&t); //转为时间结构。
	// fprintf (mModFilePtr, "%d/%d/%d %d:%d:%d\n",lt->tm_year+1900, lt->tm_mon+1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);            //输出结果
	char temp[256];
	sprintf(temp, "%d-%d %d:%d.txt", lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min);

	string loggerFile = "../logs/given_global_path/given_global_path ";
	string tempdeletpath = "../logs/given_global_path/";
	deleteFile(tempdeletpath);

	string loggerData = "";
	loggerData = temp;
	loggerFile = loggerFile + loggerData;

	string loggerFileMode = "../logs/given_module/given_module ";
	string loggerDataMode = "";
	loggerDataMode = temp;
	loggerFileMode = loggerFileMode + loggerDataMode;
	tempdeletpath = "../logs/given_module/";
	deleteFile(tempdeletpath);


	string loggerFileLocator = "../logs/given_loctordata/given_loctordata ";
	string loggerDataLocator = "";
	loggerDataLocator = temp;
	loggerFileLocator = loggerFileLocator + loggerDataLocator;
	tempdeletpath = "../logs/given_loctordata/";
	deleteFile(tempdeletpath);

	string loggerFileLocatorSend = "../logs/send_loctordata/send_loctordata ";
	string loggerDataLocatorSend = "";
	loggerDataLocatorSend = temp;
	loggerFileLocatorSend = loggerFileLocatorSend + loggerDataLocatorSend;
	tempdeletpath = "../logs/send_loctordata/";
	deleteFile(tempdeletpath);
	
	string loggerFileTrackingDeviationSend = "../logs/tracking_deviation/tracking_deviation ";
	string loggerFileMileageInfoSend = "../logs/mileage_info/mileage_info ";
	string loggerDataTrackingDeviationSend = "";
	loggerDataTrackingDeviationSend = temp;
	loggerFileTrackingDeviationSend = loggerFileTrackingDeviationSend + loggerDataTrackingDeviationSend;
	tempdeletpath = "../logs/tracking_deviation/";
	deleteFile(tempdeletpath);

	tempdeletpath = "../logs/HMI/";
	deleteFile(tempdeletpath);
	
	// add file
	string _test_ = "../data";
	if (access(_test_.c_str(), 0) == -1)
		mkdir(_test_.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
	string test_1 = "../logs/given_global_path";
	if (access(test_1.c_str(), 0) == -1)
		mkdir(test_1.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
	string test_2 = "../logs/given_module";
	if (access(test_2.c_str(), 0) == -1)
		mkdir(test_2.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
	string test_3 = "../logs/given_loctordata";
	if (access(test_3.c_str(), 0) == -1)
		mkdir(test_3.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
	string test_4 = "../logs/send_loctordata";
	if (access(test_4.c_str(), 0) == -1)
		mkdir(test_4.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
	string test_5 = "../logs/tracking_deviation";
	if (access(test_5.c_str(), 0) == -1)
		mkdir(test_5.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);

	char cloggerFile[256];
	strcpy(cloggerFile, loggerFile.c_str());
	char cloggerFileMode[256];
	strcpy(cloggerFileMode, loggerFileMode.c_str());
	char cloggerFileLocator[256];
	strcpy(cloggerFileLocator, loggerFileLocator.c_str());
	char cloggerFileLocatorSend[256];
	strcpy(cloggerFileLocatorSend, loggerFileLocatorSend.c_str());
	char cloggerFileTrackingDeviationSend[256];
	strcpy(cloggerFileTrackingDeviationSend, loggerFileTrackingDeviationSend.c_str());

	char cloggerFileMileageInfoSend[256];
	strcpy(cloggerFileMileageInfoSend, loggerFileMileageInfoSend.c_str());

	mFilePtr = fopen(cloggerFile, "w");
	mModFilePtr = fopen(cloggerFileMode, "w");
	mLocatorFilePtr = fopen(cloggerFileLocator, "w");
	mLocatorFileSendPtr = fopen(cloggerFileLocatorSend, "w");
	mTrackingDeviationFileSendPtr = fopen(cloggerFileTrackingDeviationSend, "w");
	mMileageFilePtr = fopen(cloggerFileMileageInfoSend, "w");

	// mFilePtr = fopen("../data/given_global_path.txt", "w");
	// mModFilePtr = fopen("../data/given_module.txt", "w");
	// mLocatorFilePtr = fopen("../data/given_loctordata.txt", "w");

	mOrigin = convertLatLonToXY(CONF_ORIGIN_LATITUDE, CONF_ORIGIN_LONGITUDE, 0.0, 0.0);

	mSinSize = sizeof(struct sockaddr_in);

	// set sockaddr_in
	bzero(&(mServerSocketAddr.sin_zero), sizeof(struct sockaddr_in));
	mServerSocketAddr.sin_family = AF_INET;
	mServerSocketAddr.sin_port = htons(CONF_VEHICLE_COM_PORT_NUMBER);
	mServerSocketAddr.sin_addr.s_addr = inet_addr(CONF_VEHICLE_IP_ADDRESS.c_str()); // htonl(INADDR_ANY);
	bzero(&(mServerSocketAddr.sin_zero), 8);

	// set sockaddr_in
	bzero(&(mProtableOCUSockAddr.sin_zero), sizeof(struct sockaddr_in));
	mProtableOCUSockAddr.sin_family = AF_INET;
	mProtableOCUSockAddr.sin_port = htons(CONF_OCU1_PORT_NUMBER);
	mProtableOCUSockAddr.sin_addr.s_addr = inet_addr(CONF_OCU1_IP_ADDRESS.c_str()); // htonl(INADDR_ANY);

	//set sockaddr_in
	bzero(&(mDataLoggerSockAddr.sin_zero), sizeof(struct sockaddr_in));
	mDataLoggerSockAddr.sin_family = AF_INET;
	mDataLoggerSockAddr.sin_port = htons(CONF_DATALOGGER_PORT_NUMBER);
	mDataLoggerSockAddr.sin_addr.s_addr = inet_addr(CONF_DATALOGGER_IP_ADDRESS.c_str()); // htonl(INADDR_ANY);



	// bzero(&(mProtableOCUSockAddr.sin_zero), 8);

	//    int tmpOCUhandle = 0;

	//    tmpOCUhandle = socket(AF_INET, SOCK_DGRAM, 0);
	// if (bind(tmpOCUhandle, (struct sockaddr *)&mProtableOCUSockAddr, sizeof(mProtableOCUSockAddr )) == -1)
	//{
	//    //close(mServerFd);
	////			int tmp = 1;
	////			setsockopt(mServerFd, SOL_SOCKET, SO_REUSEADDR, &tmp, sizeof(int));
	////			g_Logger.LogEvent(5, "HMI_module.cpp", "Bind socket connection error.");
	//    std::cout << "***********OCU bind socket failed!********" <<std::endl;
	//}
	// else
	//{
	////			mNetConnected = 1;
	////			g_Logger.LogEvent(3, "HMI_module.cpp", "Bind socket connection succeed.");
	//    //break;
	//    std::cout << "*********** bind socket succeed! *********" <<std::endl;
	//}

	// set sockaddr_in
	bzero(&(mRemotelyOCUSockAddr.sin_zero), sizeof(struct sockaddr_in));
	mRemotelyOCUSockAddr.sin_family = AF_INET;
	mRemotelyOCUSockAddr.sin_port = htons(CONF_OCU2_PORT_NUMBER);
	mRemotelyOCUSockAddr.sin_addr.s_addr = inet_addr(CONF_OCU2_IP_ADDRESS.c_str()); // htonl(INADDR_ANY);

	bzero(&(mRemotelyOCUSockAddrSec.sin_zero), sizeof(struct sockaddr_in));
	mRemotelyOCUSockAddrSec.sin_family = AF_INET;
	mRemotelyOCUSockAddrSec.sin_port = htons(CONF_OCU3_PORT_NUMBER);
	mRemotelyOCUSockAddrSec.sin_addr.s_addr = inet_addr(CONF_OCU3_IP_ADDRESS.c_str()); // htonl(INADDR_ANY);
	cout<<"3 号席位IP "<<CONF_OCU2_IP_ADDRESS<<endl;
	cout<<"4 号席位IP "<<CONF_OCU3_IP_ADDRESS<<endl;

	// send heart beat
	mHeartBeat.sock_init(DNET_PUB, 100);
	mHeartBeat.sock_addr((char *)ADDR_HEART_BEAT_IPC, false);
	mHeart_data.status = 0xff;
	mModuleStatus = {0};

	mInsInfoIsActive = false;
	mWaitInsInfoTimes = 0;

	// test
	memset(descriptor, 0, sizeof(descriptor));

	mNetConnected = 0;
	setUpConnection();
	recv_count = 0;
	mReConnect = false;
	SituationConnect();

	// add by yanyx
	if ((mWeaponSocket = socket(AF_INET, SOCK_DGRAM, 0)) == -1)
		std::cout << "Setup mWeaponSocket error." << std::endl;

	struct sockaddr_in WeaponSocketaddr;
	// bzero(&(WeaponSocketaddr.sin_zero), sizeof(struct sockaddr_in));
	WeaponSocketaddr.sin_family = AF_INET;
	WeaponSocketaddr.sin_port = htons(10012);
	WeaponSocketaddr.sin_addr.s_addr = inet_addr(CONF_VEHICLE_IP_ADDRESS.c_str()); // htonl(INADDR_ANY);

	bzero(&(mSituationAddr.sin_zero), sizeof(struct sockaddr_in));
	mSituationAddr.sin_family = AF_INET;
    mSituationAddr.sin_port = htons(38000);
    mSituationAddr.sin_addr.s_addr = inet_addr("192.1.2.23");

	int tmp = 1;
	setsockopt(mWeaponSocket, SOL_SOCKET, SO_REUSEADDR, &tmp, sizeof(int));

	if (bind(mWeaponSocket, (struct sockaddr *)&WeaponSocketaddr, sizeof(struct sockaddr)) == -1)
	{
		std::cout << "bind mWeaponSocket failed!" << std::endl;
		std::cout << "\n" << std::endl;
	}

	nav_stop_flag = false;
	record_path_flag = false;
	NavigationSystemStatus = 0xffff;
}

bool HMIModule::GetAllFiles(const std::string& dir_in, std::vector<std::string>& files){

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



void HMIModule::deleteFile(string& path){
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


void HMIModule::setUpConnection()
{
	// setup socket connection
	if ((mServerFd = socket(AF_INET, SOCK_DGRAM, 0)) == -1)
		g_Logger.LogEvent(5, "HMI_module.cpp", "Setup socket connection error.");
	else
	{
		int tmp =1;
		setsockopt(mServerFd, SOL_SOCKET, SO_REUSEADDR, &tmp, sizeof(int));
		g_Logger.LogEvent(3, "HMI_module.cpp", "Setup socket connection succeed.");
		timeval timeout = {3,0};
		int ret = setsockopt(mServerFd, SOL_SOCKET, SO_RCVTIMEO, (const char*)&timeout, sizeof(timeout));
		if(ret==-1){
			cout<<"set up socket recv time error!"<<endl;
		}

		if (bind(mServerFd, (struct sockaddr *)&mServerSocketAddr, sizeof(struct sockaddr)) == -1)
		{
			// close(mServerFd);
			//int tmp = 1;
			//setsockopt(mServerFd, SOL_SOCKET, SO_REUSEADDR, &tmp, sizeof(int));
			g_Logger.LogEvent(5, "HMI_module.cpp", "Bind socket connection error.");
			std::cout << "bind socket failed!" <<std::endl;
		}
		else
		{
			mNetConnected = 1;
			g_Logger.LogEvent(3, "HMI_module.cpp", "Bind socket connection succeed.");
			// break;
			std::cout << "bind socket succeed!" << std::endl;
		}
	}
	dnet_msleep(100);
}

/**
 * Helper for getting current time in seconds as a double
 */
double HMIModule::getDoubleTime()
{
	struct timeval time;
	gettimeofday(&time, NULL);
	return time.tv_sec + time.tv_usec * 1e-6;
}

common::CoordPose<common::WCoord> HMIModule::convertLatLonToXY(double latitude, double longitude, double e0, double n0)
{
	common::CoordPose<common::WCoord> result;
	double WGS84_ECCENTRICITY = (double)0.0818192;
	double WGS84_EQUATORIAL_RADIUS = (double)6378.137;
	double k0 = (double)0.9996;

	int Zone = (int)(longitude / 6) + 1;
	int lonBase = Zone * 6 - 3;

	double vPhi = (double)(1 / sqrt(1 - pow(WGS84_ECCENTRICITY * sin(latitude * M_PI / 180.0), 2)));
	double A = (double)((longitude - lonBase) * M_PI / 180.0 * cos(latitude * M_PI / 180.0));
	double sPhi = (double)((1 - pow(WGS84_ECCENTRICITY, 2) / 4.0 - 3 * pow(WGS84_ECCENTRICITY, 4) / 64.0 - 5 * pow(WGS84_ECCENTRICITY, 6) / 256.0) * latitude * M_PI / 180.0 - (3 * pow(WGS84_ECCENTRICITY, 2) / 8.0 + 3 * pow(WGS84_ECCENTRICITY, 4) / 32.0 + 45 * pow(WGS84_ECCENTRICITY, 6) / 1024.0) * sin(2 * latitude * M_PI / 180.0) + (15 * pow(WGS84_ECCENTRICITY, 4) / 256.0 + 45 * pow(WGS84_ECCENTRICITY, 6) / 256.0) * sin(4 * latitude * M_PI / 180.0) - (35 * pow(WGS84_ECCENTRICITY, 6) / 3072.0) * sin(6 * latitude * M_PI / 180.0));
	double T = (double)(pow(tan(latitude * M_PI / 180.0), 2));
	double C = (double)((pow(WGS84_ECCENTRICITY, 2) / (1 - pow(WGS84_ECCENTRICITY, 2))) * pow(cos(latitude * M_PI / 180.0), 2));
	//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!result.x to up, result.y to up
	result.y = (double)((k0 * WGS84_EQUATORIAL_RADIUS * vPhi * (A + (1 - T + C) * pow(A, 3) / 6.0 + (5 - 18 * T + pow(T, 2)) * pow(A, 5) / 120.0)) * 1000 - e0);
	result.x = (double)((k0 * WGS84_EQUATORIAL_RADIUS * (sPhi + vPhi * tan(latitude * M_PI / 180.0) * (pow(A, 2) / 2 + (5 - T + 9 * C + 4 * C * C) * pow(A, 4) / 24.0 + (61 - 58 * T + T * T) * pow(A, 6) / 720.0))) * 1000 - n0);
	return result;
}

void HMIModule::send_heartBeatData()
{

	// mHeart_header.time_stamp = xtime_microseconds();
	mHeart_header.time_stamp = getCurrentTime();//xtime_microseconds();
	mHeart_header.seq++;
	mHeart_header.message_type = cngicuvc::messages::MessageType::HMI_HEART_BEAT;

	dnet_msg_t send_msg2((void *)&mHeart_data, sizeof(mHeart_data));
	int num_send = mHeartBeat.send_pack((void *)&mHeart_header, sizeof(mHeart_header), &send_msg2);
	// printf("mHeart_data.status = 0x%x %d\n",mHeart_data.status,num_send);
}

/// return how many ms
long long int HMIModule::getCurrentTime()
{
	struct timeval tv;
	gettimeofday(&tv, NULL);
	return tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

void HMIModule::get_threadID(pthread_t *threadID)
{
	for (int i = 0; i < 5; i++)
	{
		threadID[i] = descriptor[i];
	}
}

void HMIModule::check_threadStatus(int threadnum, int kill_ret)
{
	unsigned char a = 1;
	if (kill_ret)
	{
		a = ~(a << threadnum);
		mHeart_data.status &= a;
	}
	else
	{
		mHeart_data.status |= 1 << threadnum;
	}
	// std::cout << "status = 0x" << hex << (int)mHeart_data.status << std::endl;
}

void HMIModule::task2_Recv_PersonTracking()
{

	int recv_size = mSock_PersonTracking.recv_pack(&mPersonTracking.header, sizeof(mPersonTracking.header), mMsgData4);
	if (recv_size > 0)
	{
		switch (mPersonTracking.header.message_type)
		{
		case cngicuvc::messages::MessageType::PERSON_TRACKING:
#if 0
		printf("%d\n",persontracking_pub.send_pack((void *)&mPersonTracking.header, sizeof(mPersonTracking.header), &mMsgData4));
		locker2.lock();
		memcpy(&mPersonTracking.position_x, mMsgData4.data(), sizeof(mPersonTracking) - sizeof(mPersonTracking.header));
		locker2.unlock();
#endif
			memcpy(&mPersonTracking.position_x, mMsgData4.data(), sizeof(mPersonTracking) - sizeof(mPersonTracking.header));

			break;
		}
	}
}

//向武器载荷上报GPS信息
void HMIModule::task3_send_weaponload()
{
	int num_send_byte = 0;
	int GPS_state = 0;
	struct sockaddr_in DstAddr;
	socklen_t addrSize = sizeof(struct sockaddr_in);

	bzero(&DstAddr, addrSize);
	DstAddr.sin_family = AF_INET;
	DstAddr.sin_port = htons(10101);
	DstAddr.sin_addr.s_addr = inet_addr("192.1.2.101"); // htonl(INADDR_ANY);

	int sendlen = sizeof(mWeaponloadData);

	locker.lock();
	memcpy(mSendBuf_weapon, &mWeaponloadData, sendlen);
	GPS_state = g_locator_data_msg.GPS_state;
	locker.unlock();

	// if (GPS_state < 1)
	// 	return;

	if ((num_send_byte = sendto(mWeaponSocket, mSendBuf_weapon, sendlen, 0, (struct sockaddr *)&DstAddr, addrSize)) == -1)
	{
		g_Logger.LogEvent(4, "HMI_module.cpp", "send weaponload gps message failed.");
		return;
	}//else{
		//cout<<num_send_byte<<endl;
	//}
}

// CRC算法
uint32_t UCCMPCalcChecksum(uint8_t *buffer, uint32_t len)
{
	uint32_t i = 0;
	uint32_t checksum = 0;

	if (buffer != NULL)
	{
		for (i = 0; i < len; i++)
			checksum += buffer[i];
		checksum = ~(checksum & 0xffffffff) + 1;
	}
	return (checksum & 0xffffffff);
}

void HMIModule::task4_send_Situation()
{
	HMItoVideo_SituationEnhancement();
}

void HMIModule::HMItoOCU_mileageFeedbackInfo()
{
	// Feedback the vehicle's mileage

	unsigned char a_version = 2;
	unsigned char xx_version = 4;
	unsigned char yy_sersion = 0;
	unsigned char year = 25;
	unsigned char month = 4;
	unsigned char day = 15;

	if (!flag_MileageFeedbackInfo)
	{
		return;
	}
	u_char check_sum = 0;

	MileageResponseFrame res_frame;
	res_frame.head = 0xffee;
	res_frame.type = 0x1133;
	res_frame.length = 0x32;

	memset(mSendBuf, 0, sizeof(mSendBuf));
	memcpy(&mSendBuf, &res_frame, 5);

	u_int32_t mileage = (u_int32_t)(mMileageFeedbackInfo.mileage);
	// printf("%d\n",mileage);
	memcpy(&mSendBuf[5], &mileage, 4);
	uint32_t time_total = (u_int32_t)(mMileageFeedbackInfo.working_time_total);
	// printf("%d\n",time_total);
	memcpy(&mSendBuf[9], &time_total, 4);

	uint32_t time_engine = (u_int32_t)(mMileageFeedbackInfo.working_time_power);
	// printf("%d\n",time_engine);
	memcpy(&mSendBuf[13], &time_engine, 4);

	uint32_t time_generator = (u_int32_t)(mMileageFeedbackInfo.working_time_generation);
	// printf("%d\n",time_generator);
	memcpy(&mSendBuf[17], &time_generator, 4);

	uint32_t time_load = (u_int32_t)(mMileageFeedbackInfo.working_time_load);
	// printf("mileage=%d time_total=%d time_engine=%d time_generator=%d time_load=%d\n", mileage, time_total, time_engine, time_generator, time_load);
	memcpy(&mSendBuf[21], &time_load, 4);

	// To be determined
	uint64_t version_imu = 0;
	uint64_t version_navigation = 0;
	uint64_t version_reserved = 0;
	//memcpy(&mSendBuf[25], &version_imu, 8);
	//memcpy(&mSendBuf[33], &version_navigation, 8);
	//memcpy(&mSendBuf[41], &version_reserved, 8);

	if((int)INSvcheck == 0){
		INSbversion = 88;
	}
	memcpy(&mSendBuf[25], &INSbversion, 1);
	memcpy(&mSendBuf[26], &INSmversion, 1);
	memcpy(&mSendBuf[27], &INSlversion, 1);
	memcpy(&mSendBuf[28], &INSvyear, 1);
	memcpy(&mSendBuf[29], &INSvmonth, 1);
	memcpy(&mSendBuf[30], &INSvday, 1);	

	unsigned char blank = 0;
	memcpy(&mSendBuf[31], &blank, 1);
	memcpy(&mSendBuf[32], &blank, 1);

	memcpy(&mSendBuf[33], &a_version, 1);
	memcpy(&mSendBuf[34], &xx_version, 1);
	memcpy(&mSendBuf[35], &yy_sersion, 1);
	memcpy(&mSendBuf[36], &year, 1);
	memcpy(&mSendBuf[37], &month, 1);
	memcpy(&mSendBuf[38], &day, 1);

	// printf("NAV V %d.%d.%d/%d年%d月%d日 \n", a_version,xx_version,yy_sersion,year,month,day);
	// printf("INS V %d.%d.%d/%d年%d月%d日 \n", INSbversion,INSmversion,INSlversion,INSvyear,INSvmonth,INSvday);

	//    time_t t;
	//    struct tm *lt;
	//    time (&t);                      //获取Unix时间戳。
	//    lt = localtime (&t);         //转为时间结构。
	//    //locator_data_msg.header.time_stamp = xtime_microseconds();
	//    fprintf(mMileageFilePtr, "mileage %d time_total %d time_engine %d time_generator %d time_load %d\n", mileage, time_total,time_engine,time_generator,time_load);
	//    fprintf (mMileageFilePtr, "%d/%d/%d %d:%d:%d\n",lt->tm_year+1900, lt->tm_mon+1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
	//    fflush(mMileageFilePtr);

	check_sum = 0;
	for (int i = 0; i < 49; i++)
		check_sum += mSendBuf[i];
	check_sum = check_sum & 0xff;
	res_frame.check_sum = check_sum;
	mSendBuf[49] = check_sum;
	if ((num_send_byte = sendto(mServerFd, mSendBuf, 50, 0, (struct sockaddr *)&mClientSocketAddr_temp, mSinSize)) == -1)
		g_Logger.LogEvent(4, "HMI_module.cpp", "send a piece of vehicle mileage message failed!");

	flag_MileageFeedbackInfo = false;
}

// Recursively delete all the file in the directory.
bool HMIModule::rm_dir(std::string dir_full_path)
{
	DIR *dirp = opendir(dir_full_path.c_str());
	if (!dirp)
	{
		return false;
	}
	struct dirent *dir;
	struct stat st;
	while ((dir = readdir(dirp)) != NULL)
	{
		if (strcmp(dir->d_name, ".") == 0 || strcmp(dir->d_name, "..") == 0)
		{
			continue;
		}
		std::string sub_path = dir_full_path + '/' + dir->d_name;
		if (lstat(sub_path.c_str(), &st) == -1)
		{
			// Log("rm_dir:lstat ",sub_path," error");
			continue;
		}
		if (S_ISDIR(st.st_mode))
		{
			if (rm_dir(sub_path) == -1) // 如果是目录文件，递归删除
			{
				closedir(dirp);
				return false;
			}
			rmdir(sub_path.c_str());
		}
		else if (S_ISREG(st.st_mode))
		{
			unlink(sub_path.c_str()); // 如果是普通文件，则unlink
		}
		else
		{
			// Log("rm_dir:st_mode ",sub_path," error");
			continue;
		}
	}
	if (rmdir(dir_full_path.c_str()) == -1) // delete dir itself.
	{
		closedir(dirp);
		return false;
	}
	closedir(dirp);
	return true;
}

// Remove files or dirs
bool HMIModule::Remove(std::string file_name)
{
	std::string file_path = file_name;
	struct stat st;
	if (lstat(file_path.c_str(), &st) == -1)
	{
		return false;
	}
	if (S_ISREG(st.st_mode))
	{
		if (unlink(file_path.c_str()) == -1)
		{
			return false;
		}
	}
	else if (S_ISDIR(st.st_mode))
	{
		if (file_name == "." || file_name == "..")
		{
			return false;
		}
		if (rm_dir(file_path) == -1) // delete all the files in dir.
		{
			return false;
		}
	}
	return true;
}

} // namespace cngicuvc
