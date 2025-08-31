/*Edit by Yanyx,2019.5.30
 * 版本信息：
 *     Date       Author         Version       Description
 *	5.30			lb							根据布尔 mAllModuleIsActive 给platform发急停指令
 *	5.30 		lh
 */
#include "monitor_module.h"


MonitorModule::MonitorModule(/* args */)
{
    //用于socket初始化
    onInit();
}

MonitorModule::~MonitorModule()
{
}
int64_t pretime = 0;
//recv data
void MonitorModule::task0RecvPackage()
{  
    cngicuvc::messages::Header tmp_head;
    //dnet_msg_t tmp_msg;
    //timerStart();
    // mPlatformHeartBeat++; 
    // mHMIHeartBeat++;
    // mXWGIHeartBeat++;
    // // mPlanControlHeartBeat++;
    // mPerceptionProHeartBeat++;
    // mSituationHeartBeat++;

    // mPlanHeartBeat++;
    // mControlHeartBeat++;
    // mLogGisHeartBeat++;

    // printf("mPlatformHeartBeat = %d\n",mPlatformHeartBeat);
    // printf("mPerceptionProHeartBeat = %d\n",mPerceptionProHeartBeat);
    // printf("mSituationHeartBeat = %d\n",mSituationHeartBeat);
    // printf("mControlHeartBeat = %d\n",mControlHeartBeat);
    // printf("mPlanHeartBeat = %d\n",mPlanHeartBeat);
    // printf("mXWGIHeartBeat = %d\n",mXWGIHeartBeat);
    // printf("mLogGisHeartBeat = %d\n",mLogGisHeartBeat);
    
    timeval tm;

    memset(&tmp_head, 0, sizeof(tmp_head));
    int recv_size = sub_sock.recv_pack(&tmp_head,sizeof(tmp_head),mMsgData0); 
    mHeart_data = (cngicuvc::messages::HeartBeat *)mMsgData0.data();

    if(recv_size > 0)
	{
		locker.lock();
		//处理数据
		switch (tmp_head.message_type)
		{
            case cngicuvc::messages::MessageType::HMI_HEART_BEAT:        
		        mHMIHeartBeat = 0;
		        // printf("HMI thread status :%d\n",mHeart_data->status);
                gettimeofday(&tm, NULL);
                recv_hmi_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;
		        mModuleStatus.HMIHeartBeat_status = mHeart_data->status;
		        break;

            case cngicuvc::messages::MessageType::PERCEPTION_HEART_BEAT:        
		        mPerceptionProHeartBeat = 0;
		        // printf("perception thread status :%d\n",mHeart_data->status);
                gettimeofday(&tm, NULL);
                recv_perception_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;
		        mModuleStatus.PerceptionProHeartBeat_status = mHeart_data->status;
		        break;

            case cngicuvc::messages::MessageType::XWGI_HEART_BEAT:        
		        mXWGIHeartBeat = 0;
		        // printf("XWGI thread status :%d\n",mHeart_data->status);
                gettimeofday(&tm, NULL);
                recv_ins_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;
		        mModuleStatus.XWGIHeartBeat_status = mHeart_data->status;
		        break;

            // case cngicuvc::messages::MessageType::PLANCONTROL_HEART_BEAT:        
		    //     mPlanControlHeartBeat = 0;
		    //     //printf("decision thread status :%d\n",mHeart_data->status);
		    //     mModuleStatus.PlanControlHeartBeat_status = mHeart_data->status;
		    //     break;

            case cngicuvc::messages::MessageType::PLAN_HEART_BEAT:        
		        mPlanHeartBeat = 0;
		        // printf("plan thread status :%d\n",mHeart_data->status);
                gettimeofday(&tm, NULL);
                recv_plan_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;
		        mModuleStatus.PlanHeartBeat_status = mHeart_data->status;
		        break;

            case cngicuvc::messages::MessageType::CONTROL_HEART_BEAT:        
		        mControlHeartBeat = 0;
		        // printf("control thread status :%d\n",mHeart_data->status);
                gettimeofday(&tm, NULL);
                recv_control_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;
		        mModuleStatus.ControlHeartBeat_status = mHeart_data->status;
		        break;

		    case cngicuvc::messages::MessageType::PALTFORM_STEERING_HEART_BEAT:           
		        mPlatformHeartBeat = 0;
		        // printf("platform_sterring thread status :%d\n",mHeart_data->status);
                gettimeofday(&tm, NULL);
                recv_platform_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;
		        mModuleStatus.PlatformHeartBeat_status = mHeart_data->status;
		        break;

            case cngicuvc::messages::MessageType::LOG_GIS_HEART_BEAT:           
		        mLogGisHeartBeat = 0;
		        // printf("platform_sterring thread status :%d\n",mHeart_data->status);
                gettimeofday(&tm, NULL);
                recv_gis_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;
		        mModuleStatus.LOG_GISHeartBeat_status = mHeart_data->status;
		        break;

            case cngicuvc::messages::MessageType::SITUATION_HEART_BEAT:           
		        mSituationHeartBeat = 0;
		        // printf("platform_sterring thread status :%d\n",mHeart_data->status);
                gettimeofday(&tm, NULL);
                recv_situation_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;
		        mModuleStatus.SutengHeartBeat_status = mHeart_data->status;
		        break;
		    default:
		        break;
		}
	}
	mModuleStatus.Bit_module_status = 0xffff;//1111 1111 1111 1111
    // 0 HMI 1 感知 2 loggis 3 定位 4 控制 5 规划  6 radar 7 底盘控制 
    gettimeofday(&tm, NULL);
    uint64_t now_time = tm.tv_sec * 1e3 + tm.tv_usec * 1e-3;

    if((now_time - recv_hmi_time) > TIMEOUT_VALUE){
        mModuleStatus.HMIHeartBeat_status = 0;
        mModuleStatus.Bit_module_status &= ~(1<<0);//0000 0001 //1111 1110
    }    

    if((now_time - recv_perception_time) >TIMEOUT_VALUE){
        mModuleStatus.PerceptionProHeartBeat_status = 0;
        mModuleStatus.Bit_module_status &= ~(1<<1); //0000 0010 // 1111 1101
    }
 
     if((now_time - recv_gis_time)>TIMEOUT_VALUE){
        mModuleStatus.LOG_GISHeartBeat_status = 0;
        mModuleStatus.Bit_module_status &= ~(1<<2);
    }

    if((now_time - recv_ins_time)>TIMEOUT_VALUE){
        mModuleStatus.XWGIHeartBeat_status = 0;
        mModuleStatus.Bit_module_status &= ~(1<<3);//0000 1000
    }

    if((now_time - recv_control_time)>TIMEOUT_VALUE){
        mModuleStatus.ControlHeartBeat_status = 0;
        mModuleStatus.Bit_module_status &= ~(1<<4);//yuhuachao
    }

    if((now_time - recv_plan_time)>TIMEOUT_VALUE){
        mModuleStatus.PlanHeartBeat_status = 0;
        mModuleStatus.Bit_module_status &= ~(1<<5);//axy
    } 

    if(mModuleStatus.PerceptionProHeartBeat_status == 0xee){ //毫米波废了
        mModuleStatus.Bit_module_status &= ~(1<<6);
    }
     
    if((now_time - recv_platform_time)>TIMEOUT_VALUE){
        mModuleStatus.PlatformHeartBeat_status = 0;
        mModuleStatus.Bit_module_status &= ~(1<<7);
    }

    if((now_time - recv_situation_time)>TIMEOUT_VALUE){
        mModuleStatus.SutengHeartBeat_status = 0;
        mModuleStatus.Bit_module_status &= ~(1<<8);
    } 
    
    if(history_module_status_ != mModuleStatus.Bit_module_status && 
        mModuleStatus.Bit_module_status != 0xffff){
        history_module_status_ = mModuleStatus.Bit_module_status;
        std::bitset<16> x(mModuleStatus.Bit_module_status);
        if(((mModuleStatus.Bit_module_status) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "HMI_module has been exited!"); 
		    printf("HMI_module has been exited!\n");
        }
        if(((mModuleStatus.Bit_module_status >> 1) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "PerceptionPro_module has been exited!"); 
            printf("PerceptionPro_module exited or no \033[1;31mLidar data!\n\033[0m");
        }
        if(((mModuleStatus.Bit_module_status >> 2) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "loggis_module has been exited!");  
		    printf("loggis_module has been exited!\n");
        }
        if(((mModuleStatus.Bit_module_status >> 3) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "XWGI_module has been exited!"); 
		    printf("InsInfo_module has been exited!\n");
        }
        if(((mModuleStatus.Bit_module_status >> 4) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "Control_module has been exited");
            printf("Control_module has been exited!\n");
        }
        if(((mModuleStatus.Bit_module_status >> 5) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "Plan_module has been exited!"); 
		    printf("Plan_module has been exited!\n");
        }
        if(((mModuleStatus.Bit_module_status >> 6) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "Radar_module has been exited!"); 
            printf("Radar_module has been exited \n");
        }
        if(((mModuleStatus.Bit_module_status >> 7) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "platform_steering_module has been exited!");  
		    printf("platform_module has been exited!\n");
        }
        if(((mModuleStatus.Bit_module_status >> 8) & 1) == 0){
            g_Logger.LogEvent(5, "monitor_main.cpp", "situtaion_module has been exited!");  
		    printf("situtaion_module has been exited!\n");
        }       
    }
    locker.unlock();

	timeval tmx;
	gettimeofday(&tmx, NULL);
	int64_t nowtime = tmx.tv_sec * 1e3 + tmx.tv_usec * 1e-3;
	float freq = 1/((nowtime - pretime) * 1e-3);
	pretime = nowtime;
	// cout<<"status check : "<<freq<<" Hz"<<endl;
    // dnet_msleepx(10);
    usleep(1000);
}

void MonitorModule::AllModuleIsActive()
{
    locker.lock();
    mAllModuleIsActive = ((mModuleStatus.HMIHeartBeat_status==0xff)&&
                    (mModuleStatus.PlatformHeartBeat_status==0xff) &&
                    (mModuleStatus.XWGIHeartBeat_status==0xff) &&
		            (mModuleStatus.PerceptionProHeartBeat_status!=0) &&
                    (mModuleStatus.PlanHeartBeat_status==0xff))&&
                    (mModuleStatus.ControlHeartBeat_status==0xff) && 
                    (mModuleStatus.LOG_GISHeartBeat_status==0xff);

    // 20220224 当只有感知模块退出时 mAllModuleIsActive 发2 ，用于 platform部分依据避障还是不避障来判断是否给底盘发速度
    if( (mModuleStatus.HMIHeartBeat_status==0xff)&&
        (mModuleStatus.PlatformHeartBeat_status==0xff)&&
        (mModuleStatus.XWGIHeartBeat_status==0xff)&&
        (mModuleStatus.PlanHeartBeat_status==0xff)&&
        (mModuleStatus.ControlHeartBeat_status==0xff)&& 
        (mModuleStatus.LOG_GISHeartBeat_status==0xff)&&
        (mModuleStatus.PerceptionProHeartBeat_status==0)){
        mAllModuleIsActive = 2;
    }         

    if( (mModuleStatus.HMIHeartBeat_status==0xff)&&
        (mModuleStatus.PlatformHeartBeat_status==0xff)&&
        (mModuleStatus.XWGIHeartBeat_status==0xff)&&
        (mModuleStatus.PlanHeartBeat_status==0xff)&&
        (mModuleStatus.ControlHeartBeat_status==0xff)&& 
        (mModuleStatus.LOG_GISHeartBeat_status==0xff)&&
        (mModuleStatus.PerceptionProHeartBeat_status==0xee)){
        mAllModuleIsActive = 3;
    }              
    
    locker.unlock();
}

void MonitorModule::task1SendPackage()
{
    cngicuvc::messages::Header Header;
    Header.message_type = cngicuvc::messages::MessageType::MONITOR_SEND_TO_PLATFORM;
    Header.seq++;
    
    AllModuleIsActive(); 
	/*    
    if(mAllModuleIsActive)   
        printf("mAllModuleIsActive == true \n");
    else 
        printf("mAllModuleIsActive == false \n");
	*/
    mMsgData2.re_data((void*)&mAllModuleIsActive,sizeof(mAllModuleIsActive));
    pub_sock1.send_pack((void*)&Header,sizeof(Header),&mMsgData2);
    
    
    locker.lock();
    mHeader.message_type = cngicuvc::messages::MessageType::MONITOR_SEND_TO_HMI;
	mHeader.seq++;    

	//dnet_msg_t snddata((void*)&mModuleStatus,sizeof(mModuleStatus));
    mMsgData1.re_data((void*)&mModuleStatus,sizeof(mModuleStatus));
	//send heart beat	
	pub_sock.send_pack((void*)&mHeader,sizeof(mHeader),&mMsgData1);
	// printf("Bit_module_status = 0x%x\n",mModuleStatus.Bit_module_status);
    
    locker.unlock();

    dnet_msleepx(100);
}

//第一个线程用于接收数据
void MonitorModule::task0_loop()
{
	is_stopped[0] = false;	
	while (!is_stopping[0])
	{
		task0RecvPackage();
	}	
	is_stopped[0] = true;
}

//send data
void MonitorModule::task1_loop()
{
    is_stopped[1] = false;	
	while (!is_stopping[1])
	{
		task1SendPackage();
	}	
	is_stopped[1] = true;
}

int MonitorModule::onInit()
{
    //初始化通信对象
    sub_sock.sock_init(DNET_SUB,100);   //SUB 订阅只收不发
    sub_sock.sock_addr((char*)ADDR_HEART_BEAT_IPC,true);//1的一方采用bind 

    pub_sock.sock_init(DNET_PUB,10);
    pub_sock.sock_addr((char*)ADDR_MODULE_STATUS_IPC,true); //发送给HMI模块

    pub_sock1.sock_init(DNET_PUB,10);
    pub_sock1.sock_addr((char*)ADDR_STOP_CONTROL_IPC,true); //发送给platform模块

    mPlatformHeartBeat = 0; 
    mHMIHeartBeat = 0;
    mPerceptionProHeartBeat = 0;
    mXWGIHeartBeat = 0;
    // mPlanControlHeartBeat = 0;

    mPlanHeartBeat=0;
    mControlHeartBeat=0;
    history_module_status_ = 0xff;
    mModuleStatus.Bit_module_status = 0xff;
    return 0;
}
