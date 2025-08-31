/**
 * \brief A module that receives the control from  following controller, and send it
 *  to the chassis controller by Ethernet.
 * \author ZBSu
 * data	    Author  	Version    Description
 * 5.23		Liubin  				1.更改接收上层数据超时响应中还会发送速度的bug，待上车测试 mUpModuleHasExit表示上层模块状态
 * 5.30		Lb						接受 monitor 模块发送的 mAllModuleIsActive 变量 急停
 * 7.09		Lb						如果要单独对该模块进行调试，直接更改xml文件中 CONF_PLATFORM_DEBUG_MODE 变量值为1即可，测试速度曲率在 speed and cur test
 * 7.19		Lb 						去掉 未接收到控制模块数据就发送急停命令 的功能
 * 8.14		Lb						去掉接收监控模块的sendto函数，在初始化中识别模式并初始化mAllModuleIsActive					变量
 */
#include "platform_steering_module.h"
#include "common++/global_logger.h"
#include <string.h>
#include "common/globalvariables.h"
#include <time.h>

typedef boost::tokenizer<boost::char_separator<char> > tokenizer;

template<class type>
static type stringToNum(const string& str) {
	istringstream iss(str);
	type num;
	iss >> num;
	return num;
}

namespace cngicuvc
{
    PlatformSteeringModule::PlatformSteeringModule() : kMileageFile{"../../data/mileage.txt"}, kMileageBackupFile{"../../data/mileageBackup.txt"}, current_speed{0}
    {
        onInit();
        g_Logger.LogEvent(1, "platform_steering_module.cpp", "A PlatformSteeringModule is created.");
    }

    PlatformSteeringModule::~PlatformSteeringModule()
    {
        logFileOut.close();
        platformStatusRecord.close();
        g_Logger.LogEvent(1, "platform_steering_module.cpp", "The PlatformSteeringModule is destroyed.");
        cout << "\033[1;31mlogFileOut is close\n\033[0m";
    }

    void PlatformSteeringModule::onInit()
    {
        flagRemoteControl = false;
        flagVehilceStatus = false;
        mConnected = false;
        // TODO
        while (!mConnected)
        {
            mNetConnected = 0;
            setUpConnection();
        }
        // set sockaddr_in
        // memset(&mServerSockaddr,0,sizeof(mServerSockaddr)); //数据初始化--清零
        bzero(&mServerSockaddr, sizeof(struct sockaddr_in));

        mServerSockaddr.sin_family = AF_INET;
        mServerSockaddr.sin_port = htons(CONF_CANNET_PORT_NUMBER);                   //sendport:8021 recvport:10021
        mServerSockaddr.sin_addr.s_addr = inet_addr(CONF_CANNET_IP_ADDRESS.c_str()); //服务器(chassis controller)IP地址

        subscriber.sock_init(DNET_SUB, 10);
        subscriber.sock_addr((char *)ADDR_AUTOCONTROL_COMMAND_IPC, false);

        subscriber1.sock_init(DNET_SUB, 10);
        subscriber1.sock_addr((char *)ADDR_STOP_CONTROL_IPC, false);
        subscriber1.sock_addr((char *)ADDR_LOCATOR_DRIVER_IPC, false);

        if (subscriber1.sock_addr((char *)ADDR_GISINFO_IPC, false))
            std::cout << "socket addr ok" << std::endl;

        mPubscriber.sock_init(DNET_PUB, 10);
        mPubscriber.sock_addr((char *)ADDR_PLATFORM_DATA_IPC, true);

        mPubToHMI.sock_init(DNET_PUB, 10);
        mPubToHMI.sock_addr((char *)ADDR_PLATFROM_TO_HMI_IPC, true);

        mPubSpeedCurvToHMI.sock_init(DNET_PUB, 10);
        mPubSpeedCurvToHMI.sock_addr((char *)ADDR_SPEED_CURV_TO_HMI_IPC, true);

        // send heart beat
        mHeartBeat.sock_init(DNET_PUB, 100);
        mHeartBeat.sock_addr((char *)ADDR_HEART_BEAT_IPC, false);
        mHeart_data.status = 0xff;
        memset(descriptor, 0, sizeof(descriptor));

        mPlatformSteeringCommand.trans_vel = 0.0;
        mPlatformSteeringCommand.curvature = 0.0;

        if (CONF_PLATFORM_DEBUG_MODE)
        {
            mAllModuleIsActive = true;
        }
        else
            mAllModuleIsActive = false;

        time_t t;
        struct tm *lt;
        time(&t);           //获取Unix时间戳。
        lt = localtime(&t); //转为时间结构。
        //fprintf(mModFilePtr,"%d/%d/%d %d:%d:%d\n",lt->tm_year+1900, 
        //lt->tm_mon+1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);            
        //输出结果
        char temp[256];
        sprintf(temp, "%d-%d %d:%d.txt", lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min);

        string loggerFile = "../../data/Control_speed_cur/Control_speed_cur ";

        string _test_ = "../../data";
        if (access(_test_.c_str(), 0) == -1)
            mkdir(_test_.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
        string test_ = "../../data/Control_speed_cur";
        if (access(test_.c_str(), 0) == -1)
            mkdir(test_.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);

        string path  = test_ + "/";
        deleteFile(path);
        string loggerData = "";
        loggerData = temp;
        loggerFile = loggerFile + loggerData;

        char cloggerFile[256];
        strcpy(cloggerFile, loggerFile.c_str());

        mFilePtr = fopen(cloggerFile, "w");
        //mFilePtr = fopen("../../data/Control_speed_cur.txt", "w");
        //read last log
        last_mile = -1;

        //logFileOut.open(kMileageFile, std::ios::trunc);
        //logFileOut << last_mile ;
        //logFileOut.close();

        std::ifstream logFileIn(kMileageFile, std::ios::in);
        // std::vector<string> line_in;
        // if (logFileIn.is_open())
        // {
        //     std::string line;
        //     while (std::getline(logFileIn, line))
        //     {
        //         // std::cout << line << std::endl;
        //         line_in.push_back(line);
        //     }
        // }
        // logFileIn.close();

        mileage_total = 0;
        working_time_total = 0;
        working_time_engine = 0;
        working_time_generator = 0;
        working_time_load = 0;

        if(logFileIn.is_open()){
            boost::char_separator<char> sep_line { "\n" };
            std::stringstream buffer;
            buffer << logFileIn.rdbuf();
            std::string contents(buffer.str());
            tokenizer tok_line(contents, sep_line);
            std::vector<std::string> lines(tok_line.begin(), tok_line.end());
            int len_line_in = lines.size();

            for(int i=0; i<lines.size(); ++i){
                boost::char_separator<char> sep_blank {" "};
                tokenizer tok_part(lines[i], sep_blank);
                std::vector<std::string> data_part(tok_part.begin(), tok_part.end());       
                if(data_part.size() < 5 || data_part.size() > 5)
                    break;
                mileage_total = stringToNum<double>(data_part[0]) * 1000;
                working_time_total = stringToNum<double>(data_part[1]) * 100;
                working_time_engine = stringToNum<double>(data_part[2]) * 100;
                working_time_generator = stringToNum<double>(data_part[3]) * 100;
                working_time_load = stringToNum<double>(data_part[4]) * 100;
            }
            logFileIn.close();
        }


        //read backup data
        ReadMileageData_other();
        Remove(kMileageBackupFile);

        if((mileage_total < mileage_total_b) ||
            (working_time_total < working_time_total_b) ||
            (working_time_engine < working_time_engine_b) ||
            (working_time_generator < working_time_generator_b) ||
            (working_time_load < working_time_load_b)){
            
            mileage_total = mileage_total_b;
            working_time_total = working_time_total_b;
            working_time_engine = working_time_engine_b;
            working_time_generator = working_time_generator_b;
            working_time_load = working_time_load_b;
        }            


        // logFileOut.open(kMileageFile, std::ios::trunc);
        // logFileOut << last_mile ;
        // logFileOut.close();

        cout << "init data:" << fixed << setprecision(6) << mileage_total << " " << working_time_total << " " << working_time_engine << " " << working_time_generator << " " << working_time_load << endl;

        // mileage_total = last_mile;
        // working_time_total = 0;
        // working_time_engine = 0;
        // working_time_generator = 0;
        // working_time_load = 0;

        flag_generator = true;
        flag_load = true;
        flag_vehicle = true;
        flag_engine = true;

        IsActivatedCANNet = 0; // 0-不使能1-使能
        DrivingMode = 0;       // 0-待机 1-遥控驾驶 2-自主行驶3-值守
        SpeedLimit = 0;        // 0~60km/h
        GearMode = 0;
        SteeringAngleStatus = 0;   // 数据偏差-100 实际值范围-100~100 0~100：左转 -100~0：右转
        ThrottleBrakeStatus = 0;   // 数据偏差-100 实际值范围-100~100 0~100：油门 -100~0：制动
        IsOnlineRemoteControl = 0; // 0-255
        PlatformManeuveringStatus = 0;
        SpeedActual = 0;
        SystemVoltage = 0;
        BatterySOC = 0;
        OilRemaining = 0;
        BatteryCurrent = 0;
        GeneratorCurrent = 0;
        EngineSpeed = 0;
        IsActivatedHighVoltage = 0;
        PlatformFaultLevel = 0;
        IsNormalPlatformComponents = 0;
        PlatformControlMode = 0;
        IsOnlinePlatformStatus = 0;
        power_on_load = 0;
        Longitude = 0;
        Latitude = 0;
        Height = 0;
        Yaw = 0;
        Pitch = 0;
        Roll = 0;

		ErrorPartNum = 0;
		ErrorNum1 = 0;
		ErrorNum2 = 0;
		ErrorNum3 = 0;
		ErrorNum4 = 0;
		ErrorNum5 = 0;
		ErrorNum6 = 0;
		ErrorNum7 = 0;
		ErrorNum8 = 0;
		ErrorNum9 = 0;
		ErrorNum10 = 0;
		ErrorNum11 = 0;
		ErrorNum12 = 0;
		ErrorNum13 = 0;
        TempMaxBMS_ = 0;
    	TempMinBMS_ = 0;
        TempWaterAPU_ = 0;
        TempMotorAPU_ = 0;
        TempControllerAPU_ = 0;
        TempM1MCU_ = 0;
        TempM1ControllerMCU_ = 0;
        TempM2MCU_ = 0;
        TempM2ControllerMCU_ = 0;
        PressEnergyAccumulator_ = 0;
        PressBrake_ = 0;

        // temp
        ImuSpeed = 0;
        speed_path = "../../data/speed.txt";

        write_time = 0;

        down_grade_flag = 1;
		gis_status = 0;
        string dataPath = "../../data/PlatformStatus";
        if (access(dataPath.c_str(), 0) == -1)
            mkdir(dataPath.c_str(), S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);        
        CreateDataRecordFile();
        DeleteDataRecord();
    }

    void PlatformSteeringModule::ReadMileageData_other()
    {
        std::ifstream file(kMileageBackupFile);
        DataBackup mDataBackup;
        std::vector<DataBackup> value;

        mileage_total_b = 0;
        working_time_total_b = 0;
        working_time_engine_b = 0;
        working_time_generator_b = 0;
        working_time_load_b = 0;

        if(file.is_open()){
            boost::char_separator<char> sep_line { "\n" };
            std::stringstream buffer;
            buffer << file.rdbuf();
            std::string contents(buffer.str());
            tokenizer tok_line(contents, sep_line);
            std::vector<std::string> lines(tok_line.begin(), tok_line.end());
            int len_line_in = lines.size();        
            for(int i=0; i<len_line_in; ++i){
                boost::char_separator<char> sep_blank {" "};
                tokenizer tok_part(lines[i], sep_blank);
                std::vector<std::string> data_part(tok_part.begin(), tok_part.end());  
                if(data_part.size() < 5 || data_part.size() > 5){
                    break;
                }

                double mileage_total_t = stringToNum<double>(data_part[0]) * 1000;
                double working_time_total_t = stringToNum<double>(data_part[1]) * 100;
                double working_time_engine_t = stringToNum<double>(data_part[2]) * 100;
                double working_time_generator_t = stringToNum<double>(data_part[3]) * 100;
                double working_time_load_t = stringToNum<double>(data_part[4]) * 100;

                //如果下一行小于当前的，表明记录的有问题，跳出这个循环
                if((mileage_total_t < mileage_total_b) 
                    || (working_time_total_t < working_time_total_b)
                    || (working_time_engine_t < working_time_engine_b) 
                    || (working_time_generator_t < working_time_generator_b) 
                    || (working_time_load_t < working_time_load_b)){
                    break;
                }

                mileage_total_b = mileage_total_t;
                working_time_total_b = working_time_total_t;
                working_time_engine_b = working_time_engine_t;
                working_time_generator_b = working_time_generator_t;
                working_time_load_b = working_time_load_t;
            }

            file.close();
        }

        std::cout << "backup data:" << mileage_total << " " <<working_time_total
                  << " " << working_time_engine << " " << working_time_generator
                  << " " << working_time_load << std::endl;

        file.close();
    }

    void PlatformSteeringModule::CreateDataRecordFile()
    {
        // record data csv
        startDataRecord = getCurrentTime();
        time_t timep;
        struct tm *p;
        memset(nameDataRecord, 0, sizeof(nameDataRecord));
        time(&timep);                                                                                                                                        //获取从1970至今过了多少秒，存入time_t类型的timep
        p = localtime(&timep);                                                                                                                               //用localtime将秒数转化为struct tm结构体
        sprintf(nameDataRecord, "PlatformStatus%d%02d%02d%02d%02d%02d.csv", 1900 + p->tm_year, 1 + p->tm_mon, p->tm_mday, p->tm_hour, p->tm_min, p->tm_sec); //把格式化的时间写入字符数组

        DataRecordPath = "../../data/PlatformStatus/" + (string)nameDataRecord;
        platformStatusRecord.open(DataRecordPath, ios::app);
        platformStatusRecord << "Timestamp"<< ","<< "IsActivatedCANNet"<< ","<< "DrivingMode"<< ","<< "SpeedLimit" 
                             << ","<< "GearMode"<< ","<< "SteeringAngleStatus"<< ","<< "ThrottleBrakeStatus"
                             << ","<< "IsOnlineRemoteControl"<< ","<< "PlatformManeuveringStatus"
                             << ","<< "SpeedActual"<< ","<< "SystemVoltage"<< ","<< "BatterySOC"
                             << ","<< "OilRemaining"<< ","<< "BatteryCurrent"<< ","<< "GeneratorCurrent"
                             << ","<< "EngineSpeed"<< ","<< "IsActivatedHighVoltage"<< "," << "PlatformFaultLevel"
                             << ","<< "IsNormalPlatformComponents"<< ","<< "PlatformControlMode"
                             << ","<< "IsOnlinePlatformStatus"<< ","<< "IsOnlineLoad"<< ","<< "DesiredSpeed"
                             << ","<< "DesiredCur"<< ","<< "Longitude"<< ","<< "Latitude"<< ","<< "Height"<< ","<< "Yaw"
                             << ","<< "Pitch"<< ","<< "Roll"<< ","<< "mileage_total"<< ","<< "working_time_total"
                             << ","<< "working_time_engine"<< ","<< "working_time_generator"<< ","<< "working_time_load"
                             << ","<< "ErrorPartNum" << ","<< " ErrorNum1 " << ","<< " ErrorNum2 " << ","<< " ErrorNum3 " 
                             << ","<< " ErrorNum4 " << ","<< " ErrorNum5 " << ","<< " ErrorNum6 " << ","<< " ErrorNum7 " 
                             << ","<< " ErrorNum8 " << ","<< " ErrorNum9 " << ","<< " ErrorNum10 " << ","<<" ErrorNum11 " 
                             << ","<< " ErrorNum12 " << ","<< " ErrorNum13 " << ","<< "TempMaxBMS" << ","<< "TempMinBMS" 
                             << ","<< "TempWaterAPU" << ","<< "TempMotorAPU" << ","<< "TempControllerAPU" << ","<< "TempM1MCU"
                             << ","<< "TempM1ControllerMCU" << ","<< "TempM2MCU" << ","<< "TempM2ControllerMCU" 
                             << ","<< "PressEnergyAccumulator" << ","<< "PressBrake" <<endl;
        /*
        platformStatusRecord << "时间戳" << "," << "使能命令" << "," << "驾驶操控模式" << "," << "行驶限速"<<","<<
                                "档位"<<","<< "方向盘转角命令"<<","<<"油门制动命令"<<","<< "遥控指令计数器"<<","<<"平台机动状态"<<","<<
                                "车速"<<","<< "系统电压"<<","<<
                                "电池SOC"<<","<< "剩余油量"<<","<<
                                "电池电流"<<","<<"发电机电流"<<","<<
                                "发动机转速"<<","<<"高压上电状态"<<","<<
                                "平台状态等级"<<","<<"平台各部分状态"<<","<<
                                "平台控制权"<<","<<"平台状态计数器"<<","<<"期望车速"<<","<<"期望曲率"<<","<<
                                "经度"<<","<<"纬度"<<","<<
                                "高度"<<","<<"航向"<<","<<
                                "俯仰角"<<","<<"侧倾角"<<","<<"总里程"<<","<<"总上电时间"<<","<<"动力包工作时间"<<","<<"动力包发电时间"<<","<<"任务载荷工作时间"<<endl;
        */
        //dnet_msleep(100);
        platformStatusRecord.close();
    }

    void PlatformSteeringModule::setUpConnection()
    {
        // bzero(&mpeer,sizeof(mpeer));
        mpeer.sin_family = AF_INET;
        mpeer.sin_port = htons(CONF_VEHICLE2_COM_PORT_NUMBER); //
        mpeer.sin_addr.s_addr = htonl(INADDR_ANY); // inet_addr(CONF_VEHICLE2_IP_ADDRESS.c_str()); //
        // mpeer.sin_addr.s_addr = htonl(INADDR_ANY);//inaddr_any
        // mServerSockaddr.sin_port = htons(CONF_CANNET_PORT_NUMBER);//sendport:8021 recvport:10021
        // mServerSockaddr.sin_addr.s_addr = inet_addr(CONF_CANNET_IP_ADDRESS.c_str());//服务器(chassis
        // setup socket connection

        if ((mClientFd = socket(AF_INET, SOCK_DGRAM, 0)) == -1)
        {
            g_Logger.LogEvent(5, "error", "PlatformSteeringModule.cpp", "Setup socket connection error.");
            // exit(1);
        }

        // setnonblocking(mClientFd); //设置非阻塞
        mConnected = true; //????
        mNetConnected = 1;
        g_Logger.LogEvent(2, "Run", "PlatformSteeringModule.cpp", "Setup socket connection succeed.");

        if (bind(mClientFd, (struct sockaddr *)&mpeer, sizeof(struct sockaddr)) == -1)
        {
            g_Logger.LogEvent(5, "error", "PlatformSteeringModule.cpp", "Bind socket connection error.");
            printf("Bind socket connection error.\n");
            // exit(1);
        }
        g_Logger.LogEvent(2, "Run", "PlatformSteeringModule.cpp", "Bind socket connection succeed.");
        dnet_msleep(100);
    }

    //第一个线程用于接收数据
    void PlatformSteeringModule::task0_loop()
    {
        is_stopped[0] = false;
        // printf("线程1（ID：0x%x）退出。/n",(unsigned int)pthread_self());
        // printf("descrdescriptor 1 = %x\n",descriptor[0]);
        while (!is_stopping[0])
        {
            task0RecvPackage();
	        // task1SendCommandToChassis();
            dnet_msleepx(10);
        }
        is_stopped[0] = true;
    }

    //第二个线程用于SEND
    void PlatformSteeringModule::task1_loop()
    {
        mtimer.start();
        is_stopped[1] = false;
        long long int timepre = getCurrentTime();
        while (!is_stopping[1])
        {
            // std::cout << "task1 loop begin\n";
            send_heartBeatData();//axy
            // 精准控时
            int endtime = mtimer.elapse_ms();
            u_int need_delay_ms = FREQ_PLATFORMCONTRAL - endtime;
            long long int nowtime = getCurrentTime();
            printf("\033[40;33mPlatform_ctrl Heart Beart : %lf Hz \033[0m \n", 1. / (static_cast<double>(nowtime - timepre) * 1e-3));
            timepre = nowtime;
            // std::cout << "need sleep ================== : " << need_delay_ms << std::endl;
            dnet_msleep(need_delay_ms);
            mtimer.reset();
        }
        is_stopped[1] = true;
        fclose(mFilePtr);
    }

    //第三个线程用于接受底盘计算机反馈信息
    void PlatformSteeringModule::task2_loop()
    {
        start_time = getCurrentTime(); //开始时间
        is_stopped[2] = false;
        while (!is_stopping[2])
        {
            test2_recvPackage();
        }
        is_stopped[2] = true;
    }
    // 4
    void PlatformSteeringModule::task3_loop()
    {
        is_stopped[3] = false;
        while (!is_stopping[3])
        {
            test3_recvPackage();
            dnet_msleepx(10);
        }
        is_stopped[3] = true;
    }

    void PlatformSteeringModule::task4_loop()
    {
        is_stopped[4] = false;
        while (!is_stopping[4])
        {
            test4_dataRecord();
            dnet_msleepx(10 * 1000); // 10s
        }
        is_stopped[4] = true;
    }

    auto helper = [](std::filebuf &fb) -> int
    {
        class Helper : public std::filebuf
        {
        public:
            int handle() { return _M_file.fd();  }
        };
        return static_cast<Helper &>(fb).handle();
    };

    void PlatformSteeringModule::test4_dataRecord()
    {
        logFileOut.open(kMileageFile, std::ios::trunc);
        logFileOut << fixed << setprecision(6) << mileage_total / 1000.0 << " " << working_time_total / 100.0 << " " << working_time_engine / 100.0 << " "
                   << working_time_generator / 100.0 << " " << working_time_load / 100.0; // s
        fsync(helper(*logFileOut.rdbuf()));
        logFileOut.close();
        logFileBackupOut.open(kMileageBackupFile, std::ios::app|std::ios::out);
        logFileBackupOut << fixed << setprecision(6) << mileage_total / 1000.0 << " " << working_time_total / 100.0 << " " << working_time_engine / 100.0 << " "
                         << working_time_generator / 100.0 << " " << working_time_load / 100.0<<endl; // s
        fsync(helper(*logFileBackupOut.rdbuf()));
        logFileBackupOut.close();
    }

    void PlatformSteeringModule::task0RecvPackage()
    {
        cngicuvc::messages::Header header;

        int recv_size = subscriber.recv_pack(&header, sizeof(header), mMsgData1);
        if (recv_size < 1)
        {
            return;
        }

        dnet_msg_t tmp_head(&header, sizeof(header));
        switch (header.message_type)
        {
            case cngicuvc::messages::MessageType::PLATFORM_STEERING_COMMAND:
                // mControlCommandRaw.set_pack(&tmp_head, &mMsgData1);
                memcpy(&mPlatformSteeringCommand.trans_vel, mMsgData1.data(), mMsgData1.size());
                task1SendCommandToChassis();
                break;
            default:
                break;
        }
    }

    int64_t g_time = 0;
    void PlatformSteeringModule::task1SendCommandToChassis()
    {
        // dnet_msg_t msg_head, msg_data;
        // mMsgHead0.clear();
        // mMsgData0.clear();
        static uint64_t seq_check = 1;
        // int status = mControlCommandRaw.get_pack(mMsgHead0, mMsgData0);
        // if (mMsgData0.size() > 0)
        // {
        // memcpy(&mPlatformSteeringCommand.trans_vel, mMsgData0.data(), mMsgData0.size());
        // fprintf(mFilePtr, " recv control speed = %f, recv  cur = %f\n", mPlatformSteeringCommand.trans_vel, mPlatformSteeringCommand.curvature);
        // fprintf(mFilePtr, "\n");
        // fflush(mFilePtr);
        // printf("control speed = %f, cur = %f\n", mPlatformSteeringCommand.trans_vel, mPlatformSteeringCommand.curvature);
        // printf("set succeed!!\n");
        // }
        // cout <<"mAllModuleIsActive "<<mAllModuleIsActive << " " << down_grade_flag << " "<<gis_status<<endl;
        if (mAllModuleIsActive == 0 || (down_grade_flag != 0 && mAllModuleIsActive == 2)
			|| (gis_status == 7 && mAllModuleIsActive ==3) ) {
            /****************speed and cur test****************/
            mPlatformSteeringCommand.trans_vel = 0;
            mPlatformSteeringCommand.curvature = 0;
            /**************************************************/
            printf("One module has exited !!! set speed 0\n");
        }
        unsigned char check_sum = 0;
        short int speed = (int16_t)(mPlatformSteeringCommand.trans_vel * 100);

        // speed limit
        speed = speed > 6000 ? 6000:speed;
        speed = speed < -6000 ? -6000:speed;

        short int cur = (int16_t)(mPlatformSteeringCommand.curvature * 1e4);

        cur = cur > 20000 ? 20000:cur;
        cur = cur < -20000 ? -20000:cur;

        mPlatformToCannetData.header.message_type = cngicuvc::messages::MessageType::DESIRED_SPEED_CURV;
        mPlatformToCannetData.header.seq++;
        mPlatformToCannetData.header.time_stamp = xtime_microseconds();
        mPlatformToCannetData.trans_vel = speed;
        mPlatformToCannetData.curvature = cur;
        dnet_msg_t platSteerMsg;
        platSteerMsg.re_size(3 * sizeof(mPlatformToCannetData.trans_vel));
        memcpy(platSteerMsg.data(), &mPlatformToCannetData.trans_vel, 3 * sizeof(mPlatformToCannetData.trans_vel));
        mPubSpeedCurvToHMI.send_pack(&mPlatformToCannetData.header, sizeof(mPlatformToCannetData.header), &platSteerMsg);

        printf("\033[40;33m[info]:control speed = %f, cur = %f \033[0m \n", mPlatformSteeringCommand.trans_vel, mPlatformSteeringCommand.curvature);

        time_t t;
        struct tm *lt;
        time(&t);                                                                                                                       //获取Unix时间戳。
        lt = localtime(&t);                                                                                                             //转为时间结构。
        printf("%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);            //输出结果
        fprintf(mFilePtr, "%d/%d/%d %d:%d:%d\n", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec); //输出结果

        fprintf(mFilePtr, "control speed = %f, cur = %f\n", mPlatformSteeringCommand.trans_vel, mPlatformSteeringCommand.curvature);
        fprintf(mFilePtr, "\n");
        fflush(mFilePtr);

        memset(mSendBuffer, 0, sizeof(mSendBuffer));
        mSendBuffer[0] = 0xcc;
        mSendBuffer[1] = 0xff;
        mSendBuffer[2] = 0x11;
        mSendBuffer[3] = 0x00;
        mSendBuffer[4] = 0x0b;
        mSendBuffer[5] = 0x00; // reserved

        if(gis_status == 7){
            mSendBuffer[5] = 0x04;
        }else if(gis_status == 4){
            mSendBuffer[5] = 0x03;
        }else if(gis_status == 3){
            mSendBuffer[5] = 0x02;
        }else if(gis_status == 2){
            mSendBuffer[5] = 0x01;
        }

        mSendBuffer[6] = speed & 0xff;
        mSendBuffer[7] = (speed >> 8) & 0xff;
        mSendBuffer[8] = cur & 0xff;
        mSendBuffer[9] = (cur >> 8) & 0xff;
        for (int i = 0; i < 10; i++)
        {
            check_sum += mSendBuffer[i]; // adds byte by byte
        }
        check_sum = check_sum & 0xff;
        mSendBuffer[10] = check_sum;
        int num_send_byte = 0;

        if ((num_send_byte = sendto(mClientFd, mSendBuffer, 11, 0, (struct sockaddr *)&mServerSockaddr, sizeof(struct sockaddr))) < 0)
        {
            g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "Send command message failed.");
            printf("send failed!!\n");
        }

        timeval tm;
        gettimeofday(&tm ,NULL);
        int64_t nowtime = tm.tv_sec *1e3 + tm.tv_usec *1e-3;
        float freq = 1/((nowtime - g_time) *1e-3);
        g_time = nowtime;
        cout<<"PlatForm Control Freq: "<<round(freq)<<" Hz"<<endl;
        g_Logger.LogEvent(2, "PatrolPlatformSteering.cpp", "task 1 set speed = control speed!");
    }

    void PlatformSteeringModule::test2_recvPackage() {
        // dnet_msleepx(200);
        Priority mPriority;
        mCurrentTime = getDoubleTime();
        if (mCurrentTime - mReceivedTime > 2.0 && mStartBeat) // after 2 second
        {
            mNetConnected = 0;
            g_Logger.LogEvent(5, "PatrolPlatformSteering.cpp", "Lost with the platform.");
            printf("platform link disconnected!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n");
        }

        if (mNetConnected == 0)
        {
            close(mClientFd);
            setUpConnection();
            // usleep(1000);
            mStartBeat = false;
            printf("try to connect again!!!!!!!!!!!!!!!!!!!!!!!!!!!11\n");
        }

        mSinSize = sizeof(struct sockaddr_in);
        memset(mReceiveBuf, 0, sizeof(mReceiveBuf));
        int num_rece_byte = 0;

        if ((num_rece_byte = recvfrom(mClientFd, &mReceiveBuf, sizeof(mReceiveBuf), MSG_WAITALL, (struct sockaddr *)&mpeer, &mSinSize)) == -1)
        {
            g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "receive platform data failed.");
            printf("recv cannet data!\n");
            return;
        }
        else
        {
            g_Logger.LogEvent(2, "PatrolPlatformSteering.cpp", "receive platform data succeed.");

            if (mReceiveBuf[0] == 0xdd && mReceiveBuf[1] == 0xff) // Heart beat message
            {
		        long long int nowtime = getCurrentTime();
                float freq = 1;
                freq +=  1. / (static_cast<double>(nowtime - pretime) * 1e-3);
		        pretime = nowtime;

                mReceivedTime = getDoubleTime();
                mStartBeat = true;

                unsigned char nbytes = 0;
                memcpy(&nbytes, &mReceiveBuf[4], 1);

                if (nbytes != num_rece_byte){
                    g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "received AUTO message length is error.");
                    return;
                }
                unsigned check_sum = 0;
                for (int i = 0; i < nbytes - 1; i++)
                {
                    check_sum += mReceiveBuf[i];
                }
                check_sum = check_sum & 0xff;             // deal with overflow
                if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
                {
                    g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "check sum is wrong.");
                    return;
                }
                memcpy(&mPriority.Priority, &mReceiveBuf[5], 1);
                printf("Priority = %d\n", mPriority.Priority);

                // send car speed and cur to control module
                mPlatformSteeringData.header.message_type = cngicuvc::messages::MessageType::PLATFORM_STEERING_COMMAND;
                mPlatformSteeringData.header.seq++;
                mPlatformSteeringData.header.time_stamp = xtime_microseconds();

                short int speed = 0;
                memcpy(&speed, &mReceiveBuf[6], 2);
                //current_speed = (float32_t)speed / 10.0;

                // speed limit
                speed = speed > 1200 ? 1200:speed;
                speed = speed < 0 ? 0:speed;

                short int cur = 0;
                memcpy(&cur, &mReceiveBuf[8], 2);

                cur = cur > 20000 ? 20000:cur;
                cur = cur < -20000 ? -20000:cur;

                char  offset = 0;
                memcpy(&offset, &mReceiveBuf[10], 1);

                memcpy(&mPriority.interven_flag, &mReceiveBuf[11], 1);

                mPlatformSteeringData.trans_vel = (float32_t)speed / 10.0 - 60.0;
                mPlatformSteeringData.curvature = (float32_t)cur * 1e-4;
                mPlatformSteeringData.offset = (float32_t)offset - 100;
                // dnet_msg_t snddata(&mPlatformSteeringData.trans_vel,2*sizeof(mPlatformSteeringData.trans_vel));
				printf("\033[40;32m*************** offset : %f **************\033[0m\n", mPlatformSteeringData.offset  );

                if (mPlatformSteeringData.trans_vel != 0)
                {
                    fprintf(mFilePtr, "recv speed = %f, cur = %f\n", mPlatformSteeringData.trans_vel, mPlatformSteeringData.curvature);
                    fprintf(mFilePtr, "\n");
                    fflush(mFilePtr);
                    printf("\033[0;31mrecv speed = %f\033[0m\n", mPlatformSteeringData.trans_vel);
                    //printf("recv cur = %f\n", mPlatformSteeringData.curvature);
                }

				dnet_msg_t platSteerMsg;
                //mMsgData2.re_data(&mPlatformSteeringData.trans_vel, 3 * sizeof(mPlatformSteeringData.trans_vel));
                platSteerMsg.re_size(3 * sizeof(mPlatformSteeringData.trans_vel));
				memcpy(platSteerMsg.data(), &mPlatformSteeringData.trans_vel, 3 * sizeof(mPlatformSteeringData.trans_vel));

                mPubscriber.send_pack(&mPlatformSteeringData.header, sizeof(mPlatformSteeringData.header), &platSteerMsg);

                mPriority.PriorityHead.message_type = cngicuvc::messages::MessageType::PLATFORM_SEND_TO_HMI;
				dnet_msg_t platInfoMsg;
                platInfoMsg.re_size(2 * sizeof(mPriority.Priority));
                memcpy(platInfoMsg.data(), &mPriority.Priority, 2 * sizeof(mPriority.Priority));
                // mMsgData5.re_data(&mPriority.Priority, sizeof(mPriority.Priority));
                mPubToHMI.send_pack(&mPriority.PriorityHead, sizeof(mPriority.PriorityHead), &platInfoMsg);
		        printf("[INFO] Get chasis data freq: %f Hz\n",freq);
	        }

        if (mReceiveBuf[0] == 0xbb && mReceiveBuf[1] == 0xff)
        {
            if(mReceiveBuf[2] == 0x0a){
                printf("\033[40,33m recevive xxxxx   0x0a ####################\033[0m \n");
                /*
                总上电时间 uint32 系数100，单位小时，精确到0.01 车辆上电即累计时间
                动力包工作时间 uint32 系数100，单位小时，精确到0.01 车辆上电即累计时间
                动力包发电时间 uint32 系数100，单位小时，精确到0.01 累计动力包发电时间，即发电机电流绝对值大于1A的时间
                任务载荷工作时间 uint32 系数100，单位小时，精确到0.01 累计任务载荷上电时间，根据上电状态判断。
                */

                mStartTimeGenerator = getCurrentTime();
                mStartTimeGenerator = getCurrentTime();
                mStartTimeTemp = getCurrentTime();

                unsigned char nbytes = 0;
                memcpy(&nbytes, &mReceiveBuf[3], 1);

                if (nbytes != num_rece_byte){
                    g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "received AUTO1 message length is error.");
                    return;
                }    
                unsigned check_sum = 0;
                for (int i = 0; i < nbytes - 1; i++)
                {
                    check_sum += mReceiveBuf[i];
                }
                
                check_sum = check_sum & 0xff;             // deal with overflow
                if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
                {
                    g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "check sum is wrong.");
                    return;
                }

                memcpy(&speed_vehicle, &mReceiveBuf[5], 2);
                memcpy(&current_generator, &mReceiveBuf[12], 1);
                memcpy(&speed_engine, &mReceiveBuf[13], 1);
                memcpy(&power_on_load, &mReceiveBuf[24], 1);
                memcpy(&power_on_vehicle, &mReceiveBuf[15], 1);
                memcpy(&PlatformManeuveringStatus, &mReceiveBuf[4], 1);
                memcpy(&SpeedActual, &mReceiveBuf[5], 2);       //*0.1 -60 实际值范围：-60~60km/h
                memcpy(&SystemVoltage, &mReceiveBuf[7], 1);     //+150 实际数值：150-400V
                memcpy(&BatterySOC, &mReceiveBuf[8], 1);        // 0-100
                memcpy(&OilRemaining, &mReceiveBuf[9], 1);      //*0.1 实际转速0~16
                memcpy(&BatteryCurrent, &mReceiveBuf[10], 2);   //-300 实际数值：-300~300A
                memcpy(&GeneratorCurrent, &mReceiveBuf[12], 1); //-100 实际数值：-100~100A
                memcpy(&EngineSpeed, &mReceiveBuf[13], 1);      //*20 实际转速0~5000rpm
                memcpy(&IsActivatedHighVoltage, &mReceiveBuf[15], 1);
                memcpy(&PlatformFaultLevel, &mReceiveBuf[31], 1);
                memcpy(&IsNormalPlatformComponents, &mReceiveBuf[32], 1);
                memcpy(&PlatformControlMode, &mReceiveBuf[33], 1);
                memcpy(&IsOnlinePlatformStatus, &mReceiveBuf[34], 1);
                // auto end_time = std::chrono::steady_clock::now();//结束时间
                // auto dur_mill= std::chrono::duration_cast<std::chrono::duration<double> >(end_time - start_time);//时间差(end_time - start_time);//时间差
                // auto dur_mill = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
                // elapsed_milliseconds += dur_mill.count() * 1000 ;
                // km/h to m/s
                // last_mile = mileage_total;//current_speed * dur_mill * 0.001 / 3.6;
                // mileage_total ++;
                // working_time_total
                // working_time_engine  ++;
                // working_time_generator = 0;
                // working_time_load ++;
                uint64_t end_time = getCurrentTime();
                long long time_interval = static_cast<long long>(end_time) - static_cast<long long>(start_time);
                if (time_interval >= 100 && time_interval <= 1000){
                    working_time_total += time_interval * 100 / 3600.0 / 1000.0;
                    if (power_on_load)
                        working_time_load += time_interval * 100 / 3600.0 / 1000.0;
                    //if (fabs(current_generator - 100) > 5) //
                    // 计算摩托小时，变量名称为working_time_generator
                    if (fabs((int)speed_vehicle / 10.0 - 60) > 1.0) //
                        working_time_generator += time_interval * 100 / 3600.0 / 1000.0;
                    if ((speed_engine * 20) > 500)
                        working_time_engine += time_interval * 100 / 3600.0 / 1000.0;
                    mileage_total += fabs((int)speed_vehicle / 10.0 - 60) * time_interval / 3600.0; // km
                    //mileage_total += double(abs((int)speed_vehicle / 10.0 - 60) * time_interval / 3600.0); // km

                    printf("speed_vehicle=%d current_generator=%d speed_engine=%d power_on_load=%d power_on_vehicle=%d \n",
                            (int)(speed_vehicle / 10 - 60), (int)(current_generator - 100),
                            (int)speed_engine * 20, (int)power_on_load, (int)power_on_vehicle);
                    printf("mileage_total=%0.7lf working_time_total=%0.7lf working_time_engine=%0.7lf working_time_generator=%0.7lf working_time_load=%0.7lf \n", mileage_total, working_time_total,
                            working_time_engine, working_time_generator, working_time_load);

                    mMileageFeedbackInfo.mileage = mileage_total;                                  // gain 1000
                    mMileageFeedbackInfo.working_time_total = (double)working_time_total;          // gain 100
                    mMileageFeedbackInfo.working_time_power = (double)working_time_engine;         // gain 100
                    mMileageFeedbackInfo.working_time_generation = (double)working_time_generator; // gain 100
                    mMileageFeedbackInfo.working_time_load = (double)working_time_load;            // gain 100
                    mMileageFeedbackInfo.header.message_type = cngicuvc::messages::MessageType::MileageInfo;
                    mMsgData6.re_data(&mMileageFeedbackInfo.mileage, sizeof(mMileageFeedbackInfo.mileage) * 5);
                    int num_send = mPubToHMI.send_pack(&mMileageFeedbackInfo.header, sizeof(mMileageFeedbackInfo.header), &mMsgData6);
                    start_time = end_time;
                }
                else if(time_interval < 0 || time_interval > 1000){
                    start_time = end_time;
                }
                flagVehilceStatus = true;
            }

            if(mReceiveBuf[2] == 0x0b){
                unsigned char nbytes = 0;
                memcpy(&nbytes, &mReceiveBuf[3], 1);
                if (nbytes != num_rece_byte){
                    g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "received AUTO1 message length is error.");
                    return;
                }
                unsigned check_sum = 0;
                for (int i = 0; i < nbytes - 1; i++)
                {
                    check_sum += mReceiveBuf[i];
                }
                check_sum = check_sum & 0xff;             // deal with overflow
                if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
                {
                    g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "0x0b check sum is wrong.");
                    return;
                }

                memcpy(&ErrorPartNum, &mReceiveBuf[7], 1);
                memcpy(&ErrorNum1, &mReceiveBuf[8], 1);
                memcpy(&ErrorNum2, &mReceiveBuf[9], 1);
                memcpy(&ErrorNum3, &mReceiveBuf[10], 1);
                memcpy(&ErrorNum4, &mReceiveBuf[11], 1);
                memcpy(&ErrorNum5, &mReceiveBuf[12], 1);
                memcpy(&ErrorNum6, &mReceiveBuf[14], 1);
                memcpy(&ErrorNum7, &mReceiveBuf[15], 1);
                memcpy(&TempMaxBMS_, &mReceiveBuf[21], 1);
                TempMaxBMS = static_cast<int>(this->TempMaxBMS_) - 50;
                memcpy(&TempMinBMS_, &mReceiveBuf[22], 1);
                TempMinBMS = static_cast<int>(this->TempMinBMS_) - 50;
                memcpy(&TempWaterAPU_, &mReceiveBuf[35], 1);
                TempWaterAPU = static_cast<int>(this->TempWaterAPU_) - 50;
                memcpy(&TempMotorAPU_, &mReceiveBuf[37], 1);
                TempMotorAPU =static_cast<int>(this->TempMotorAPU_) - 50;
                memcpy(&TempControllerAPU_, &mReceiveBuf[38], 1);
                TempControllerAPU = static_cast<int>(this->TempControllerAPU_) - 50;
                memcpy(&TempM1MCU_, &mReceiveBuf[58], 1);
                TempM1MCU = static_cast<int>(this->TempM1MCU_) - 50;
                memcpy(&TempM1ControllerMCU_, &mReceiveBuf[59], 1);
                TempM1ControllerMCU = static_cast<int>(this->TempM1ControllerMCU_) - 50;
                memcpy(&TempM2MCU_, &mReceiveBuf[68], 1);
                TempM2MCU = static_cast<int>(this->TempM2MCU_) - 50;
                memcpy(&TempM2ControllerMCU_, &mReceiveBuf[69], 1);
                TempM2ControllerMCU = static_cast<int>(this->TempM2ControllerMCU_) - 50;
                memcpy(&PressEnergyAccumulator_, &mReceiveBuf[77], 1);
                memcpy(&PressBrake_, &mReceiveBuf[78], 1);
                memcpy(&ErrorNum8, &mReceiveBuf[182], 1);
                memcpy(&ErrorNum9, &mReceiveBuf[183], 1);
                memcpy(&ErrorNum10, &mReceiveBuf[184], 1);
                memcpy(&ErrorNum11, &mReceiveBuf[185], 1);
                memcpy(&ErrorNum12, &mReceiveBuf[186], 1);
                memcpy(&ErrorNum13, &mReceiveBuf[187], 1);
            }
        }

        if (mReceiveBuf[0] == 0xaa && mReceiveBuf[1] == 0xff)
        {
            unsigned char nbytes = 0;
            memcpy(&nbytes, &mReceiveBuf[3], 1);

            if (nbytes != num_rece_byte){
                g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "received AUTO1 message length is error.");
                return;
            }
            unsigned check_sum = 0;
            for (int i = 0; i < nbytes - 1; i++)
            {
                check_sum += mReceiveBuf[i];
            }
            check_sum = check_sum & 0xff;             // deal with overflow
            if (mReceiveBuf[nbytes - 1] != check_sum) // frame check
            {
                g_Logger.LogEvent(4, "PatrolPlatformSteering.cpp", "check sum is wrong.");
                //printf("33333333333333333333=%d %d %d\n",num_rece_byte,nbytes,check_sum);
                return;
            }
            memcpy(&IsActivatedCANNet, &mReceiveBuf[4], 1);
            memcpy(&DrivingMode, &mReceiveBuf[5], 1);
            memcpy(&SpeedLimit, &mReceiveBuf[9], 1);
            memcpy(&GearMode, &mReceiveBuf[10], 1);
            memcpy(&SteeringAngleStatus, &mReceiveBuf[11], 1);
            memcpy(&ThrottleBrakeStatus, &mReceiveBuf[12], 1);
            memcpy(&IsOnlineRemoteControl, &mReceiveBuf[26], 1);
            flagRemoteControl = true;
        }

        if (flagRemoteControl && flagVehilceStatus)
        {
            int64_t now = gtm();
            long long write_time_inter = static_cast<long long>(now) - static_cast<long long>(write_time);

            if ((write_time_inter) * 1e-3 > 200)
            {
                endDataRecord = getCurrentTime();
                if ((endDataRecord - startDataRecord) / 1000.0 >= 3600) // each 1 hour save
                {
                    CreateDataRecordFile();
                    startDataRecord = endDataRecord;
                }

                platformStatusRecord.open(DataRecordPath, ios::app);

                Timestamp = getCurrentTime();

                time_t timep;
                struct tm *p;
                char timeStamp[256] = {0};
                memset(timeStamp, 0, sizeof(nameDataRecord));
                time(&timep);                                                                                                                 //获取从1970至今过了多少秒，存入time_t类型的timep
                p = localtime(&timep);                                                                                                        //用localtime将秒数转化为struct tm结构体
                sprintf(timeStamp, "%d%02d%02d%02d%02d%02d", 1900 + p->tm_year, 1 + p->tm_mon, p->tm_mday, p->tm_hour, p->tm_min, p->tm_sec); //把格式化的时间写入字符数组

                // cout<<"#########################################################"<< (int)IsActivatedCANNet << " " << (int)DrivingMode << " " << (int)SpeedLimit<<" "<<
                //                         (int)GearMode<<"111:="<<(int)ThrottleBrakeStatus<<endl;

                platformStatusRecord << timeStamp << "\t," << (int)IsActivatedCANNet << "\t," << (int)DrivingMode << "\t," << (int)SpeedLimit
                                        << "\t," << (int)GearMode << "\t," << (int)SteeringAngleStatus << "\t," << (int)ThrottleBrakeStatus << "\t,"
                                        << (int)IsOnlineRemoteControl << "\t," << (int)PlatformManeuveringStatus << "\t," << ((int)SpeedActual / 10.0 - 60) << "\t,"
                                        << (int)SystemVoltage + 150 << "\t," << (int)BatterySOC << "\t," << (double)OilRemaining * 0.1 << "\t,"
                                        << (int)BatteryCurrent - 300 << "\t," << (int)GeneratorCurrent - 100 << "\t," << (int)EngineSpeed * 20 << "\t,"
                                        << (int)IsActivatedHighVoltage << "\t," << (int)PlatformFaultLevel << "\t," << (int)IsNormalPlatformComponents
                                        << "\t," << (int)PlatformControlMode << "\t," << (int)IsOnlinePlatformStatus << "\t," << power_on_load << "\t,"
                                        << mPlatformSteeringCommand.trans_vel
                                        << "\t," << mPlatformSteeringCommand.curvature << "\t," << to_string(Longitude) << "\t," << to_string(Latitude)
                                        << "\t," << to_string(Height) << "\t," << to_string(Yaw) << "\t," << to_string(Pitch) << "\t," << to_string(Roll)
                                        << "\t," << mileage_total / 1000.0 << "\t," << working_time_total / 100.0 << "\t," << working_time_engine / 100.0
                                        << "\t," << working_time_generator / 100.0 << "\t," << working_time_load / 100.0 << "\t," << (int)ErrorPartNum << "\t,"
                                        << (int)ErrorNum1<< "\t," <<(int)ErrorNum2<< "\t," <<(int)ErrorNum3<< "\t," <<(int)ErrorNum4<< "\t," <<(int)ErrorNum5
                                        << "\t," <<(int)ErrorNum6<< "\t," <<(int)ErrorNum7<< "\t," <<(int)ErrorNum8<< "\t," <<(int)ErrorNum9<< "\t," <<
                                        (int)ErrorNum10<< "\t," <<(int)ErrorNum11<< "\t," <<(int)ErrorNum12<< "\t," <<(int)ErrorNum13 << "\t," <<
                                        TempMaxBMS << "\t,"<< TempMinBMS << "\t,"<< TempWaterAPU << "\t,"<< TempMotorAPU << "\t,"<< TempControllerAPU << "\t,"<< TempM1MCU
                                        << "\t,"<< TempM1ControllerMCU << "\t,"<< TempM2MCU << "\t,"<< TempM2ControllerMCU 
                                        << "\t,"<< (int)PressEnergyAccumulator_ << "\t,"<< (int)PressBrake_<< endl;

                // cout <<"Timestamp:"<<to_string(Timestamp)<<endl;
                platformStatusRecord.close();
                write_time = now;
                fstream speed_data_file;
                speed_data_file.open(speed_path, fstream::out | fstream::app);
                speed_data_file << ImuSpeed << " " << SpeedActual << '\n';
                speed_data_file.close();
            }else if(write_time_inter < 0){
                write_time = now;
            }
        }

#if 1
        }
    }
#endif

    void PlatformSteeringModule::test3_recvPackage()
    {
        cngicuvc::messages::Header header;

        if (CONF_PLATFORM_DEBUG_MODE)
        {
            mAllModuleIsActive = true;
            return;
        }

        int recv_size = subscriber1.recv_pack(&header, sizeof(header), mMsgData4);
        if (recv_size < 1){
            return;
        }

        switch (header.message_type)
        {
        case cngicuvc::messages::MessageType::MONITOR_SEND_TO_PLATFORM:
            memcpy(&mAllModuleIsActive, mMsgData4.data(), sizeof(mAllModuleIsActive));
            if (mAllModuleIsActive == 0)
            {
                unsigned char check_sum = 0;
                printf("One moudle has exit!!!!!!!!!!!!!!!!!!!\n");
            }
        case cngicuvc::messages::MessageType::LOCATOR_DATA:
        {
            std::memcpy(&ins_info.wc_x, mMsgData4.data(), mMsgData4.size());
            Longitude = ins_info.longitude * 180.0 / M_PI;
            Latitude = ins_info.latitude * 180.0 / M_PI;
            Height = ins_info.altitude * 0.1; // m
            Yaw = ins_info.yaw;               // rad
            Pitch = ins_info.pitch;           // rad
            Roll = ins_info.roll;             // rad
            ImuSpeed = ins_info.velocity_all;
			//if(ins_info.longitude  == 0 || ins_info.latitude ==0 )
					//std::abort(); 
            // printf("Longitude=%0.7lf Latitude=%0.7lf Height=%f Yaw=%f\n Pitch=%f Roll=%f\n",Longitude,Latitude,Height,Yaw,Pitch,Roll);
            break;
        }
        case cngicuvc::messages::MessageType::GISInfoType:
        {
            std::memcpy(&gis_info.status, mMsgData4.data(), mMsgData4.size());
            down_grade_flag = gis_info.deratedflag;
			gis_status = gis_info.status;
            break;
        }
        default:
            break;
        }
    }

    /**
     * Helper for getting current time in seconds as a double
     */

    /// return how many ms
    long long int PlatformSteeringModule::getCurrentTime()
    {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        return tv.tv_sec * 1000 + tv.tv_usec / 1000;
    }

    double PlatformSteeringModule::getDoubleTime()
    {
        struct timeval time;
        gettimeofday(&time, NULL);
        return time.tv_sec + time.tv_usec * 1e-6;
    }

    //设置非阻塞
    void PlatformSteeringModule::setnonblocking(int sockfd)
    {
        int flag = fcntl(sockfd, F_GETFL, 0);
        if (flag < 0)
        {
            printf("fcntl F_GETFL fail");
            return;
        }
        if (fcntl(sockfd, F_SETFL, flag | O_NONBLOCK) < 0)
        {
            printf("fcntl F_SETFL fail");
        }
    }

    void PlatformSteeringModule::send_heartBeatData()
    {
        //
        mHeart_header.time_stamp = getCurrentTime();
        mHeart_header.message_type = cngicuvc::messages::MessageType::PALTFORM_STEERING_HEART_BEAT;
        mHeart_header.seq++;
        dnet_msg_t snddata((void *)&mHeart_data, sizeof(mHeart_data));
        // dnet_msg_t mMsgData3.re_data((void*)&mHeart_data,sizeof(mHeart_data));
        // send heart beat
        // if(mHeart_data.status == 0)
        // {
        // 	std::cout << "222" << std::endl;
        // 	return ;
        // }
        int num_send = mHeartBeat.send_pack((void *)&mHeart_header, sizeof(mHeart_header), &snddata);

        // printf("mHeart_data.status = 0x%x %d\n", mHeart_data.status, num_send);
    }

    void PlatformSteeringModule::get_threadID(pthread_t *threadID)
    {
        for (int i = 0; i < 5; i++)
        {
            threadID[i] = descriptor[i];
            // printf("descrdescriptor %d  = %x\n",i,descriptor[i]);
            // printf("threadID %d = %x\n",i,threadID[i]);
        }
    }

    void PlatformSteeringModule::check_threadStatus(int threadnum, int kill_ret)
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

    void PlatformSteeringModule::recvCANNetData()
    {

        // endDataRecord=getCurrentTime();
        // if((endDataRecord-startDataRecord)/1000>=3600)//each 1 hour save

        // {
        //     CreateDataRecordFile();
        //     startDataRecord=endDataRecord;
        // }
    }

    void PlatformSteeringModule::GetFileNames(string path, vector<string> &filenames)
    {
        DIR *pDir;
        struct dirent *ptr;
        if (!(pDir = opendir(path.c_str())))
            return;
        while ((ptr = readdir(pDir)) != 0)
        {
            if (strcmp(ptr->d_name, ".") != 0 && strcmp(ptr->d_name, "..") != 0)
            {

                string name = ptr->d_name;
                string name_ = name.substr(14, name.size() - 14 - 4);
				if(name.size() >= 14 && name.substr(0,14) == "PlatformStatus"){
                	// cout <<name<<" "<<name_<<endl;
                	filenames.push_back(name_);
				}
            }
        }
        closedir(pDir);
    }

    // Remove files or dirs
    bool PlatformSteeringModule::Remove(std::string file_name)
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
            //        if(rm_dir(file_path) == -1)//delete all the files in dir.
            //        {
            //            return false;
            //        }
        }
        return true;
    }

    void PlatformSteeringModule::DeleteDataRecord()
    {

        vector<string> filenames;
        string pathFiles = "../../data/PlatformStatus";
        GetFileNames(pathFiles, filenames);

        for (auto file : filenames)
        {
            // cout << "file:" << file << endl;
            struct tm stm = {0};
            int iY = atoi(file.substr(0,4).c_str());
            int iM = atoi(file.substr(4,2).c_str());
            int iD = atoi(file.substr(6, 2).c_str());
            int iH = atoi(file.substr(8, 2).c_str());
            int iMin = atoi(file.substr(10, 2).c_str());
            int iS = atoi(file.substr(12, 2).c_str());
            stm.tm_year = iY - 1900;
            stm.tm_mon = iM - 1;
            stm.tm_mday = iD;
            stm.tm_hour = iH;
            stm.tm_min = iMin;
            stm.tm_sec = iS;

            long long int time_temp = mktime(&stm);

            cout << iY << " " << iM << " " << iD << " " << iH << " "
                 << " " << iMin << " "
                 << " " << iS << endl;

            // cout << "########################" << time_temp << " " << getCurrentTime() / 1000.0 << endl;
            if ((getCurrentTime() / 1000.0 - time_temp) / 3600.0 > 168) // 72h
            {
                string pathFile = pathFiles + "/PlatformStatus" + file + ".csv";
                cout << "!!!!!!!!!!!!!!!!!!!!!!!!!!!!:" << pathFile << endl;
                Remove(pathFile);
            }
        }
    }


    bool PlatformSteeringModule::GetAllFiles(const std::string& dir_in, std::vector<std::string>& files){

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


    void PlatformSteeringModule::deleteFile(string& path){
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

    long int PlatformSteeringModule::stringtolong(std::string str)
    {
        long int result;
        stringstream ss;
        ss << str;
        ss >> result;
        return result;
    }

    string PlatformSteeringModule::longtostring(long int t)
    {
        std::string result;
        stringstream ss;
        ss << t;
        ss >> result;
        return result;
    }

} // end namespace
