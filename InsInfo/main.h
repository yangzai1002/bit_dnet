#include <iostream>
#include <stdio.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <string.h>
#include <dnet.h>
#include <shudao.h>
#include <signal.h>
#include <iomanip>
#include <common/ugv_topics.h>
#include <time.h>
#include<math.h>
#include <chrono>

//#include <opencv2/opencv.hpp>

//Basic data type define
typedef unsigned int U32;
typedef signed int S32;
typedef unsigned short U16;
typedef signed short S16;
typedef unsigned char U8;
typedef signed char S8;
typedef double FLOAT64;
typedef float FLOAT32;
//typedef unsigned long long uint64_t;

// 结构体定义
typedef struct _ATT_T
{
    FLOAT64 Heading;
	FLOAT64 Pitch;
	FLOAT64 Roll;
}ATT_T;

typedef struct _POS_T
{
    FLOAT64 Lat;
	FLOAT64 Lon;
	FLOAT64 Alt;
}POS_T;

typedef struct _VEL_T
{
    FLOAT64 Ve;
	FLOAT64 Vn;
	FLOAT64 Vu;
}VEL_T;

typedef struct _DWDXGPS_INFO_MSG
{
    //Constructor
    // Place custom variables here.
    //// GPS+INS定位定向结果；位置：GPS+INS融合，姿态角是INS的测量结果；
    ///时间戳
    double time_stamp;
    ///无人车全局坐标X值(北)(GPS)，值域，0～99999999，坐标刻度为0.1m
    FLOAT64 global_x;
    ///无人车全局坐标Y值(东)(GPS)，值域，0～99999999，坐标刻度为0.1m
    FLOAT64 global_y;
    ///无人车全局高程H值(地)(GPS)，值域，0～99999999，坐标刻度为0.1m
    FLOAT64 global_h;
    ///区号(GPS)，值域，0～60
    unsigned short int zone;
    ///经度坐标(GPS)，值域，刻度0.000001度,范围-180~180度;
    FLOAT64 longitude_gps;
    ///纬度坐标(GPS)，值域，刻度0.000001度,范围-90~90度;
    FLOAT64 latitude_gps;

    //惯性里程经度
    FLOAT64 longitude_ins;
    //惯性里程纬度
    FLOAT64 latitude_ins;

    float heading;
    ///俯仰角值，值域，-9000～9000，角度刻度为0.01°
    float pitch;
    ///倾斜角值，值域，-9000～9000，角度刻度为0.01°
    float roll;
    ///无人车全局X轴向速度(东)，值域，-10000～10000，坐标刻度为0.01m/s
    FLOAT64 global_vx;
    ///无人车全局Y轴向速度(北)，值域，-10000～10000，坐标刻度为0.01m/s
    FLOAT64 global_vy;
    ///无人车全局H轴向速度(天)，值域，-10000～10000，坐标刻度为0.01m/s
    FLOAT64 global_vz;
    ///航向角速度，值域，-10000～10000,坐标刻度为0.01°/s,对应陀螺仪x轴角速度
    FLOAT64 global_wx;
    ///俯仰角速度，值域，-10000～10000,坐标刻度为0.01°/s，对应陀螺仪y轴角速度
    FLOAT64 global_wy;
    ///倾斜角速度，值域，-10000～10000,坐标刻度为0.01°/s，陀螺仪对应z轴角速度
    FLOAT64 global_wz;
    /// 本次里程，值域，0～99999999，坐标刻度为0.1m
    FLOAT64 mileage;
    /// 1-valid, 0-non-valid
    bool valid_sts;
    ///0~10000%, 坐标刻度为0.01%
    unsigned char belief;
    float Speed;

    ///基线长度,单位米
    float baseline;
    ///NSV1天线1收星数
    unsigned short int NSV1;
    ///NSV2天线2收星数
    unsigned short int NSV2;
    ///标志位
    char status;
    ///加速度计x轴加速度，单位g×10000
    short int accx;
    ///加速度计y轴加速度，单位g×10000
    short int accy;
    ///加速度计z轴加速度，单位g×10000
    short int accz;
    ///温度计，单位度
    short int tpr;

    int year;
    int month;
    int day;
    int hour;
    int min;
    float sec;

    uint32_t worktime;
    unsigned char work_state;
    unsigned char nav_state;
    uint32_t error_state;

    unsigned char b_version;
    unsigned char m_version;
    unsigned char l_version;
    unsigned char vyear;
    unsigned char vmonth;
    unsigned char vday;
    unsigned char versioncheck;
}P_DWDXGPS_INFO_MSG,*P_DWDXGPS_INFO_MSG_STR;

typedef struct _DWDX_GPSn
{
    // Place custom variables here.
    /// 时间戳
    double time_label;
    /// 上报状态
    /**
     * 具体协议如下：
     * 1表示自检信息(zjxx)，2表示发送参数，3表示正在启动，4表示启动完毕，5表示正在对准，6表示导航，7写入或者读取超时
     */
    unsigned char sbzt;
    /// 自检信息状态
    /**
     * 自检信息状态(sbzt==1时赋值），1表示正在启动，2表示启动完毕，3表示正在对准，4表示导航，0表示无值,
     */
    unsigned char zjxx;
    /// 参数序号状态
    /**
     * 参数序号状态(sbzt==2时赋值），1表示航向安装误差，2表示里程系数，3表示里程计脉冲数，4表示俯仰安装误差
     */
    unsigned char csxh;
    /// 航向安装误差，刻度值为0.01mil
    unsigned int hxanwc;
    /// 里程系数，刻度值0.0001
    unsigned int lcxs;
    /// 里程计脉冲数，刻度值0.0001
    unsigned int lcjmcs;
    /// 俯仰安装误差，刻度值0.01mil
    unsigned int fyazwc;
}CZ_DWDX_GPSn;

typedef struct _IMU_FRAME_O
{	
	U8 data_Len;
	U8 field_ID[3];
	ATT_T Attitude; 
	U16 Duration;//持续时间
	POS_T Position;
	VEL_T Velocity;
	FLOAT64 Speed;//km/h
	FLOAT64 Distance;//行驶距离
	U16 IMU_state;
	FLOAT64 IMU_temperature;
	U32 PC_count;
	U32 Last_PC_count;
	U16 System_state;
	U16 Fault_code;
	U16 Odometer_pulse;
	FLOAT64 Software_version;
	U16 Unused;
	U16 GPS_state;
	FLOAT64 GPS_HDOP;
	FLOAT64 GPS_lon;
	FLOAT64 GPS_lat;
	FLOAT64 GPS_alt;
	FLOAT64 GPS_Vn;
	FLOAT64 GPS_Ve;
	FLOAT64 GPS_Vu;
	//增加
	U32 UTC_Date;
	FLOAT64 UTC_Time;
//	U8 checksum;
}IMU_FRAME_O,*PIMU_FRAME_O;

typedef struct _UTM_T
{
    double UTMNorthing;
    double UTMEasting;
    int  UTMZoneNum;
    char UTMZoneChar;
}UTM_T,*PUTM_T;

typedef struct _OUTPUT
{
    FLOAT64 Heading;
    UTM_T   UTMPosition;
}OUTPUT;

// 变量定义
#define INSDATALEN 105
//#define INSDATALEN 47
#define WGS_AXIS_A 6378137.0
#define PI         3.1415926535897932
#define USERRAD2DEG (180.0/PI)
#define USERDEG2RAD    (PI/180.0)
#define WGS84_E 0.0818191908
#define UTM_E2  (WGS84_E*WGS84_E)
#define UTM_K0  0.9996
#define BOOL S32
#define TRUE 1
#define FALSE 0
#define	RECV_ZJZT 0xE0
#define	RECV_DHXX 0xE5
/*INS系统状态的定义*/
#define INS_Calibration_State 0x8000         // 标定状态
#define INS_OD_ACTIVE 0x4000                 // 惯导/里程计组合有效
#define Fault_State 0x1000                   // 故障状态
#define Navigation_State 0x0401              // 导航状态
#define OD_Assist_Alignment_State 0x0100     // 里程计辅助对准状态
#define INS_Waiting_State 0x0040             // 待机状态
#define INS_Zero_Speed_Alignment 0x0021      // 零速对准状态
#define INS_Start_State 0x0010               // 启动状态
#define INS_Selfcheck_Success   0x00001      // 自检成功
#define INS_Selfcheck_Fail 0x0004            // 自检失败
#define INS_Mask 0xD575 //防止其他位变化 影响对INS系统状态的判断
/*
#define INS_Calibration_State 0x8000         // 标定状态
#define INS_OD_ACTIVE 0x4000                 // 惯导/里程计组合有效
#define Fault_State 0x1000                   // 故障状态
#define Navigation_State 0x0400              // 导航状态
#define OD_Assist_Alignment_State 0x0100     // 里程计辅助对准状态
#define INS_Waiting_State 0x0040             // 待机状态
#define INS_Zero_Speed_Alignment 0x0020      // 零速对准状态
#define INS_Start_State 0x0010               // 启动状态
#define INS_Selfcheck_Success   0x00001      // 自检成功
#define INS_Selfcheck_Fail 0x0004            // 自检失败
#define INS_Mask 0xD575 //防止其他位变化 影响对INS系统状态的判断
*/
//************change time************//
#define BEIJINGTIME 8
#define DAY        (60*60*24)
#define YEARFIRST  2001
#define YEARSTART  (365*(YEARFIRST-1970) + 8)
#define YEAR400    (365*4*100 + (4*(100/4 - 1) + 1))
#define YEAR100    (365*100 + (100/4 - 1))
#define YEAR004    (365*4 + 1)
#define YEAR001    365

//****数据类型转换****//
S32 Uchar2S32 (U8 src[4])
{
 union type
  {
	S32 a;
    U8 b[4];
  };
 union type data;
 memcpy(data.b,src,4);
 return data.a ;
}
U32 Uchar2U32 (U8 src[4])
{
 union type
  {
	U32 a;
    U8 b[4];
  };
 union type data;
 memcpy(data.b,src,4);
 return data.a ;
}
U16 Uchar2U16 (U8 src[2])
{
 union type
  {
	U16 a;
    U8 b[2];
  };
 
 union type data;
  memcpy(data.b,src,2);
 return data.a ;
}
S16 Uchar2S16 (U8 src[2])
{
 union type
  {
	S16 a;
    U8 b[2];
  };
 union type data;
 memcpy(data.b,src,2);
 return data.a ;
}

// ***全局变量*** //
int fd;
int nread=0;
int flag = 1;
double Lat_deg, Lon_deg,Height_INS;
P_DWDXGPS_INFO_MSG  Last_ImuFrame;
P_DWDXGPS_INFO_MSG  o_ImuFrame;
P_DWDXGPS_INFO_MSG  O_ImuFrame;
//SerialGD serialGD;
//IMU_FRAME_O   Last_ImuFrame;
//IMU_FRAME_O   o_ImuFrame;
//IMU_FRAME_O   O_ImuFrame;
//IMU_FRAME_O   m_ImuFrame;
//P_DWDXGPS_INFO_MSG *Imutemp=NULL;
P_DWDXGPS_INFO_MSG_STR Imutemp=NULL;
//PIMU_FRAME_O  Imutemp=NULL;
UTM_T UTMPosition;
cngicuvc::messages::LocatorData InsInfo;
cngicuvc::messages::LocatorData InsInfo_back;
U32 Waiting_PC_count = 0;
bool isZJZT=true;

BOOL Send_Finish=0;
BOOL car_start = 0;
unsigned char b_versiong    = 0;
unsigned char m_versiong    = 0;
unsigned char l_versiong    = 0;
unsigned char vyearg 	    = 0;
unsigned char vmonthg 	    = 0;
unsigned char vdayg 	    = 0;
unsigned char versioncheckg = 0;


unsigned char cmd[35] = {0x55,0xAA,0x1f,'C','M','D',/*命令字 寻北*/0x08,0x04,/*经度*/0x8C,0xC9,0xEC,0x18,
        /*纬度*/0x86,0x4E,0x8D,0x08,/*高程*/0x92,0x04,0x00,0x00,/*参数名称*/0x00,0x00,
        /*参数1*/0x00,0x00,0x00,0x00,/*参数2*/0x00,0x00,0x00,0x00,/*参数3*/0x00,0x00,0x00,0x00,/*校验和*/0x00};

// *** d_net ***//
#define  ADDR_INS_PUBLISH_IPC  "ipc://ADDR_INS_PUBLISH_IPC" //接受模块心跳

//****函数定义****//
BOOL checkConfirm(unsigned char *recv, int len) {
    if (len > 0) {
        unsigned char res = recv[0];
        int i = 1;
        while (i < len - 1) {
            res ^= recv[i++];
        }
        if (res == recv[len - 1])
            return true;
        //return false;
    } else
        return false;
}

unsigned int cptoui(unsigned char *src, int len) {
    int i = len - 1, j = 8 * i;

    //check if the top is 1
    //bool isOne = ((*(src + i)) & 0x80) == 0x80 ? true : false;
    unsigned int res = 0;
    while (i >= 0) {
        res |= (*(src + i)) << j;
        i--;
        j = 8 * i;
    }
    /*if (isOne) {
     res -= 1;
     res = ~res;
     if (len == 2)
     res &= 0x0000FFFF;
     res = -res;
     }*/
    return res;
}

int cptoi(unsigned char *src, int len) {
    int i = len - 1, j = 8 * i;

    //check if the top is 1
    bool isOne = ((*(src + i)) & 0x80) == 0x80 ? true : false;
    int res = 0;
    while (i >= 0) {
        res |= (*(src + i)) << j;
        i--;
        j = 8 * i;
    }
    if (isOne) {
        res -= 1;
        res = ~res;
        if (len == 2)
            res &= 0x0000FFFF;
        res = -res;
    }
    return res;
}
short int cptosi(unsigned char *src, int len) {
    return (short int)cptoi(src, len);
}
int unpackslip(int DataLength, unsigned char *lpdata,
        unsigned char *Rbuf) {
    int i, j;

    j = 0;
    i = 0;
    do {
        switch (Rbuf[i]) {
            case 0xC0: {
                break;
            }
            case 0xDB: {
                i += 1;
                switch (Rbuf[i]) {
                    case 0xDC: {
                        lpdata[j++] = 0xC0;

                        break;
                    }
                    case 0xDD: {
                        lpdata[j++] = 0xDB;

                        break;
                    }
                }
                break;
            }
            default: {
                lpdata[j++] = Rbuf[i];

                break;
            }
        }
        i += 1;

    } while (i < DataLength);

    lpdata[j] = '\0';

    return j;
}
//BOOL Check_INS_Sum(unsigned char *src,int count)
//{
//	U8 checksum;
//	checksum=0x00;
//	while(count>1)
//	{
//	 checksum+=*src++;
//	 count--;
//	}
//    //printf("%x\n",*src);
//    //printf("%x\n",checksum);
//	if(checksum==*src)
//		return TRUE;
//	else
//		return FALSE;
//}

P_DWDXGPS_INFO_MSG_STR EncodeIMU(unsigned char *src)
{
#define LN_DEBUG
#ifndef LN_DEBUG
    if(checkConfirm(src,47))
    //if(Check_INS_Sum(src+2,INSDATALEN-2))
#else
    if(1)
#endif
	{
        memset(&O_ImuFrame, 0, sizeof(P_DWDXGPS_INFO_MSG));
        //printf("%x",src[0]);
        int num_param = 0;
        int num(0),val(0);
        int offset_id(1);

        switch (src[0]) {
            case RECV_ZJZT://
                if(isZJZT==true)
                {
                    std::cout<<"INS alignment! Don't shake the vehicle."<<std::endl;
                    isZJZT=false;
                }
                
                num_param = (unsigned short int) src[1];
                if(num_param == 1){
                    cout<<"正在启动"<<endl;
                }else if(num_param == 2){
                    cout<<"启动完毕"<<endl;
                }else if(num_param == 3){
                    cout<<"正在对准"<<endl;
                }else if(num_param == 4){
                    cout<<"导航"<<endl;
                }

                return NULL;
            case 0xE6:
                num = (unsigned short int) src[1];
                val = cptoui(&src[2], 3);
                cout<<"发送参数序号： "<<num<<" 发送值： "<<val<<endl;
                return NULL;
            case RECV_DHXX://导航信息
            //    cz_DWDX_gpsn.sbzt = 6;
            //    cz_DWDX_gpsn.zjxx = ZJ_NAVIGATING;
            //    time_t t;
            //    struct tm *lt;
            //    time (&t);                      //获取Unix时间戳。
            //    lt = localtime (&t);         //转为时间结构。
                timeval tv;
                gettimeofday(&tv,0);
                O_ImuFrame.time_stamp= double(tv.tv_sec*1e6+tv.tv_usec);

                offset_id = 1;
                // BD longitude and latitude
                O_ImuFrame.global_x=cptoui(&src[offset_id], 4)*0.000001/**M_PI/180.0*/;
                offset_id += 4;
                O_ImuFrame.global_y=cptoui(&src[offset_id], 4)*0.000001/**M_PI/180.0*/;
                offset_id += 4;

                O_ImuFrame.global_h=cptoui(&src[offset_id], 2);
                offset_id += 2;

                O_ImuFrame.zone=(unsigned short int) src[offset_id];
                offset_id += 1;

                // zuhe longtitude and latitude
                O_ImuFrame.longitude_gps=cptoi(&src[offset_id], 4)*0.000001;
                offset_id += 4;

                O_ImuFrame.latitude_gps=cptoi(&src[offset_id], 4)*0.000001;
                offset_id += 4;

                O_ImuFrame.longitude_ins=cptoi(&src[offset_id], 4)*0.000001;
                offset_id += 4;

                O_ImuFrame.latitude_ins=cptoi(&src[offset_id], 4)*0.000001;
                offset_id += 4;

                O_ImuFrame.heading=cptoui(&src[offset_id], 2)*0.01;//*M_PI/180.0;
                offset_id += 2;

                O_ImuFrame.pitch=cptosi(&src[offset_id], 2)*0.01;//*M_PI/180.0;
                offset_id += 2;

                O_ImuFrame.roll=cptosi(&src[offset_id], 2)*0.01;//*M_PI/180.0;
                offset_id += 2;

                O_ImuFrame.global_vx=cptosi(&src[offset_id], 2)*0.01;
                offset_id += 2;
                
                O_ImuFrame.global_vy=cptosi(&src[offset_id], 2)*0.01;
                offset_id += 2;

                O_ImuFrame.global_vz=cptosi(&src[offset_id], 2)*0.01;
                offset_id += 2;

                O_ImuFrame.global_wx=cptosi(&src[offset_id], 2)*0.01;
                offset_id += 2;

                O_ImuFrame.global_wy=cptosi(&src[offset_id], 2)*0.01;
                offset_id += 2;

                O_ImuFrame.global_wz=cptosi(&src[offset_id], 2)*0.01;
                offset_id += 2;

                O_ImuFrame.mileage=cptoui(&src[offset_id], 4)*0.1;
                offset_id += 4;

                O_ImuFrame.year = cptosi(&src[offset_id], 2);
                offset_id += 2;

                O_ImuFrame.month = cptosi(&src[offset_id], 2);
                offset_id += 2;

                O_ImuFrame.day = cptosi(&src[offset_id], 2);
                offset_id += 2;

                O_ImuFrame.hour = cptosi(&src[offset_id], 2);
                offset_id += 2;

                O_ImuFrame.min = cptosi(&src[offset_id], 2);
                offset_id += 2;

                O_ImuFrame.sec = cptosi(&src[offset_id], 2)*0.01;
                offset_id += 2;

                O_ImuFrame.worktime=cptoui(&src[offset_id], 4)*0.001;
                offset_id += 4;

                O_ImuFrame.work_state=(unsigned short int) src[offset_id];
                offset_id += 1;

                O_ImuFrame.nav_state=(unsigned short int) src[offset_id];
                offset_id += 1;

                O_ImuFrame.error_state=cptoui(&src[offset_id], 4);
                offset_id += 4;
                
                O_ImuFrame.b_version = b_versiong;
                O_ImuFrame.m_version = m_versiong;
                O_ImuFrame.l_version = l_versiong;
                O_ImuFrame.vyear     = vyearg;
                O_ImuFrame.vmonth    = vmonthg;
                O_ImuFrame.vday      = vdayg;
                O_ImuFrame.versioncheck = versioncheckg;
                return &O_ImuFrame;
            case 0xE8:
				b_versiong    = cptoui(&src[1], 1);
				m_versiong    = cptoui(&src[2], 1);
				l_versiong    = cptoui(&src[3], 1);
				vyearg 	      = cptoui(&src[4], 1);
				vmonthg 	  = cptoui(&src[5], 1);
				vdayg 	      = cptoui(&src[6], 1);
				versioncheckg = 1;
                return NULL;
            default:
                return NULL;
        }
        
	}
	else 
	{
		printf("INS校验位错误\n");
		return NULL;
	}
}

//****坐标变换****//
char UTMLetterDesignator(double Lat)
{
    char LetterDesignator;

    if ((84 >= Lat) && (Lat >= 72))  LetterDesignator = 'X';
    else if ((72 > Lat) && (Lat >= 64))  LetterDesignator = 'W';
    else if ((64 > Lat) && (Lat >= 56))  LetterDesignator = 'V';
    else if ((56 > Lat) && (Lat >= 48))  LetterDesignator = 'U';
    else if ((48 > Lat) && (Lat >= 40))  LetterDesignator = 'T';
    else if ((40 > Lat) && (Lat >= 32))  LetterDesignator = 'S';
    else if ((32 > Lat) && (Lat >= 24))  LetterDesignator = 'R';
    else if ((24 > Lat) && (Lat >= 16))  LetterDesignator = 'Q';
    else if ((16 > Lat) && (Lat >= 8))   LetterDesignator = 'P';
    else if ((8 > Lat) && (Lat >= 0))   LetterDesignator = 'N';
    else if ((0 > Lat) && (Lat >= -8))  LetterDesignator = 'M';
    else if ((-8 > Lat) && (Lat >= -16)) LetterDesignator = 'L';
    else if ((-16 > Lat) && (Lat >= -24)) LetterDesignator = 'K';
    else if ((-24 > Lat) && (Lat >= -32)) LetterDesignator = 'J';
    else if ((-32 > Lat) && (Lat >= -40)) LetterDesignator = 'H';
    else if ((-40 > Lat) && (Lat >= -48)) LetterDesignator = 'G';
    else if ((-48 > Lat) && (Lat >= -56)) LetterDesignator = 'F';
    else if ((-56 > Lat) && (Lat >= -64)) LetterDesignator = 'E';
    else if ((-64 > Lat) && (Lat >= -72)) LetterDesignator = 'D';
    else if ((-72 > Lat) && (Lat >= -80)) LetterDesignator = 'C';
        // 'Z' is an error flag, the Latitude is outside the UTM limits
    else LetterDesignator = 'Z';
    return LetterDesignator;
}


void LLtoUTM(double Lat, double Long, PUTM_T UTM_T)
{
    double a = WGS_AXIS_A;
    double eccSquared = UTM_E2;
    double k0 = UTM_K0;

    double LongOrigin;
    double eccPrimeSquared;
    double N, T, C, A, M;
    double UTMNorthing;
    double UTMEasting;
    int UTMZoneNum;
    char UTMZoneChar;

    //Make sure the longitude is between -180.00 .. 179.9
    double LongTemp = (Long + 180) - (int)((Long + 180) / 360) * 360 - 180;

    double LatRad = Lat*USERDEG2RAD;
    double LongRad = LongTemp*USERDEG2RAD;
    double LongOriginRad;
    int    ZoneNumber;

    ZoneNumber = (int)((LongTemp + 180) / 6) + 1;

    if (Lat >= 56.0 && Lat < 64.0 && LongTemp >= 3.0 && LongTemp < 12.0)
        ZoneNumber = 32;

    // Special zones for Svalbard
    if (Lat >= 72.0 && Lat < 84.0)
    {
        if (LongTemp >= 0.0  && LongTemp <  9.0) ZoneNumber = 31;
        else if (LongTemp >= 9.0  && LongTemp < 21.0) ZoneNumber = 33;
        else if (LongTemp >= 21.0 && LongTemp < 33.0) ZoneNumber = 35;
        else if (LongTemp >= 33.0 && LongTemp < 42.0) ZoneNumber = 37;
    }
    // +3 puts origin in middle of zone
    LongOrigin = (ZoneNumber - 1) * 6 - 180 + 3;
    LongOriginRad = LongOrigin * USERDEG2RAD;

    //compute the UTM Zone from the latitude and longitude
    //sprintf(UTMZone, "%d%c", ZoneNumber, UTMLetterDesignator(Lat));
    UTMZoneNum = ZoneNumber;
    UTMZoneChar = UTMLetterDesignator(Lat);
    eccPrimeSquared = (eccSquared) / (1 - eccSquared);

    N = a / sqrt(1 - eccSquared*sin(LatRad)*sin(LatRad));
    T = tan(LatRad)*tan(LatRad);
    C = eccPrimeSquared*cos(LatRad)*cos(LatRad);
    A = cos(LatRad)*(LongRad - LongOriginRad);

    M = a*((1 - eccSquared / 4 - 3 * eccSquared*eccSquared / 64
            - 5 * eccSquared*eccSquared*eccSquared / 256) * LatRad
           - (3 * eccSquared / 8 + 3 * eccSquared*eccSquared / 32
              + 45 * eccSquared*eccSquared*eccSquared / 1024)*sin(2 * LatRad)
           + (15 * eccSquared*eccSquared / 256
              + 45 * eccSquared*eccSquared*eccSquared / 1024)*sin(4 * LatRad)
           - (35 * eccSquared*eccSquared*eccSquared / 3072)*sin(6 * LatRad));

    UTMEasting = (double)(k0*N*(A + (1 - T + C)*A*A*A / 6 + (5 - 18 * T + T*T + 
                                    72 * C - 58 * eccPrimeSquared)*A*A*A*A*A / 120)
                                + 500000.0);

    UTMNorthing = (double)
            (k0*(M + N*tan(LatRad)
                     *(A*A / 2 + (5 - T + 9 * C + 4 * C*C)*A*A*A*A / 24
                       + (61 - 58 * T + T*T + 600 * C - 330 * eccPrimeSquared)*A*A*A*A*A*A / 720)));

    if (Lat < 0)
    {
        //10000000 meter offset for southern hemisphere
        UTMNorthing += 10000000.0;
    }
    UTM_T->UTMEasting = UTMEasting;
    UTM_T->UTMNorthing = UTMNorthing;
    UTM_T->UTMZoneNum = UTMZoneNum;
    UTM_T->UTMZoneChar = UTMZoneChar;
}

void ToDate(uint64_t time_in, cngicuvc::messages::LocatorData *Info){
    chrono::nanoseconds tp(time_in), tt_nano(time_in);
  	// Get nanoseconds part
  	tp -= chrono::duration_cast<chrono::seconds>(tp);
	//to_time_t方法把时间点转化为time_t
	time_t tt =  std::time_t(chrono::duration_cast<chrono::seconds>(chrono::nanoseconds(tt_nano)).count());
  	//把time_t转化为tm
 	tm *localTm =  localtime(&tt);
    Info->sec   = localTm->tm_sec;
    Info->min   = localTm->tm_min;
    Info->hour  = localTm->tm_hour;
    Info->day   = localTm->tm_mday;
    Info->month = 1 + localTm->tm_mon;
    Info->year  = 1900 + localTm->tm_year ;
}

void UTC_Time(cngicuvc::messages::LocatorData *Info) {
    Info->sec   = O_ImuFrame.sec;
    Info->min   = O_ImuFrame.min;
    Info->hour  = O_ImuFrame.hour;
    Info->day   = O_ImuFrame.day;
    Info->month = O_ImuFrame.month;
    Info->year  = O_ImuFrame.year;
}
