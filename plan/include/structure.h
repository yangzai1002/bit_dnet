//
// Created by inin on 19-5-21.
//
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#ifndef XGLLROBOT_STRUCTURE_H
#define XGLLROBOT_STRUCTURE_H

typedef struct{
	float L_tar;		//目标值
	
	float P;			//比例常数
	float I;			//积分常数
	float D;			//微分常数
	float L_err;        //偏差
	float LastError;	//上次偏差值
	float integral;		//积分项
	float inte_limit;   //积分限幅
}PID;

typedef struct{
	float L_tar;		//目标值
	float L_err;
	float LastError;		//上次偏差值
	float P;			//比例常数
	float I;			//积分常数
	float D;			//微分常数
	
	float integral;
	double umax;
	double umin;
}PID_Anti_inte;


namespace cngicuvc {

    struct scaninfo {
        double ScanInfoX[720];
        double ScanInfoY[720];

    };
	/// *** GIS STRUCTURE *** ///
	struct two_shuzu
	{
		int status;
		char deratedflag;
		double x[301];
		double y[301];
		float maxspeed;
		double enddistance;
	};
	/// *** PLAN RESULTS STRUCTURE *** ///
	struct planinfo
	{
		CvPoint pts[301];
		//int ptsx[301];
		//int ptsy[301];
		int speed;
		char deratedflag;
	};
struct Net_context{
    int sockfd;
     sockaddr_in from_addr;   
};

}
#endif //XGLLROBOT_STRUCTURE_H
