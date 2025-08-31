#ifndef TRANSFER_H
#define TRANSFER_H
#include <memory>
#include <iomanip>
#include <math.h>
#include <string>
#include "RoadModel.h"
typedef struct _UTM_T
{
    double UTMNorthing;
    double UTMEasting;
    int  UTMZoneNum;
    char UTMZoneChar;
}UTM_T,*PUTM_T;
typedef double FLOAT64;
typedef struct _OUTPUT
{
    FLOAT64 Heading;
    UTM_T   UTMPosition;
}OUTPUT;
struct Init
{
    std::string String;
    bool FlagIsBusy;    //线程是否在运行， 否 flase; 是 true
    bool FlagInitSuccess;  //初始化是否完成， 否 flase; 是 true
};
struct DataFromINS
{
     double x;
     double y;//平面坐标
     double second;//秒
     double azimuth;//航向
     double latitude;
     double longitude;//经纬度
     double x_error;//东向偏移量//1023
     double y_error;//北向偏移量//1023
     int Flag_Align;//校正标志1030
     std::string ins_status;//ins状态
};
struct _soPoint
{
     double x;
     double y;
};
class transfer
{
public:
	double resultx[1000];
	double resulty[1000];
	double arrx[1000];
	double arry[1000];
	int xNavigationPointCoordianteToBeSent[301];
	int yNavigationPointCoordianteToBeSent[301];
	int x_temp[1000];
	int y_temp[1000];
	_soPoint rds[1300];
	int length = 0;
	bool FlagPointOut60L60WFrame;
	_soPoint temp_point;
	long start_index;
	long end_index;
	int back_search_index = 25;
/**************  根据当前点以及航向角计算载体坐标系的导航点坐标 ****************
	* 输入：(1) 当前点CurrentPoint (2) 导航点NavigationPoints (3) 航向
	* 输出：x[301],y[301] 共301个点，车中心点坐标（30*50，20*50），左下为（0，0），右上为（60*
	50，60*50）；
	* *************************************************************/
	void ComputeNavigationPointCoordinateToBeSent(_soPoint CurrentPoint, const RoadModel &NavigationPoints, double azimuth);

	/********* 根据车辆航向角将大地坐标差值转化成载体坐标系下的坐标 ************
	* 输入：导航点大地坐标与车辆大地坐标的坐标差，航向角（度为单位）
	* 输出：在下面的载体坐标系的导航点的坐标（3000*3000）
	* 载体坐标定义：车辆左下为(0,0),右上为(60,60)，车辆中心点(30,20)
	* **************************************************************************/
	_soPoint ComputeBodyRelativeCoorAccordintCoordiateDiffToUGVCenter(double x, double y, double azimuth);

	//将平面坐标转换为车体坐标系
	_soPoint tranfers(double x, double y, double azimuth)
	{
		double resultX, resultY;
		long finalX, finalY;
		double cosa = cos(azimuth * PI_ / 180);
		double sina = sin(azimuth * PI_ / 180);
		resultX = x * cosa - y * sina;
		resultY = x * sina + y * cosa;
		finalX = (long)(resultX * 50.0 + 1500);
		finalY = (long)(resultY * 50.0 + 1000);
		_soPoint temp;
		temp.x = finalX;
		temp.y = finalY;
		return temp;
	}

    // UGV diff to meter
    // azimuth is degree
    _soPoint tranfersUGVCenter2UTM(double x, double y, double azimuth)
    {
        x = x/50.0;
        y = y/50.0;
        double cosa = cos(azimuth * PI_ / 180);
        double sina = sin(azimuth * PI_ / 180);

        _soPoint temp{
            .x=x * cosa + y * sina,
            .y=-x * sina + y * cosa
        };
        return temp;
    }
};
#endif