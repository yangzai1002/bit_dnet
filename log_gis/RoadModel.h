#ifndef ROAD_MODEL_H
#define ROAD_MODEL_H
#include <fstream>
#include <vector>
#include <sstream>
#include <iostream>
#include <string>
#include <stdio.h>
#include <algorithm>
#include <memory>
#include <iomanip>
#include <math.h>

#define NAVIGATIONPOINTMAX 200000
#define PI_ 3.141592653589793
#define   GOAHEAD 0
#define INSDATALEN 71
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
using namespace std;
class RoadModel
{
    public:
        double x;
        double y;//道路中心点坐标
        double angle[10];//每条道路的方向角
        int n;//此路口包含的道路数量
        double x_new[NAVIGATIONPOINTMAX];
        double y_new[NAVIGATIONPOINTMAX];//生成的行驶线路坐标
        double TaskPointX[NAVIGATIONPOINTMAX];
        double TaskPointY[NAVIGATIONPOINTMAX];
        //float speedlimit[NAVIGATIONPOINTMAX];//0506 hong speedlimit
        int Task_Num;
        double startx;
        double starty;//行驶轨迹起点的坐标
        double endx;
        double endy;//行驶轨迹终点的坐标
        long WholeNumberOfNavigationPoints;    //所有导航点的个数
        double step_lenth;
        int status = GOAHEAD;//路口的行驶情况，0是直行，1是左转，2是右转
        char deratedflag; 
        int index[10];//保存按angle的大小排序的结果，即index[0]是angle最小的那条路的序号
        int reverse_index[10];//reverse_index[0]为angle[0]的大小序号，若为1即为第二小的道路
        long start_search_index;
        long end_search_index;//确定当前位置的范围
        double azimuth;
        double Angle_For_Turning;//判断直行还是转向的角度阈值
        int Number_of_Overlap_Road;//1024 如果出现重复路段，该变量选择当前处在第几圈，1代表第一圈  目前只支持2圈重合
        long Index_Align[NAVIGATIONPOINTMAX];//判断是否校正的序号1028
        long present_point_index;
        long last_present_point_index;
        double distance_for_search_index;//在当前点前后左右各60米找寻发送的点，并确认start_search_index，end_search_index
        int index_difference_for_present_index;//按序号找点方法的区间大小
        int min_index;
        int second_min_index;

        /// @brief 是否为只匹配ID的模式
        bool only_id_match_flag;
        /// @brief 只匹配id模式，第一次匹配的标志
        bool only_id_match_first_flag;
        /// @brief 只匹配id模式，第一次匹配时，匹配id的最大序号
        long int only_id_match_first_end_id;
    public: 
        RoadModel();
        void dispose();
        void hermite(double startx, double starty, double endx, double endy, double anglestart, double angleend, double distance);//赫米特插值
        double TwoPointLine_y(double x0, double x1, double y0, double y1, double x);
        double TwoPointLine_x(double x0, double x1, double y0, double y1, double y);
        //两点直线插入导航点
        void TwoPointLine(double startx, double starty, double endx, double endy);//构造两点直线
        void startpoint(double startx, double starty);//起点插值直接用初始点
        void endpoint(double endx, double endy);//终点插值直接用初始点
        int find_present_index(double present_x, double present_y);//找离当前点最近和次近的点（为了防止重复路段）
        void find_send_points(double present_x, double present_y, int Find_Whole);//找寻要发送的点
        long find_present_point(long start, long end, double present_x, double present_y, int Find_Whole);
        long find_present_point_only_distance(long start, long end, double present_x, double present_y);
        double getangle(double detax, double detay);
        /**
         * @brief  是否只匹配ID
         * @return true 
         */
        bool enable_only_id_match_flag();
        /**
         * @brief  设置只匹配ID 是否为第一次匹配
         * @return true 
         */
        bool set_only_id_match_first_flag(bool flag);
};
#endif