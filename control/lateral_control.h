#include <opencv2/opencv.hpp>  //图像处理库
#include <iostream>  //标准输入输出库
#include <math.h>  //数学库
#define D_PI 3.1415926536f  //圆周率宏定义

using namespace std;    //std命名空间
using namespace cv;     //opencv命名空间

class LATERAL   //横向控制器类
{
public:
    LATERAL(float Strategy_[5][5], float X1_[5], float X2_[5]);     //构造函数
    
public:

    float err_angle;    //角度误差
    float err_position; //位置误差
    float out_angle;    //输出转角
    float out_speedgoal;    //输出速度
    float DFar;         //最远点

    float** Strategy;   //模糊表指针
    float* X1;          //模糊表横轴
    float* X2;          //模糊表纵轴

    double startdistance=100.0; //开始距离
    float kp_angle;     //角度kp
    float kp_position;  //位置kp
    float qianzhan_angle;//meter
    float qianzhan_position;//meter
    float speedK;       //速度转换

    int IndexOfControlPoint_angle;      //角度控制点序号
    int IndexOfCarCenter;               //车辆中心点序号
    int IndexOfControlPoint_position;   //位置控制点序号
    int IndexOfFarPoint;                //最远点序号

    float TwoPointLine(float x0, float x1, float x);        //线性插值函数
    
public:    
    void compute(vector<Point2d> &roadpoints, float SpeedLimit, float SpeedNow, unsigned char drive_mode_); //横纵向计算函数
    float Fuzzy(float Feedback1, float Feedback2);      //模糊计算函数

};
