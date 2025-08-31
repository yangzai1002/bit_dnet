#include "lateral_control.h"  //引用横向控制头文件

LATERAL::LATERAL(float Strategy_[5][5], float X1_[5], float X2_[5])  //构造函数
{
    cout<<"LATERAL::INIT"<<endl;    //输出类初始化信号

    out_angle = 50.0;               //初始化输出转角为中值
    out_speedgoal = 0.0;            //初始化输出速度为0

    DFar = 0.0;                     //初始化最远点为0
    kp_angle = 0.84;                //初始化角度kp
    kp_position = 84.0;//78.0;ysc-2021-8-23//zhongzai 95,qingzai72
    qianzhan_angle = 6.0;//meter 6
    qianzhan_position = 2.0;//0.4;ysc-2021-8-23//meter 1.0
    speedK = 100.0;
    
    err_angle = 0;                  //初始化角度误差
    err_position = 0;               //初始化位置误差
    IndexOfControlPoint_angle = 0;  //初始化角度控制点序号
    IndexOfCarCenter = 0;           //初始化车辆中心位置序号
    IndexOfControlPoint_position = 0;//初始化位置控制点序号
    IndexOfFarPoint = 300;          //初始化最远点序号

    Strategy = new float*[5];       //初始化模糊表
    X1 = new float[5];              //初始化转角模糊量
    X2 = new float[5];              //初始化最远点模糊量
    for(int i = 0; i<5; i++)        //初始化模糊表一维
       Strategy[i] = new float[5];
    for(int i = 0; i<5; i++)        //初始化模糊表二维
       for(int j = 0; j<5; j++)
          Strategy[i][j] = Strategy_[i][j];
    for(int i = 0; i<5; i++)        //初始化转角模糊量
          X1[i] = X1_[i];
    for(int i = 0; i<5; i++)        //初始化最远点模糊量
          X2[i] = X2_[i];
}

float LATERAL::Fuzzy(float Feedback1, float Feedback2){  //模糊计算函数
    float* A1 = new float[5]{0,0,0,0,0};                 //初始化中间值
    float* A2 = new float[5]{0,0,0,0,0};
 
    if (Feedback1 < X1[0]){                              //第一区间判断（x1）
       A1[0] = 1; 
       A1[1] = 0;
       A1[2] = 0;
       A1[3] = 0;
       A1[4] = 0;
    }
    else if (Feedback1 < X1[1]){                         //第二区间判断（x1）
       A1[0] = TwoPointLine(X1[1], X1[0], Feedback1);
       A1[1] = TwoPointLine(X1[0], X1[1], Feedback1);
       A1[2] = 0;
       A1[3] = 0;
       A1[4] = 0;
    }
    else if (Feedback1 < X1[2]){                         //第三区间判断（x1）
       A1[0] = 0;
       A1[1] = TwoPointLine(X1[2], X1[1], Feedback1);
       A1[2] = TwoPointLine(X1[1], X1[2], Feedback1);
       A1[3] = 0;
       A1[4] = 0;
    }
    else if (Feedback1 < X1[3]){                         //第四区间判断（x1）
       A1[0] = 0;
       A1[1] = 0;
       A1[2] = TwoPointLine(X1[3], X1[2], Feedback1);
       A1[3] = TwoPointLine(X1[2], X1[3], Feedback1);
       A1[4] = 0;
    }
    else if (Feedback1 < X1[4]){                         //第五区间判断（x1）
       A1[0] = 0;
       A1[1] = 0;
       A1[2] = 0;
       A1[3] = TwoPointLine(X1[4], X1[3], Feedback1);
       A1[4] = TwoPointLine(X1[3], X1[4], Feedback1);
     }
     else{                                               //第六区间判断
       A1[0] = 0;
       A1[1] = 0;
       A1[2] = 0;
       A1[3] = 0;
       A1[4] = 1;
     }

     if (Feedback2 < X2[0]){                             //第一区间判断（x2）
       A2[0] = 1;
       A2[1] = 0;
       A2[2] = 0;
       A2[3] = 0;
       A2[4] = 0;
     }
     else if (Feedback2 < X2[1]){                        //第二区间判断（x2）
       A2[0] = TwoPointLine(X2[1], X2[0], Feedback2);
       A2[1] = TwoPointLine(X2[0], X2[1], Feedback2);
       A2[2] = 0;
       A2[3] = 0;
       A2[4] = 0;
     }
     else if (Feedback2< X2[2]){                         //第三区间判断（x2）
       A2[0] = 0;
       A2[1] = TwoPointLine(X2[2], X2[1], Feedback2);
       A2[2] = TwoPointLine(X2[1], X2[2], Feedback2);
       A2[3] = 0;
       A2[4] = 0;
     }
     else if (Feedback2 < X2[3]){                        //第四区间判断（x2）
       A2[0] = 0;
       A2[1] = 0;
       A2[2] = TwoPointLine(X2[3], X2[2], Feedback2);
       A2[3] = TwoPointLine(X2[2], X2[3], Feedback2);
       A2[4] = 0;
     }
     else if (Feedback2 < X2[4]){                        //第五区间判断（x2）
       A2[0] = 0;
       A2[1] = 0;
       A2[2] = 0;
       A2[3] = TwoPointLine(X2[4], X2[3], Feedback2);
       A2[4] = TwoPointLine(X2[3], X2[4], Feedback2);
     }
     else{                                               //第六区间判断（x2）
       A2[0] = 0;
       A2[1] = 0;
       A2[2] = 0;
       A2[3] = 0;
       A2[4] = 1;
    }
    float Sum = 0;                                       //二维累计模糊结果
    for (int i = 0; i < 5; i++)
       for (int j = 0; j < 5; j++)
          Sum += A1[i] * A2[j] * Strategy[i][j];
    delete[] A1;                                         //释放new的内存
    delete[] A2;
    return Sum;                                          //输出结果
}

float LATERAL::TwoPointLine(float x0, float x1, float x){   //线性插值函数
    float y = (x - x0) / (x1 - x0);                         //注意x1与x0要不同
     return y;
}
// 横纵向计算函数
void LATERAL::compute(vector<Point2d>& roadpoints, float SpeedLimit, float SpeedNow, unsigned char drive_mode_){
    err_position = 0;               //初始化位置误差为0
    IndexOfControlPoint_angle = 0;
    IndexOfCarCenter = 0;
    IndexOfControlPoint_position = 0;
    IndexOfFarPoint = 300;
    
    if(drive_mode_ == 7 || drive_mode_ == 4){
      qianzhan_angle = SpeedNow/40.0 * 32.0;              //前瞻角(距离)和速度有关
    }else{
      qianzhan_angle = SpeedNow/40.0 * 32.0 + 5.0;              //前瞻角(距离)和速度有关
    }
    
    if(qianzhan_angle<3.8) qianzhan_angle = 3.8;//限幅
    if(qianzhan_angle>35.0) qianzhan_angle = 35.0;
    
    //int step = 0;
    float distance = 0;             //初始化各种距离
    float distance_min = 1000.0;
    float distance_max = 0.0;
    float distance_sum = 0.0;
    for (int i = 0; i < roadpoints.size(); i++){      //计算到原点的距离
       distance = sqrt(roadpoints[i].x * roadpoints[i].x + roadpoints[i].y * roadpoints[i].y);
       if (distance < distance_min){
          IndexOfCarCenter = i;
          distance_min = distance; //最短的距离是汽车中心
       }
    }
    distance = 0;
    for (int i = IndexOfCarCenter; i < 300; i++){//求汽车到最前方的距离
        float dx = roadpoints[i + 1].x - roadpoints[i].x;
        float dy = roadpoints[i + 1].y - roadpoints[i].y;
       distance = sqrt(dx * dx + dy * dy);
       distance_sum += distance;                   //距离累计
       if (distance_sum >= qianzhan_angle && IndexOfControlPoint_angle == 0) IndexOfControlPoint_angle = i;
       if (distance_sum >= qianzhan_position && IndexOfControlPoint_position == 0) IndexOfControlPoint_position = i;
        //记录何处为前瞻
       distance = sqrt(roadpoints[i].x * roadpoints[i].x + roadpoints[i].y * roadpoints[i].y);
       if (distance > distance_max && distance_sum <= 35){
          IndexOfFarPoint = i;
          distance_max = distance;//最大距离值
       }
    }
    if (IndexOfControlPoint_angle == 0) IndexOfControlPoint_angle = 300;      //防止索引失败
    if (IndexOfControlPoint_position == 0) IndexOfControlPoint_position = 300;

    float disX = roadpoints[IndexOfControlPoint_angle].x - roadpoints[IndexOfCarCenter].x;//前瞻到汽车距离
    float disY = roadpoints[IndexOfControlPoint_angle].y - roadpoints[IndexOfCarCenter].y;
    if ( (disX>0) && (disY>0) ){
       err_angle = 180.0 * (atan(disX / disY)) / D_PI;          //左负右正
    }
    else if ((disX < 0) && (disY > 0)){
       err_angle = 180.0 * (atan(disX / disY)) / D_PI;
    }
    else if ((disX < 0) && (disY < 0)){
       err_angle = 180.0 * (atan(disX / disY)) / D_PI;
       err_angle = err_angle - 180.0;
    }
    else if ((disX > 0) && (disY < 0)){
       err_angle = 180.0 *(atan(disX / disY)) / D_PI;
       err_angle = err_angle + 180.0;
    }
    else if ((disX == 0) && (disY > 0)){
       err_angle = 0;
    }
    else if ((disX == 0) && (disY < 0)){
       if(roadpoints[IndexOfControlPoint_angle].x >= 0)
          err_angle = 180.0;
       else
          err_angle = -180.0;
    }
    else if ((disX > 0) && (disY == 0)){
          err_angle = 90.0;
    }
    else if ((disX < 0) && (disY == 0)){
          err_angle = -90.0;
    }
    else{
          err_angle = 0.0;
    }

    for (int i = IndexOfCarCenter; i <= IndexOfControlPoint_position; i++){
          err_position += roadpoints[i].x;//位置误差：1米内横向位置和原点的差的和
    }
    if ((1 + IndexOfControlPoint_position - IndexOfCarCenter) != 0){
          err_position = err_position / (1 + IndexOfControlPoint_position - IndexOfCarCenter);//均值
    }
    else{
          err_position = 0;
    }
	
    float Kp_angle_f = 0;
    if(SpeedNow <= 15.0)
        Kp_angle_f = kp_angle * (55.0 - fabs(SpeedNow)) / 55.0;    //Kp参数线性衰减
    else 
        Kp_angle_f = kp_angle * (44.1 - fabs(SpeedNow)) / 40.0;
    float Kp_position_f = 0.0;    
    if(SpeedNow <= 25.0)
        Kp_position_f = kp_position * ((30.0 - fabs(SpeedNow)) / 30.0);
    else
        Kp_position_f = kp_position * ((40.0 - fabs(SpeedNow)) / 40.0);

    //if(fabs(SpeedNow)<5.0)
    //	Kp_position_f = kp_position * ((30.0 - fabs(SpeedNow)) / 30.0);
    //else
    //	Kp_position_f = kp_position * ((56.0 - fabs(SpeedNow)) / 56.0)*((56.0 - fabs(SpeedNow)) /56.0);
    if (Kp_angle_f < 0.1) Kp_angle_f = 0.1;              //限幅
    if (Kp_position_f < 3) Kp_position_f = 3;
    
    if (SpeedLimit > 0.0){                //前进                       
       out_angle = 50.0 + Kp_angle_f * err_angle + Kp_position_f * err_position/10.0;
       cout << "angle out： "<< Kp_angle_f * err_angle  << endl;
       cout << "position out： "<< Kp_position_f * err_position/10.0  << endl;
    }
    else if (SpeedLimit < 0.0){           //倒车
       if (err_angle > 0){
          err_angle = 180.0 - err_angle;
       }
       else if (err_angle < 0){
          err_angle = -180.0 - err_angle;
       }
       out_angle = 50.0 + kp_angle * err_angle + kp_position * err_position/10.0;
     }
     else{
       out_angle = 50.0;
     }

     if (out_angle > 100.0){        //z转向限制幅度
       out_angle = 100.0;
     }
     if (out_angle < 0.0){
       out_angle = 0.0;
     }

     DFar = roadpoints[IndexOfFarPoint].y;  

     if(drive_mode_ == 7)//跟车
         out_speedgoal = speedK / 100.0 * Fuzzy(fabs(out_angle-50.0),roadpoints[IndexOfFarPoint].y) * SpeedLimit;
     else
         out_speedgoal = speedK / 100.0 * Fuzzy(fabs(out_angle-50.0),roadpoints[IndexOfFarPoint].y);
     if (SpeedLimit > 0.0){
         if(drive_mode_ == 7 || drive_mode_ == 4)//跟车
            out_speedgoal = speedK / 100.0 * Fuzzy(fabs(out_angle-50.0),roadpoints[IndexOfFarPoint].y) * SpeedLimit;
         else
            out_speedgoal = speedK / 100.0 * Fuzzy(fabs(out_angle-50.0),roadpoints[IndexOfFarPoint].y);
         out_speedgoal=SpeedNow+(out_speedgoal-SpeedNow);
     }
     else if (SpeedLimit < 0.0){
        
        out_speedgoal = -speedK / 100.0 * Fuzzy(fabs(out_angle-50.0),-roadpoints[IndexOfFarPoint].y);
        out_speedgoal=-(abs(SpeedNow)+0.3*(abs(out_speedgoal)-abs(SpeedNow)));
     }
     else{
        out_speedgoal = 0.0;
     }
     
     if(abs(out_speedgoal)>abs(SpeedLimit))     //速度限制幅度
         out_speedgoal = SpeedLimit;
	if(drive_mode_ == 5){//raozhuang
		if(abs(err_angle) > 55 && abs(err_angle) <= 180 && (fabs(SpeedNow) < 10)){  //45
			 out_speedgoal = 0;//原地转向速度置0,
			 out_angle = 100 - out_angle;   //右~左 ，0~100
			if(out_angle >= 50.0) out_angle = 100;
			if(out_angle < 50.0) out_angle = 0;

		}else{out_angle = 100 - out_angle;}   //右~左 ，0~100
	}else{
		if(abs(err_angle) > 45 && abs(err_angle) <= 180 && (fabs(SpeedNow) < 8.0) 
		&& (startdistance <5.0)){  //45
			//out_speedgoal = 0;//原地转向速度置0,
			out_angle = 100 - out_angle;   //右~左 ，0~100
			if(out_angle >= 50.0) out_angle = 100;
			if(out_angle < 50.0) out_angle = 0;
		}else{out_angle = 100 - out_angle;}   //右~左 ，0~100
	}	    
    //out_angle = 100 - out_angle;  
}
