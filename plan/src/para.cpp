#include <fstream>
#include "para.h"
#include <iostream>
using namespace std;


#define DIS_THRE   (3.0*50) // 3.0 m

/**
 * @brief: 平行线上获取角度变化最大的点id
 * @description: 
 * @param {CvPoint} iline
 * @return {*}
 */
int getCorner(CvPoint iline[301])
{
	double thre = 5; // 0.1 m

	int startID = FindMinDisID(iline, 0, 300, 1500, 1000);
	int CornerID = 0;
	double tmp_max = -1;
	for(int i=startID; i<300; i++)
	{
		if(i > 0)
		{
			double deltaX_1 = iline[i].x - iline[i-1].x;
			double deltaX_2 = iline[i+1].x - iline[i].x;
			double deltaY_1 = iline[i].y - iline[i-1].y;
			double deltaY_2 = iline[i+1].y - iline[i].y;
			if(fabs(deltaX_1)<thre && fabs(deltaY_1)<thre)
			{
				continue;
			}
			if(fabs(deltaX_2)<thre && fabs(deltaY_2)<thre)
			{
				continue;
			}
			double tmp      = fabs(atan2(deltaX_1,deltaY_1) - atan2(deltaX_2,deltaY_2));
			if(tmp > tmp_max)
			{
				tmp_max = tmp;
				CornerID = i;
			}
		}
	}
	return CornerID;
}

/*
void paralane(CvPoint* lanetopara, CvPoint point, CvPoint* outputlane)
{
	double distancemin1 = 10000000000000000.0;
	double distance1;
	int nearcarindextemp;
	int xoffset,yoffset;	
	for(int j=0; j<301;j++)
	{
		distance1 = ((double)lanetopara[j].x - (double)point.x)*((double)lanetopara[j].x - (double)point.x)+((double)lanetopara[j].y - (double)point.y)*((double)lanetopara[j].y - (double)point.y);
		if(distance1<distancemin1)
		{
			distancemin1 = distance1;
			nearcarindextemp = j;
		}
	}
	xoffset = point.x - lanetopara[nearcarindextemp].x;
	yoffset = point.y - lanetopara[nearcarindextemp].y;
	
	for(int i=0;i<301;i++)
	{
		outputlane[i].x = lanetopara[i].x +  xoffset;
		outputlane[i].y = lanetopara[i].y +  yoffset;
		if(outputlane[i].x<=1)
			outputlane[i].x = 1;
		if(outputlane[i].x>2999)
			outputlane[i].x=2999;
		if(outputlane[i].y<=1)
			outputlane[i].y = 1;
		if(outputlane[i].y>2999)
			outputlane[i].y=2999;
	}
}
*/

/**
 * @brief: 删除距离小于阈值的点
 * @description: 
 * @param {CvPoint} iline
 * @param {CvPoint} oline
 * @return {*}
 */
int removeExcePts(CvPoint iline[301], CvPoint oline[301])
{
	double disdis = 0.0; // power 2
	disdis = (iline[0].x-iline[1].x)*(iline[0].x-iline[1].x) + (iline[0].y-iline[1].y)*(iline[0].y-iline[1].y);
	if(disdis > DIS_THRE*DIS_THRE)
	{
		for(int i=0; i<301; i++)
		{
			oline[i] = iline[i];
		}
		return -1;
	}
	else
	{
		int ocnt = 0;
		oline[ocnt++] = iline[0];
		oline[ocnt++] = iline[1];
		for(int i=2; i<301; i++)
		{
			disdis = (oline[ocnt-1].x-iline[i].x)*(oline[ocnt-1].x-iline[i].x) + (oline[ocnt-1].y-iline[i].y)*(oline[ocnt-1].y-iline[i].y);
			if(disdis < DIS_THRE*DIS_THRE)
			{
				oline[ocnt++] = iline[i];
			}
		}
		
		while(ocnt < 301)
		{
			oline[ocnt] = oline[ocnt-1];
			ocnt++;
		}
		return 0;
	}
}

/**
 * @brief: 删除距离过近的点
 * @description: 
 * @param {CvPoint} iline
 * @param {CvPoint} oline
 * @param {int} MoveThre
 * @return {*}
 */
int removeDup(CvPoint iline[301], CvPoint oline[301], int MoveThre)
{
	int i = 0;
	oline[i++] = iline[0];
	int j = 0;
	for(; i<301;)
	{
		CvPoint refpt = oline[i-1];
		for(j++; j<301; j++)
		{
			bool f1 = abs(iline[j].x - refpt.x) > MoveThre;
			bool f2 = abs(iline[j].y - refpt.y) > MoveThre;
			if(f1 || f2)
			{
				oline[i++] = iline[j];
				break;
			}
		}
		if(j>=300)
		{
			break;
		}
	}

	for(; i<301; i++)
	{
		oline[i] = oline[i-1];
	}
}


/**
 * @brief:获得gis结束位置
 * @description: 
 * @param {CvPoint} *GISRectify
 * @param {bool} &GISIndxFlg
 * @param {int} &GISStrtIndx
 * @param {int} &GISEndIndx
 * @return {*}
 */
int getGisStEd(CvPoint *GISRectify, bool &GISIndxFlg, int &GISStrtIndx, int &GISEndIndx)
{
	int GIS_SD_THRE_BIG = 2;
	int GIS_SD_THRE_SMALL = 1;
// 2.�ҵ�GIS���ϵ������յ�
	GISIndxFlg = true;
	GISStrtIndx = -1;
	GISEndIndx = -1;
	for(int i = 0; i<300; i++)
	{
		if( (fabs(GISRectify[i].x-GISRectify[i+1].x)>GIS_SD_THRE_BIG) || (fabs(GISRectify[i].y-GISRectify[i+1].y)>GIS_SD_THRE_BIG) )
		{
			GISStrtIndx = i+3; // �ɿ���
			break;
		}
	}
	for(int i = 300; i > 0; i--)
	{
		if( (fabs(GISRectify[i].x-GISRectify[i-1].x)>GIS_SD_THRE_BIG) || (fabs(GISRectify[i].y-GISRectify[i-1].y)>GIS_SD_THRE_BIG) )
		{
			GISEndIndx = i-5; // �ɿ���
			break;
		}
	}
		// 2.1.1�Ϸ��Լ��
	if(GISStrtIndx == -1)
	{
		GISIndxFlg = false;
		for(int i = 0; i<300; i++)
		{
			if( (fabs(GISRectify[i].x-GISRectify[i+1].x)>GIS_SD_THRE_SMALL) || (fabs(GISRectify[i].y-GISRectify[i+1].y)>GIS_SD_THRE_SMALL) )
			{
				GISStrtIndx = i+3;
				break;
			}
		}
		if(GISStrtIndx == -1)
		{
#ifdef PARA_DEBUG
			////ROS_ERROR("Can't find start point on the GIS rectify!");
#endif
			GISStrtIndx = 3;
		}
	}
		// 2.1.2�Ϸ��Լ��
	if(GISEndIndx == -1)
	{
		GISIndxFlg = false;
		for(int i = 300; i > 0; i--)
		{
			if( (fabs(GISRectify[i].x-GISRectify[i-1].x)>GIS_SD_THRE_SMALL) || (fabs(GISRectify[i].y-GISRectify[i-1].y)>GIS_SD_THRE_SMALL) )
			{
				GISEndIndx = i-5;
				break;
			}
		}
		if(GISEndIndx == -1)
		{
#ifdef PARA_DEBUG
			//ROS_ERROR("Can't find end point on the GIS rectify!");
#endif
			GISEndIndx = GISStrtIndx+75;
			if(GISEndIndx>300)
			{
				GISEndIndx = 300;
			}
		}
	}
		// 2.1.3�Ϸ��Լ��
	if( (GISEndIndx - GISStrtIndx <= 15) || (GISStrtIndx > 150) || (GISEndIndx < 80) )
	{
		GISIndxFlg = false;
#ifdef PARA_DEBUG
		////ROS_ERROR("GIS rectify start point and end point exception! GISStrtIndx = %d, GISEndIndx = %d", GISStrtIndx, GISEndIndx);
#endif
	}
}


/**
 * @brief: 获取最小距离序号
 * @description: 
 * @param {int} minID
 * @param {int} maxID
 * @param {double} centerX
 * @param {double} centerY
 * @return {*}
 */
int FindMinDisID(CvPoint2D64f* pts, int minID, int maxID, double centerX, double centerY)
{
	int mindisID = 0;
	double mindis = 100000000;
	for(int i = minID; i < maxID; i++)
	{
		double dis = sqrt
				(
						(pts[i].x - centerX)*(pts[i].x - centerX)+
						(pts[i].y - centerY)*(pts[i].y - centerY)
				);
		if(dis < mindis)
		{
			mindis = dis;
			mindisID = i;
		}
	}
	return mindisID;
}

/**
 * @brief: 获取最小距离序号
 * @description: 
 * @param {int} minID
 * @param {int} maxID
 * @param {int} centerX
 * @param {int} centerY
 * @return {*}
 */
int FindMinDisID(CvPoint* pts, int minID, int maxID, int centerX, int centerY)
{
	int mindisID = 0;
	double mindis = 100000000;
	for(int i = minID; i < maxID; i++)
	{
		double dis = sqrt
				(
						(double)
						(
								(pts[i].x - centerX)*(pts[i].x - centerX)+
								(pts[i].y - centerY)*(pts[i].y - centerY)
						)
				);
		if(dis < mindis)
		{
			mindis = dis;
			mindisID = i;
		}
	}
	return mindisID;
}


/**
 * @brief: 计算转弯曲率
 * @description: 
 * @param {CvPoint2D64f} P1
 * @param {CvPoint2D64f} P2
 * @param {CvPoint2D64f} P3
 * @return {*}
 */
double calcTurnRadius(CvPoint2D64f P1, CvPoint2D64f P2, CvPoint2D64f P3)
{
	// K-ON!
	double P2P1Power2 = (P2.y-P1.y)*(P2.y-P1.y) + (P2.x-P1.x)*(P2.x-P1.x);
	double P2P3Power2 = (P2.y-P3.y)*(P2.y-P3.y) + (P2.x-P3.x)*(P2.x-P3.x);
	double P1P3Power2 = (P1.y-P3.y)*(P1.y-P3.y) + (P1.x-P3.x)*(P1.x-P3.x);
	if(P2P1Power2 + P2P3Power2 > P1P3Power2)
	{
#ifdef PARA_DEBUG
		//ROS_ERROR("Turn radius is too small! P2P1Power2 = %lf, P2P3Power2 = %lf, P1P3Power2 = %lf", P2P1Power2, P2P3Power2, P1P3Power2);
#endif
	}

	double R = 0.0;
	double T1_x,T1_y,T2_x,T2_y;
	T1_x = -(P2.y-P1.y)/sqrt((P2.x-P1.x)*(P2.x-P1.x)+(P2.y-P1.y)*(P2.y-P1.y));
	T1_y =  (P2.x-P1.x)/sqrt((P2.x-P1.x)*(P2.x-P1.x)+(P2.y-P1.y)*(P2.y-P1.y));
	T2_x = -(P3.y-P2.y)/sqrt((P3.x-P2.x)*(P3.x-P2.x)+(P3.y-P2.y)*(P3.y-P2.y));
	T2_y =  (P3.x-P2.x)/sqrt((P3.x-P2.x)*(P3.x-P2.x)+(P3.y-P2.y)*(P3.y-P2.y));
	//if(T1_x*T2_y != T2_x*T1_y)
	if(fabs(T1_x*T2_y - T2_x*T1_y)>0.01)
		//R = (T1_y*(P2.x-P1.x) - T1_x*(P2.y-P1.y))/(T2_y*T1_x-T2_x*T1_y+0.00001);
		R = (T1_y*(P2.x-P1.x) - T1_x*(P2.y-P1.y))/(T2_y*T1_x-T2_x*T1_y);
	else
		R = 100000.0;
	return R;
}

cv::Point2d calcTwoMinTurnRadii(CvPoint* RoadPts)
// ����������Сת��뾶������ֵ��x����Ϊ��ת��y����Ϊ��ת
{
	CvPoint2D64f P1,P2,P3;
	double turn_radius = 0.0;
	double left_min_turn_radius = 10000000.0;
	double right_min_turn_radius = -10000000.0;
	int min_gis_pts_id = FindMinDisID(RoadPts,0,300,1500,1000);
	int fws_gis_pts_id = ((min_gis_pts_id+75)>300)?300:(min_gis_pts_id+75);
	int st(0);
	int ed(0);
	bool GISIndxFlg = false;
	int GISStrtIndx = -1;
	int GISEndIndx = -1;
	getGisStEd(RoadPts, GISIndxFlg, GISStrtIndx, GISEndIndx);
	if(GISIndxFlg)
	{
		st = GISStrtIndx + 5;
		ed = GISEndIndx - 5;
	}
	else
	{
		st = min_gis_pts_id + 5;
		ed = fws_gis_pts_id - 5;
	}
	for(int i=st; i<ed; i++)
	{
		P1.x = RoadPts[i-5].x;
		P1.y = RoadPts[i-5].y;
		P2.x = RoadPts[i].x;
		P2.y = RoadPts[i].y;
		P3.x = RoadPts[i+5].x;
		P3.y = RoadPts[i+5].y;
		if((fabs(P1.x -P2.x)<1 && fabs(P1.y-P2.y)<1 && fabs(P2.x- P3.x) <1 && fabs(P2.y- P3.y)<1) || (fabs(P1.x)<1 && fabs(P1.y)<1) || (fabs(P2.x)<1 && fabs(P2.y)<1) || (fabs(P3.x)<1 && fabs(P3.y)<1))
		// ����㿿��̫����������κ�һ�����복��̫��
			turn_radius = 0;
		else
		{
			turn_radius = calcTurnRadius(P1,P2,P3);
			// ���κ�ʱ��ʹ��ת��뾶ʱ����Ҫע�⵽����Ž����������ת��������ⲻ����Ϊ�ظ��丽���κκ���
			// !isnan(turn_radius)����Ϊ����һ����nan��not a number
			if(std::isnan(turn_radius))
			{
#ifdef PARA_DEBUG
				//ROS_ERROR("turn_radius is not a number!");
#endif
				continue;
			}
			
			if(turn_radius > 0)
			// ��ת
			{
				if(turn_radius < left_min_turn_radius)
				{
					left_min_turn_radius = turn_radius;
				}
			}
			else
			// ��ת
			{
				if(fabs(turn_radius) < fabs(right_min_turn_radius))
				{
					right_min_turn_radius = turn_radius;
				}
			}
		} // else
	} // for
	
	return cv::Point2d(left_min_turn_radius, right_min_turn_radius);
}

float calculate_line_curve(CvPoint* gis_center_line, int nearest_index,double current_distance, int dis_index)
{
    // current_distance是栅格坐标
    if (current_distance < 2/0.02){
        return 0.0;
    }

    // 初始化变量
    float max_angle_change = 0.0f;

    // 计算平均点间距
    float avg_point_distance = current_distance / (dis_index - nearest_index);

    // 选择适当的采样间隔（对于点密度不同的轨迹进行标准化）
    float sample_distance = 2.0f; // 采样间隔为0.3米
    int sampling_interval = std::max(1, static_cast<int>(std::round(sample_distance/0.02 / avg_point_distance)));

    float sum_angle = 0;
    float num = 0;

    // 根据采样间隔估算曲率
    if (dis_index - nearest_index >= 2 * sampling_interval + 1)
    {
        for (int i = nearest_index + 2 * sampling_interval; i <= dis_index; i += sampling_interval)
        {
            // 使用间隔 sampling_interval 的点来计算方向
            cv::Point2f vec1(gis_center_line[i - sampling_interval].x - gis_center_line[i - 2 * sampling_interval].x,
                             gis_center_line[i - sampling_interval].y - gis_center_line[i - 2 * sampling_interval].y);
            cv::Point2f vec2(gis_center_line[i].x - gis_center_line[i - sampling_interval].x,
                             gis_center_line[i].y - gis_center_line[i - sampling_interval].y);

            float len1 = cv::norm(vec1);
            float len2 = cv::norm(vec2);

            if (len1 < 1e-6 || len2 < 1e-6)
            {
                continue;
            }

            float angle1 = atan2(vec1.y, vec1.x);
            float angle2 = atan2(vec2.y, vec2.x);

            float angle_diff = std::abs(angle2 - angle1);
            if (angle_diff > M_PI)
            {
                angle_diff = 2 * M_PI - angle_diff;
            }
            max_angle_change = std::max(max_angle_change, angle_diff);
        }
    }
	   // 将弧度/米转换为度/米
	
    float equivalent_angle = max_angle_change * 180.0f / M_PI;
    // 返回缩放系数
    return equivalent_angle;
}

/*将gis中心线缩短至前方45米之内，并根据曲率在拐弯出，缩短距离*/
void adjustCenterLine(CvPoint* gis_center_line)
{
    // 第一步：找到离车辆最近的路径点，参考 SelectNearestWay 函数
    double distancemin = 1e7;
    int nearest_index = 0;
    float gis_total_dis = 0;
	float search_range = 45;  /*前方总长度45*/
	float calculate_curve_range = 15; /*根据前方10米远的距离缩放gis线长度*/
	float mincurve = 0.0; /*曲线段转角最小值*/
	float maxcurve = 50.0;/*曲线段转角最大值*/

    for (int i = 0; i < 301; i++)
    {
        double distance = std::sqrt(((double)gis_center_line[i].x - 1500) * ((double)gis_center_line[i].x - 1500) +
                                    ((double)gis_center_line[i].y - 1000) * ((double)gis_center_line[i].y - 1000));
        if (distance < distancemin)
        {
            distancemin = distance;
            nearest_index = i;
            gis_total_dis += distance;
        }
    }

    // 第二步：从最近点开始累加距离，累加距离小于45米
    double current_distance = 0.0;
    int search_range_index = 0;
  	int curve_range_index = 0;

	float range = search_range / 0.02;
    for (int i = nearest_index; i < 300; i++)
    {
        double dx = static_cast<double>(gis_center_line[i + 1].x - gis_center_line[i].x);
        double dy = static_cast<double>(gis_center_line[i + 1].y - gis_center_line[i].y);
        double segment_distance = std::sqrt(dx * dx + dy * dy);

        current_distance += segment_distance;
		
      	if (segment_distance != 0)
        {
            search_range_index = i;           
        }

        if (current_distance >= range) {
            break;
        }
    }
	std::cout <<"current_distance:"<<current_distance<<std::endl;

    // 第二步：从最近点开始累加距离，找到向前 10米的目标点
    
    range = calculate_curve_range / 0.02;
    current_distance = 0.0;
 
    for (int i = nearest_index; i < 300; i++)
    {
        double dx = static_cast<double>(gis_center_line[i + 1].x - gis_center_line[i].x);
        double dy = static_cast<double>(gis_center_line[i + 1].y - gis_center_line[i].y);
        double segment_distance = std::sqrt(dx * dx + dy * dy);

        current_distance += segment_distance;
   
        if (segment_distance != 0)
        {
            curve_range_index = i;            
        }
        if (current_distance >= range) {
            break;
        }
    }
    
    // 第三步
    float equivalent_angle = calculate_line_curve(gis_center_line, nearest_index,current_distance,curve_range_index);
	std::cout <<"equivalent_angle:"<<equivalent_angle <<std::endl;
    // 根据曲率计算衰减系数
    float curvature_decay = 1.0f;
	float decay_factor = 0.6;/*衰减因子*/
    if (equivalent_angle > mincurve)
    {
        float clamped_curve = std::min(maxcurve, equivalent_angle);
        curvature_decay = (maxcurve - clamped_curve) / (maxcurve - mincurve) *decay_factor;
    }

    int goal_index = (search_range_index-nearest_index) * curvature_decay + nearest_index;
	std::cout <<"goal_index:"<<goal_index<<std::endl;
	std::cout <<"nearest_index:"<<nearest_index<<std::endl;
	std::cout <<"search_range_index:"<<search_range_index<<std::endl;
	std::cout <<"curvature_decay:"<<curvature_decay<<std::endl;
	for(int i=goal_index;i <301;i++)
	{
		gis_center_line[i] = gis_center_line[goal_index];
	}
}

/**
 * @brief: 获取平行线
 * @description: 
 * @param {CvPoint} cline
 * @param {int} CurveDist
 * @param {int} leftlen
 * @param {int} rightlen
 * @param {CvPoint} plines
 * @param {int} &num
 * @param {int} &id
 * @param {int} &speedlimit
 * @return {*}
 */
int getParaLines(CvPoint cline[301], int CurveDist, int leftlen, int rightlen, CvPoint plines[100][301], int &num, int &id, int &speedlimit)
{
	adjustCenterLine(cline);
	// param
	//int CurveDist = 20; // 0.4m
	//int CrossThre = 100; // 2m
	int CrossThre = 50; // 1m
	int MoveThre = 8; // 0.16m
	int HalfMinNum = 1;
	float Wradius = 40; // Ҫ��
	float Wwide = 10; // Ҫ��
	int MinSpeed = 0;
	int MaxSpeed = 40000; // 40km/h

	int leftneednum = leftlen / CurveDist + 0.5;
	int rightneednum = rightlen / CurveDist + 0.5;

	CvPoint clineV2[301];
	removeDup(cline, clineV2, MoveThre);
	Point2d gisminradii = calcTwoMinTurnRadii(clineV2);
#ifdef PARA_DEBUG
	//ROS_ERROR("left_r = %lf, right_r = %lf", gisminradii.x, gisminradii.y);
#endif

	int i = 0;
	for(; i < leftneednum; i++)
	{
		double rtmp = gisminradii.x - (i+1) * CurveDist;
		if(rtmp < CrossThre)
		{
			break;
		}
	}
	int leftactunum = i;
	int lefttrannum = leftneednum - leftactunum;

	i = 0;
	for(; i<rightneednum; i++)
	{
		double rtmp = gisminradii.y + (i+1) * CurveDist;
		if(rtmp > -CrossThre)
		{
			break;
		}
	}
	int rightactunum = i;
	int righttrannum = rightneednum - rightactunum;


	if(leftactunum==0 && rightactunum==0)
	{
		leftactunum = HalfMinNum;
		rightactunum = HalfMinNum;
#ifdef PARA_DEBUG
		//ROS_ERROR("leftactunum==0 && rightactunum==0");
#endif
	}

	num = leftactunum + rightactunum + 1;
	id = leftactunum;
	double minr = abs(gisminradii.x);
	if(abs(gisminradii.y) < minr)
	{
		minr = abs(gisminradii.y);
	}
	int totalwide = leftlen + rightlen;
	speedlimit = Wradius * minr + Wwide * totalwide;
	if(speedlimit > MaxSpeed)
	{
		speedlimit = MaxSpeed;
	}
	else if(speedlimit < MinSpeed)
	{
		speedlimit = MinSpeed;
	}

	for(int i=0; i<301; i++)
	{
		plines[id][i] = clineV2[i];
	}

	int st = -1;
	int ed = -1;
	Point2d direction;
	for(int i=0; i<300; i++)
	{
		bool f1 = abs(clineV2[i].x - clineV2[i+1].x) > MoveThre;
		bool f2 = abs(clineV2[i].y - clineV2[i+1].y) > MoveThre;
		if(f1 || f2)
		{
			st = i;
			break;
		}
	}
	for(int i=300; i>0; i--)
	{
		bool f1 = abs(clineV2[i].x - clineV2[i-1].x) > MoveThre;
		bool f2 = abs(clineV2[i].y - clineV2[i-1].y) > MoveThre;
		if(f1 || f2)
		{
			ed = i;
			break;
		}
	}
#ifdef PARA_DEBUG
	//ROS_ERROR("st = %d, ed = %d", st, ed);
#endif
	if(st==-1 || st==ed || ed<3)
	{ // error!
#ifdef PARA_DEBUG
		//ROS_ERROR("st and ed error!");
#endif
		return -1;
	}

	for(int i=0; i<leftactunum; i++)
	{
		direction.x = clineV2[st+2].x - clineV2[st].x;
		direction.y = clineV2[st+2].y - clineV2[st].y;
		for(int j=0; j<=st; j++)
		{
			plines[i][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*CurveDist;
			plines[i][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*CurveDist;
		}

		for(int j=st+1; j<ed-1; j++)
		{
			direction.x = clineV2[j+2].x - clineV2[j].x;
			direction.y = clineV2[j+2].y - clineV2[j].y;
			plines[i][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*CurveDist;
			plines[i][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*CurveDist;
		}

		direction.x = clineV2[ed].x - clineV2[ed-2].x;
		direction.y = clineV2[ed].y - clineV2[ed-2].y;
		for(int j=ed-1; j<301; j++)
		{
			plines[i][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*CurveDist;
			plines[i][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*CurveDist;
		}
	}

	for(int i=0; i<rightactunum; i++)
	{
		direction.x = clineV2[st+2].x - clineV2[st].x;
		direction.y = clineV2[st+2].y - clineV2[st].y;
		for(int j=0; j<=st; j++)
		{
			plines[i+id+1][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*CurveDist;
			plines[i+id+1][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*CurveDist;
		}

		for(int j=st+1; j<ed-1; j++)
		{
			direction.x = clineV2[j+2].x - clineV2[j].x;
			direction.y = clineV2[j+2].y - clineV2[j].y;
			plines[i+id+1][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*CurveDist;
			plines[i+id+1][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*CurveDist;
		}

		direction.x = clineV2[ed].x - clineV2[ed-2].x;
		direction.y = clineV2[ed].y - clineV2[ed-2].y;
		for(int j=ed-1; j<301; j++)
		{
			plines[i+id+1][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*CurveDist;
			plines[i+id+1][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*CurveDist;
		}
	}
	
	//----------------------------translation---------------------------------
	if(lefttrannum != 0)
	{
		for(int i=num-1; i>=0; i--)
		{
			for(int j=0; j<301; j++)
			{
				plines[i+lefttrannum][j] = plines[i][j];
			}
		}
	}
	if(lefttrannum != 0)
	{
		//int id = getCorner(plines[lefttrannum]);
		int id = getCorner(clineV2);
#ifdef TRAN_DEBUG
		//ROS_WARN("left_corner_id = %d", id);
#endif
		if(id < 0)
			id = 0;
		if(id > 288)
			id = 288;
		direction.x = clineV2[id+2].x - clineV2[id].x;
		direction.y = clineV2[id+2].y - clineV2[id].y;
#ifdef TRAN_DEBUG
		//ROS_WARN("[left]dx = %lf, dy = %lf", direction.x, direction.y);
#endif
		for(int i=0; i<lefttrannum; i++)
		{
			for(int j=0; j<301; j++)
			{
				plines[i][j].x = plines[lefttrannum][j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*(lefttrannum-i)*CurveDist;
				plines[i][j].y = plines[lefttrannum][j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*(lefttrannum-i)*CurveDist;
			}
		}
	}
	if(righttrannum != 0)
	{
		//int id = getCorner(plines[lefttrannum+num-1]);
		int id = getCorner(clineV2);
#ifdef TRAN_DEBUG
		//ROS_WARN("right_corner_id = %d", id);
#endif
		if(id < 0)
			id = 0;
		if(id > 288)
			id = 288;
		direction.x = clineV2[id+2].x - clineV2[id].x;
		direction.y = clineV2[id+2].y - clineV2[id].y;
#ifdef TRAN_DEBUG
		//ROS_WARN("[right]dx = %lf, dy = %lf", direction.x, direction.y);
#endif
		for(int i=lefttrannum+num; i<lefttrannum+num+righttrannum; i++)
		{
			for(int j=0; j<301; j++)
			{
				plines[i][j].x = plines[lefttrannum+num-1][j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*(lefttrannum+num-1-i)*CurveDist;
				plines[i][j].y = plines[lefttrannum+num-1][j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*(lefttrannum+num-1-i)*CurveDist;
			}
		}
	}
	num = lefttrannum+num+righttrannum;
	id  = id + lefttrannum;

	for(int i=0; i<num; i++)
	{
		for(int j=0; j<301; j++)
		{
			CvPoint pt = plines[i][j];
			if(pt.x<1)
				plines[i][j].x = 1;
			if(pt.x>2999)
				plines[i][j].x = 2999;
			if(pt.y<1)
				plines[i][j].y = 1;
			if(pt.y>2999)
				plines[i][j].y = 2999;
		}
	}

/*
	CvPoint plinesV2[100][301];
	for(int i=0; i<num; i++)
	{
		removeExcePts(plines[i], plinesV2[i]);
	}
	for(int i=0; i<num; i++)
	{
		for(int j=0; j<301; j++)
		{
			plines[i][j] = plinesV2[i][j];
		}
	}
*/

#ifdef PARA_DEBUG
	//ROS_ERROR("num = %d", num);
	//ROS_ERROR("id = %d", id);
	//ROS_ERROR("speedlimit = %d", speedlimit);
#endif
#ifdef TRAN_DEBUG
	//ROS_WARN("--------------------------------getParaLines!-----------------------------------");
	//ROS_WARN("[need]left = %d, right = %d", leftneednum, rightneednum);
	//ROS_WARN("[actu]left = %d, right = %d", leftactunum, rightactunum);
	//ROS_ERROR("[tran]left = %d, right = %d", lefttrannum, righttrannum);
#endif

	return 0;
}

int getParaLine(CvPoint cline[301], CvPoint pt, CvPoint plines[3][301])
{
#ifdef PARA_DEBUG
	time_t t = time(0);
	char StartRunTimeString[100];
	strftime(StartRunTimeString, sizeof(StartRunTimeString), "%Y-%m-%d %X %A", localtime(&t));
	static string FileTime = StartRunTimeString;
	static long int SaveDataCnter(0);
	SaveDataCnter++;
	string FileName;
	string FileFullName;
#endif
#ifdef PARA_DEBUG
	FileName = "clineP2PDistances.txt";
	FileFullName = FileTime + " " + FileName;
	ofstream GISP2PDistancesObj(FileFullName.c_str(), ofstream::app);
	if(GISP2PDistancesObj.is_open())
	{
		GISP2PDistancesObj << "----------------------------------------------- " << SaveDataCnter << " -----------------------------------------------" << endl;
		for(int i = 0; i < 300; i++)
		{
			double distmp = sqrt(  (cline[i+1].x-cline[i].x)*(cline[i+1].x-cline[i].x)
			                      +(cline[i+1].y-cline[i].y)*(cline[i+1].y-cline[i].y)
			                    );

			GISP2PDistancesObj << "[" << i << "] " << "dist = " << (distmp/50) << " m" << endl;
		}
		GISP2PDistancesObj.close();
	}
	else
	{
		//ROS_ERROR("Couldn't open: GISP2PDistances.txt");
	}
#endif

	int outid = -1;
	int minID = FindMinDisID(cline, 0, 300, pt.x, pt.y);
	int CurveDist = sqrt((cline[minID].x-pt.x)*(cline[minID].x-pt.x)+(cline[minID].y-pt.y)*(cline[minID].y-pt.y));
	int LeftCurveDist = CurveDist;
	int RightCurveDist = CurveDist;
	int leftorright = 0;// 0-left
//--------------------------------------------------------------------------------------------------
	//int CrossThre = 100; // 2m
	int CrossThre = 50; // 1m
	int MoveThre = 8; // 0.16m

#ifdef PARA_DEBUG
	//ROS_ERROR("CurveDist = %d", CurveDist);
#endif

	CvPoint clineV2[301];
	removeDup(cline, clineV2, MoveThre);
	Point2d gisminradii = calcTwoMinTurnRadii(clineV2);
#ifdef PARA_DEBUG
	//ROS_ERROR("left_r = %lf, right_r = %lf", gisminradii.x, gisminradii.y);
#endif

	double rtmp = gisminradii.x - LeftCurveDist;
	if(rtmp < CrossThre)
	{
		LeftCurveDist = gisminradii.x - CrossThre;
	}
	if(LeftCurveDist < 0)
	{
		LeftCurveDist = 0;
	}

	rtmp = gisminradii.y + RightCurveDist;
	if(rtmp > -CrossThre)
	{
		RightCurveDist = -gisminradii.y - CrossThre;
	}
	if(RightCurveDist < 0)
	{
		RightCurveDist = 0;
	}

#ifdef PARA_DEBUG
	//ROS_ERROR("LeftCurveDist = %d, RightCurveDist = %d", LeftCurveDist, RightCurveDist);
#endif
	int id = 1;
	for(int i=0; i<301; i++)
	{
		plines[id][i] = clineV2[i];
	}

	int st = -1;
	int ed = -1;
	Point2d direction;
	for(int i=0; i<300; i++)
	{
		bool f1 = abs(clineV2[i].x - clineV2[i+1].x) > MoveThre;
		bool f2 = abs(clineV2[i].y - clineV2[i+1].y) > MoveThre;
		if(f1 || f2)
		{
			st = i;
			break;
		}
	}
	for(int i=300; i>0; i--)
	{
		bool f1 = abs(clineV2[i].x - clineV2[i-1].x) > MoveThre;
		bool f2 = abs(clineV2[i].y - clineV2[i-1].y) > MoveThre;
		if(f1 || f2)
		{
			ed = i;
			break;
		}
	}
	//printf("ccc\n");
#ifdef PARA_DEBUG
	//ROS_ERROR("st = %d, ed = %d", st, ed);
#endif
	if(st==-1 || st==ed || ed<3)
	{ // error!
#ifdef PARA_DEBUG
		//ROS_ERROR("st and ed error!");
#endif
		return outid;
	}

	for(int i=0; i<1; i++)
	{
		direction.x = clineV2[st+2].x - clineV2[st].x;
		direction.y = clineV2[st+2].y - clineV2[st].y;
		for(int j=0; j<=st; j++)
		{
			plines[i][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*LeftCurveDist;
			plines[i][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*LeftCurveDist;
		}

		for(int j=st+1; j<ed-1; j++)
		{
			direction.x = clineV2[j+2].x - clineV2[j].x;
			direction.y = clineV2[j+2].y - clineV2[j].y;
			plines[i][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*LeftCurveDist;
			plines[i][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*LeftCurveDist;
		}

		direction.x = clineV2[ed].x - clineV2[ed-2].x;
		direction.y = clineV2[ed].y - clineV2[ed-2].y;
		for(int j=ed-1; j<301; j++)
		{
			plines[i][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*LeftCurveDist;
			plines[i][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*(id-i)*LeftCurveDist;
		}
	}

	for(int i=0; i<1; i++)
	{
		direction.x = clineV2[st+2].x - clineV2[st].x;
		direction.y = clineV2[st+2].y - clineV2[st].y;
		for(int j=0; j<=st; j++)
		{
			plines[i+id+1][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*RightCurveDist;
			plines[i+id+1][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*RightCurveDist;
		}

		for(int j=st+1; j<ed-1; j++)
		{
			direction.x = clineV2[j+2].x - clineV2[j].x;
			direction.y = clineV2[j+2].y - clineV2[j].y;
			plines[i+id+1][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*RightCurveDist;
			plines[i+id+1][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*RightCurveDist;
		}

		direction.x = clineV2[ed].x - clineV2[ed-2].x;
		direction.y = clineV2[ed].y - clineV2[ed-2].y;
		for(int j=ed-1; j<301; j++)
		{
			plines[i+id+1][j].x = clineV2[j].x - direction.y/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*RightCurveDist;
			plines[i+id+1][j].y = clineV2[j].y + direction.x/sqrt(direction.x*direction.x+direction.y*direction.y)*-(i+1)*RightCurveDist;
		}
	}

	for(int i=0; i<3; i++)
	{
		for(int j=0; j<301; j++)
		{
			CvPoint pt = plines[i][j];
			if(pt.x<1)
				plines[i][j].x = 1;
			if(pt.x>2999)
				plines[i][j].x = 2999;
			if(pt.y<1)
				plines[i][j].y = 1;
			if(pt.y>2999)
				plines[i][j].y = 2999;
		}
	}

	int leid = FindMinDisID(plines[0], 0, 300, pt.x, pt.y);
	int riid = FindMinDisID(plines[2], 0, 300, pt.x, pt.y);
	int ledis = sqrt((plines[0][leid].x-pt.x)*(plines[0][leid].x-pt.x)+(plines[0][leid].y-pt.y)*(plines[0][leid].y-pt.y));
	int ridis = sqrt((plines[2][riid].x-pt.x)*(plines[2][riid].x-pt.x)+(plines[2][riid].y-pt.y)*(plines[2][riid].y-pt.y));
#ifdef PARA_DEBUG
	//ROS_ERROR("left_dis = %d, right_dis = %d", ledis, ridis);
#endif
	if(ledis > ridis)
	{
		outid = 2;
	}
	else
	{
		outid = 0;
	}
	/*
	CvPoint plinesV2[3][301];
	for(int i=0; i<3; i++)
	{
		removeExcePts(plines[i], plinesV2[i]);
	}
	for(int i=0; i<3; i++)
	{
		for(int j=0; j<301; j++)
		{
			plines[i][j] = plinesV2[i][j];
		}
	}
*/

	//printf("ddd\n");
	return outid;
}
