#ifndef AVOID_OBSTACLE_H
#define AVOID_OBSTACLE_H

#include <opencv/cv.h>
#include <opencv/highgui.h>
#include <stdio.h>
#include <math.h>
#include <list>


using namespace std;

//用于导航圆中根据模式限速
extern int avoidobstacle_gis_status;
extern int avoidobstacle_hole_flag;
//弹坑、障碍限速
extern double obstacle_hole_speed;

namespace cngicuvc
{
	class avoidobstacle{
	public:
		avoidobstacle();
		~avoidobstacle();
		void processLaser(CvPoint roadpts[301]);


		CvPoint roadpts_laser[301];
		float FAN_INV[721]; //ÕÏ°­Îïµã·ŽÉšÃèÉÈÇøŸØÕó
		float FAN_INV_3000[721]; //ÕÏ°­Îïµã·ŽÉšÃèÉÈÇøŸØÕó(3000×ø±êÏµ)
		CvPoint Candid_Hope[38][64]; //Œ«ÏÞÕÏ°­ÎïµÄË÷ÒýŸØÕó
		int planning_level;//¹æ»®²ãÊýÓÃÓÚËÙ¶ÈÏÞÖÆ
		CvPoint2D32f PATH_PLANNING_POINT[38];//Â·Ÿ¶¹æ»®µã
		int PATH_SECT[38];
		CvPoint2D32f fused_scan[1000];
		int RoamDirection;
		int gps_x;
		int gps_y;
		long speed_laser;
		bool is_estop;
		double variance_;
		bool follow_gis_navCircle_;
		long speed_limit;   //导航圆限速
	private:
		const double PI;
		int TargetPointDiss;
		float GPS_X;
		float GPS_Y;
		int NearCarIndex3;
		double distance_min3;
		double distance3;
		int corner;
		double angle_int;
		double pointangle_diff2;
		double distance_corner;
	};
}
#endif
