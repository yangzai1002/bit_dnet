//
// Created by inin on 19-7-1.
//

#ifndef XGLLROBOT_PARA_PLAN_H
#define XGLLROBOT_PARA_PLAN_H

#include <opencv/cv.h>
#include <opencv/highgui.h>
#include <stdio.h>
#include <math.h>
#include <list>
#include <iostream>
namespace cngicuvc{
    class para_plan{
    public:
        para_plan();
        CvPoint sent_pts[301];
        CvPoint sent_pts_last[301];
        cv::Mat cost_map;
        long MaxSpeedGoal;
        double g_distancefront;
        bool is_estop;
    public:
        int SelectNearestWay(CvPoint plines[100][301], int lines_num);
        void SelectSentWay(CvPoint plines[100][301], int lines_num, int nearest_id, int center_id);
        long int processGisSpeed();
        void updateMap(cv::Mat _cost_map){
            _cost_map.copyTo(cost_map);
        }

        const  long int MY_INF;
        float  Rulecostweight2;//0.50f;
        double DistancecostMax2_Min;
        double DistancecostMax2_Max;
        double DistancecostMax2; // If TREK message is available, this parameter is fully
                                        // determined by TREK;
        double Obstaclecostweight2;

    private:
        float g_best_id;
        float g_best_id_last;

        // ****** debug ******//
        bool print_cost;
        bool print_speed;

        double linecostdistance; // If TREK message is available, this parameter is fully
                                        // determined by TREK;
        float frontoffset;//04 17
        float L_coe;



        // ******* speed calculate ****** //
        const double PI;
        long sent_speed;
        int estop_cnt;
		
    private:
        double CaculateObstaclecost1(CvPoint* pathway, double &neardistance, double& cost_max);
        double CaculateObstaclecost2(CvPoint* pathway, double &neardistance, double& cost_max);
        double getLineCost(CvPoint* pts, int start, double& cost_max);
    };
}


#endif //XGLLROBOT_PARA_PLAN_H
