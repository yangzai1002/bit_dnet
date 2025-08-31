//
// Created by inin on 19-5-21.
//

#ifndef XGLLROBOT_SENSOR_H
#define XGLLROBOT_SENSOR_H

#include <opencv/cv.h>
#include <opencv/highgui.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <boost/array.hpp>
#include "frame.h"
#include "structure.h"

using namespace cv;

namespace cngicuvc{
    class sensor : public frame{
    public:
        sensor();
        ~sensor();

        cv::Mat cost_map;
        CvPoint new_scan_3000[720];

        void processSensorInfo();
        void processScan(scaninfo scan_array);
        void generateNewScan(Mat map);
        //void createLidarMask(boost::array<int32_t, 720> ScanInfoX,  boost::array<int32_t, 720> ScanInfoY, cv::OutputArray mask);
        void createLidarMask(cv::OutputArray mask);
    private:
        scaninfo scan_used;
        double dilate_coe;
        float gridsize;
        float L_coe;
        int L;
        double sin_tbl[720];
        double cos_tbl[720];
    };
}
#endif //XGLLROBOT_SENSOR_H
