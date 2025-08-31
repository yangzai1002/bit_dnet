//
// Created by inin on 19-5-21.
//

#ifndef XGLLROBOT_FRAME_H
#define XGLLROBOT_FRAME_H

#include <opencv2/opencv.hpp>
#include <math.h>

namespace cngicuvc{
    class frame{
    public:
        frame();
        ~frame();

        void sqToMeter(int a, int b, float &x, float &y);
        void meterToSq(double x, double y, int &a, int &b);
        void doRT2(int src_x, int src_y, int &dst_x, int &dst_y,
                   double T_NEx_src, double T_NEy_src, double sin_src, double cos_src,
                   double T_NEx_dst, double T_NEy_dst, double sin_dst, double cos_dst);
        CvPoint enuToSq(double x, double y, double x0, double y0, double azimuth);
        CvPoint2D64f conv3000toENU(int x, int y, double x0, double y0, double azimuth );
    private:
        const double PI;
    };
}
#endif //XGLLROBOT_FRAME_H
