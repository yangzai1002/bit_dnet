#pragma once

#include <opencv/cv.h>
#include <opencv/highgui.h>
#include <stdio.h>
#include <math.h>
#include <list>

using namespace std;
using namespace cv;

int getGisStEd(CvPoint *GISRectify, bool &GISIndxFlg, int &GISStrtIndx, int &GISEndIndx);
double calcTurnRadius(CvPoint2D64f P1, CvPoint2D64f P2, CvPoint2D64f P3);
cv::Point2d calcTwoMinTurnRadii(CvPoint* RoadPts);
int FindMinDisID(CvPoint2D64f* pts, int minID, int maxID, double centerX, double centerY);
int FindMinDisID(CvPoint* pts, int minID, int maxID, int centerX, int centerY);
int getParaLines(CvPoint cline[301], int CurveDist, int leftlen, int rightlen, CvPoint plines[100][301], int &num, int &id, int &speedlimit);
int getParaLine(CvPoint cline[301], CvPoint pt, CvPoint plines[3][301]);
float calculate_line_curve(CvPoint* gis_center_line, int nearest_index,double current_distance, int dis_index);
void adjustCenterLine(CvPoint* gis_center_line);
