#include <sensor.h>

#include <iostream>

using namespace std;
using namespace cngicuvc;

/**
 * @brief: sensor类的构造函数
 * @description:
 * @param {*}
 * @return {*}
 */
sensor::sensor() : dilate_coe{1.0}, gridsize{0.2f}, L_coe{10.0}, L{300} {
  std::cout << "sensor\n";
}
/**
 * @brief: 析构函数
 * @description:
 * @param {*}
 * @return {*}
 */
sensor::~sensor() {}

void sensor::processSensorInfo() {
  //	processScan();
}

/**
 * @brief: 激光点云处理函数
 * @description:
 * @param {scaninfo} scan_array
 * @return {*}
 */
void sensor::processScan(scaninfo scan_array) {
  scan_used = scan_array;
  for (int i = 0; i < 720; i++) {
    // sqToMeter(scan_used.ScanInfoX[i], scan_used.ScanInfoY[i],
    //	fused_scan[i].x, fused_scan[i].y);

    new_scan_3000[i].x = scan_used.ScanInfoX[i];
    new_scan_3000[i].y = scan_used.ScanInfoY[i];
  }
  createLidarMask(cost_map);

  // new 720
  // generateNewScan(cost_map);
}

/**
 * @brief: 根据代价地图生成新的720个激光点
 * @description:
 * @param {Mat} map
 * @return {*}
 */
void sensor::generateNewScan(Mat map) {
  int length = map.rows;
  int width = map.cols;
  int car_x = width / 2;
  int car_y = length / 3;
  int max_r =
      sqrt((width / 2) * (width / 2) + (length * 2 / 3) * (length * 2 / 3));
  double sca_x = 3000.0 / width;
  double sca_y = 3000.0 / length;
  bool is_break = false;
  for (int i = 0; i < 720; i++) {
    is_break = false;
    for (int r = 1; r < max_r; r++) {
      int img_y = length - (car_y + r * sin_tbl[i]);
      int img_x = car_x + r * cos_tbl[i];

      if (img_x < 0) {
        img_x = 0;
        is_break = true;
      }
      if (img_x > width - 1) {
        img_x = width - 1;
        is_break = true;
      }
      if (img_y < 0) {
        img_y = 0;
        is_break = true;
      }
      if (img_y > length - 1) {
        img_y = length - 1;
        is_break = true;
      }

      if (map.at<uchar>(img_y, img_x) >= 230 || is_break) {
        int x_3000 = img_x * sca_x;
        int y_3000 = 2999 - img_y * sca_y;

        new_scan_3000[i].x = x_3000;
        new_scan_3000[i].y = y_3000;

        //				sqToMeter(x_3000, y_3000,
        // fused_scan[i].x, fused_scan[i].y);
        break;
      }
    }
  }
}

/**
 * @brief: 根据高斯核膨胀代价地图
 * @description:
 * @param {OutputArray} mask
 * @return {*}
 */

// int img_count = 0;

void sensor::createLidarMask(cv::OutputArray mask) {
  Mat LidarMask = Mat::zeros(L, L, CV_8UC1);
  LidarMask = 255;

  Mat lidarPoints = Mat(2, 721, CV_32FC1);

  for (int i = 0; i < 720; i++) {
    lidarPoints.at<float>(0, i) = (float)(scan_used.ScanInfoY[i] * 0.02 - 20.0);
    lidarPoints.at<float>(1, i) = (float)(30.0 - scan_used.ScanInfoX[i] * 0.02);
  }
  int x, y;
  Point pt[1][720];
  int arr[1];
  arr[0] = 720;
  for (int i = 0; i < 720; i++) {
    x = (int)(-lidarPoints.at<float>(0, i) / gridsize + L / 3.0 * 2.0);
    y = (int)(-lidarPoints.at<float>(1, i) / gridsize + L / 2.0);
    pt[0][i] = Point(y, x);
  }
  const Point* ppt[1] = {pt[0]};
  fillPoly(LidarMask, ppt, arr, 1, Scalar(0));

  // cv::imwrite("./" + to_string(img_count) +".png",LidarMask);

  Mat kernel = Mat::zeros(((int)(dilate_coe / gridsize)) * 2,
                          ((int)(dilate_coe / gridsize)) * 2, CV_8U);
  cv::circle(
      kernel,
      cv::Point((int)(dilate_coe / gridsize), (int)(dilate_coe / gridsize)),
      (int)(dilate_coe / gridsize), Scalar(255), -1);
  Mat LidarMask1m, LidarMask2m;
  // cv::dilate(LidarMask,LidarMask1m,kernel,cv::Point(-1,-1),1);
  // cv::dilate(LidarMask1m,LidarMask2m,kernel,cv::Point(-1,-1),1);
  cv::dilate(LidarMask, LidarMask2m, kernel, cv::Point(-1, -1), 1);
  Mat LidarMaskBlur;
  cv::GaussianBlur(
      LidarMask2m, LidarMaskBlur,
      cv::Size((int)(1.5 / gridsize) * 2 + 1, (int)(1.5 / gridsize) * 2 + 1),
      (int)(0.70 / gridsize), (int)(0.70 / gridsize), 0);
  // LidarMaskBlur = LidarMaskBlur/2;
  // LidarMask1m.copyTo(LidarMaskBlur,LidarMask1m);
  // LidarMaskBlur.copyTo(mask);
  // LidarMask.copyTo(mask);
  //  cv::imwrite("./blur" + to_string(img_count) +".png",LidarMaskBlur);

  // img_count++;
  LidarMaskBlur.copyTo(mask);
  // LidarMask2m.copyTo(mask);
}
