#ifndef ROAD_TOPICS_H
#define ROAD_TOPICS_H

#include <sys/types.h>
#include <stdint.h>
#include <string>
#include <vector>
#include "timestamp.h"
#include "ugv_topics.h"
#define  ADDR_ROADEDGE_DETECT_CAMBRICON_IPC "ipc:///tmp/ADDR_ROADEDGE_DETECT_CAMBRICON_IPC" //zju

using namespace std;


/**
 * @brief 道边检测结果结构体
 * @param confidence 检测结果置信度
 * @param vanish_point_x 灭点x坐标
 * @param vanish_point_y 灭点y坐标
 * @param left_theta 左侧道边x轴局部角度
 * @param right_theta 右侧道边x轴局部角度
 * @param coefficient_num 三角级数系数数量
 * @param left_coefficient 左侧道边三角级数系数vector
 * @param right_coefficient 右侧道边三角级数系数vector
 * @param left_points 左侧道路边界点(x,y)格式的vector
 * @param right_points 右侧道路边界点(x,y)格式的vector
 * @param left_max_x 左边x最大值
 * @param left_max_y 左边y最大值
 * @param right_max_x 右边x最大值
 * @param right_max_y 右边y最大值
 */
struct RoadParam
{
    float confidence; 			// 检测结果置信度
    float vanish_point_x;		// 灭点x坐标
    float vanish_point_y;		// 灭点y坐标
    float left_theta;			// 左侧道边x轴局部角度
    float right_theta;			// 右侧道边x轴局部角度
    int coefficient_num;		// 三角级数系数数量
    int right_point_num;
    int left_point_num;
    vector<float> left_coefficient;	// 左侧道边三角级数系数
    vector<float> right_coefficient;	// 右侧道边三角级数系数
	vector<vector<float>> left_points;	// 左侧道路边界点(x,y)格式的向量
	vector<vector<float>> right_points;	// 右侧道路边界点(x,y)格式的向量
    float left_max_x;			// 左边x最大值
    float left_max_y;			// 左边y最大值
    float right_max_x;			// 右边x最大值
    float right_max_y;			// 右边y最大值
    
    RoadParam operator=(const RoadParam& pp){
        this->confidence = pp.confidence;
        this->vanish_point_x = pp.vanish_point_x;
        this->vanish_point_y = pp.vanish_point_y;
        this->left_theta = pp.left_theta;
        this->right_theta = pp.right_theta;
        this->coefficient_num = pp.coefficient_num;
        this->left_coefficient = pp.left_coefficient;
        this->right_coefficient = pp.right_coefficient;
        this->left_points = pp.left_points;
        this->right_points = pp.right_points;
        this->left_max_x = pp.left_max_x;
        this->left_max_y = pp.left_max_y;
        this->right_max_x = pp.right_max_x;
        this->right_max_y = pp.right_max_y;
        return *this;
    }
};


namespace cngicuvc
{
namespace messages
{


//**************************Begin the definition of elements in the message***********************//
struct RoadEdgeResult{
    Header header;
    int road_num;
    vector<RoadParam> road_param;
};

}
}

#endif
