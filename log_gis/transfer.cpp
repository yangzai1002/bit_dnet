#include "transfer.h"
/**************  根据当前点以及航向角计算载体坐标系的导航点坐标 ****************
    * 输入：(1) 当前点CurrentPoint (2) 导航点NavigationPoints (3) 航向
    * 输出：x[301],y[301] 共301个点，车中心点坐标（30*50，20*50），左下为（0，0），右上为（60*50，60*50）；
    * *************************************************************/
void transfer::ComputeNavigationPointCoordinateToBeSent(_soPoint CurrentPoint, const RoadModel &NavigationPoints, double azimuth)
{
    long j = 0;
    long resultlength = 0;
    start_index = 0;
    end_index = 0;
    FlagPointOut60L60WFrame = false;
    long index = 0;
    //int road_index = 0;
    if (NavigationPoints.WholeNumberOfNavigationPoints == 0)
    {//如果导航点为0，则直接返回
        return;
    }
    //计算导航点的个数
    long sum = (NavigationPoints.end_search_index - NavigationPoints.present_point_index + back_search_index);
    for (long i = 0; i < sum; i++)
    {// 对于每一个导航点
        if (j < 1000 && (i + NavigationPoints.present_point_index - back_search_index >= 0))//数据定义为1000
        {// 如果导航点的个数小于1000
            resultx[j] = NavigationPoints.x_new[(i + NavigationPoints.present_point_index - back_search_index)];//导航点的x坐标
            resulty[j] = NavigationPoints.y_new[(i + NavigationPoints.present_point_index - back_search_index)];//导航点的y坐标
            //cout << resultx[j] << endl;
            //cout << resulty[j] << endl;
            j++;
            resultlength++;
        }
        if (j >= 1000)
        {// 如果导航点的个数大于1000
            break;
        }
    }
    /********** 对当前点向车后方的点进行赋值 ***********/
    //index-当前在result中的序号
    //index = (NavigationPoints.present_point_index - NavigationPoints.start_search_index + NavigationPoints.WholeNumberOfNavigationPoints) % (NavigationPoints.WholeNumberOfNavigationPoints);
    index = (NavigationPoints.present_point_index - back_search_index > 0 ? back_search_index : NavigationPoints.present_point_index)-1;
    while ((FlagPointOut60L60WFrame == false) && index > -1)
    {   //根据车辆航向角将输入坐标相对车辆坐标的坐标差值（大地坐标）转化成载体坐标系下的坐标
        if (index < 1000)
        {// 如果导航点的个数小于1000
            temp_point = ComputeBodyRelativeCoorAccordintCoordiateDiffToUGVCenter(resultx[index] - CurrentPoint.x, resulty[index] - CurrentPoint.y, azimuth);
            x_temp[index] = int(temp_point.x);//载体坐标系下的x坐标
            y_temp[index] = int(temp_point.y);//载体坐标系下的y坐标
        }
        index--;//对于下一个导航点
    }
    if (index > 0)
    {// 如果导航点的个数小于1000
        start_index = index + 1;
    }
    else
    {// 如果导航点的个数小于1000
        start_index = 0;
    }
    /********** 对当前点向车前方的点进行赋值 ***********/
    //index = (NavigationPoints.present_point_index - 75 + NavigationPoints.WholeNumberOfNavigationPoints) % (NavigationPoints.WholeNumberOfNavigationPoints);
    index = NavigationPoints.present_point_index - back_search_index > 0 ? back_search_index : NavigationPoints.present_point_index;//对于下一个导航点
    FlagPointOut60L60WFrame = false;//标志位，用于判断是否超出60L60W范围
    //while ((!FlagPointOut60L60WFrame) && index < (NavigationPoints.end_search_index - NavigationPoints.start_search_index))
    while ((!FlagPointOut60L60WFrame) && index < (resultlength-1))//确保赋值时result数组不会越界
    {
        if (index < 1000)
        {//
            temp_point = ComputeBodyRelativeCoorAccordintCoordiateDiffToUGVCenter(resultx[index] - CurrentPoint.x, resulty[index] - CurrentPoint.y, azimuth);
            x_temp[index] = int(temp_point.x);
            y_temp[index] = int(temp_point.y);
        }
        index++;
    }
    end_index = index - 1;


    if ((end_index - start_index < 301) && (end_index - start_index >= 0))
    {
        for (long i = start_index; i < end_index; i++)
        {
            if (i < 1000 && i - start_index < 301 && i >= start_index)
            {
                xNavigationPointCoordianteToBeSent[i - start_index] = x_temp[i];
                yNavigationPointCoordianteToBeSent[i - start_index] = y_temp[i];
            }
        }
        /********** 当点数小于300个时，用最后一个点值填充后续所有点 ***********/
        for (long i = end_index; i < 301 + start_index; i++)
        {
            if (i < 10000 && i - start_index < 301 && i >= start_index)
            {
                xNavigationPointCoordianteToBeSent[i - start_index] = x_temp[end_index];
                yNavigationPointCoordianteToBeSent[i - start_index] = y_temp[end_index];
            }
        }
    }
    else
    {
        for (long i = start_index; i < start_index + 301; i++)
        {
            if (i < 10000 && i - start_index < 301 && i >= start_index)
            {
                xNavigationPointCoordianteToBeSent[i - start_index] = x_temp[i];
                yNavigationPointCoordianteToBeSent[i - start_index] = y_temp[i];
            }
        }
    }
}
    /********* 根据车辆航向角将大地坐标差值转化成载体坐标系下的坐标 ************
    * 输入：导航点大地坐标与车辆大地坐标的坐标差，航向角（度为单位）
    * 输出：在下面的载体坐标系的导航点的坐标（3000*3000）
    * 载体坐标定义：车辆左下为(0,0),右上为(60,60)，车辆中心点(30,20)
    * **************************************************************************/
_soPoint transfer::ComputeBodyRelativeCoorAccordintCoordiateDiffToUGVCenter(double x, double y, double azimuth)
{
    double resultX, resultY;
    long finalX, finalY;
    double cosa = cos(azimuth * PI_ / 180);
    double sina = sin(azimuth * PI_ / 180);
    //坐标旋转（大地->载体）载体中心坐标（0，0）
    resultX = x * cosa - y * sina;
    resultY = x * sina + y * cosa;//坐标转换
                                    //将坐标转换为载体中心坐标（30，20），并将（60，60）转换为（3000，3000）
    finalX = (long)(resultX * 50.0 + 1500);
    finalY = (long)(resultY * 50.0 + 1000);

    FlagPointOut60L60WFrame = false;
    if (finalX < 1)
    {
        finalX = 1;
        FlagPointOut60L60WFrame = true;
    }
    else if (finalX > 2999)
    {
        finalX = 2999;
        FlagPointOut60L60WFrame = true;
    }
    if (finalY < 1)
    {
        finalY = 1;
        FlagPointOut60L60WFrame = true;
    }
    else if (finalY > 2999)
    {
        finalY = 2999;
        FlagPointOut60L60WFrame = true;
    }

    _soPoint temp ;
    temp.x = finalX;
    temp.y = finalY;
    return temp;
}

