#include "RoadModel.h"

// TODO
RoadModel::RoadModel():WholeNumberOfNavigationPoints{0},step_lenth{0.4}, 
status{GOAHEAD}, deratedflag{1},start_search_index{0},end_search_index{0},
Angle_For_Turning{5.0}, Number_of_Overlap_Road{1},
present_point_index{0},last_present_point_index{0},
distance_for_search_index{120.0}, index_difference_for_present_index{800}{
    //enable_only_id_match_flag();
}

/// 清零
void RoadModel::dispose() {
    if (WholeNumberOfNavigationPoints > NAVIGATIONPOINTMAX) {
        WholeNumberOfNavigationPoints = NAVIGATIONPOINTMAX;
    }
    for (int i = 0; i < WholeNumberOfNavigationPoints; i++) {
        x_new[i] = 0.0;
        y_new[i] = 0.0;
        //speedlimit[i] = 0.0; //20200506 hong speedlimit
    }
    for (int i = 0; i < n; i++) {
        angle[i] = 0.0;

    }
    x = 0.0;
    y = 0.0;
    n = 0;
    WholeNumberOfNavigationPoints = 0;
    start_search_index = 0;
    end_search_index = 0;
    present_point_index = 0;
}

/// 赫米特插值
/// \param startx
/// \param starty
/// \param endx
/// \param endy
/// \param anglestart
/// \param angleend
/// \param distance
void RoadModel::hermite(double startx, double starty, double endx, double endy, 
double anglestart, double angleend, double distance){
    //int steps = Convert.ToInt32(Math.Sqrt((endx - startx) * (endx - startx) + (endy - starty) * (endy - starty)) / step_lenth);
    int steps = int(sqrt((endx - startx) * (endx - startx) + (endy - starty) * (endy - starty)) / step_lenth);
    if (steps == 0)
    { //如果起点和终点重合，则只有一个点
        return;
    }
    double s, h1, h2, h3, h4;
    for (int t = 0; t < steps; t++)
    {
        s = (double)t / (double)steps;    //scale s to go from 0 to 1
        h1 = 2 * s * s * s - 3 * s * s + 1;          //calculate basis function 1
        h2 = -2 * s * s * s + 3 * s * s;              //calculate basis function 2
        h3 = s * s * s - 2 * s * s + s;           //calculate basis function 3
        h4 = s * s * s - s * s;                //calculate basis function 4
        x_new[WholeNumberOfNavigationPoints] = h1 * startx + h2 * endx + h3 * distance * cos(anglestart) + h4 * distance * cos(angleend);
        y_new[WholeNumberOfNavigationPoints] = h1 * starty + h2 * endy + h3 * distance * sin(anglestart) + h4 * distance * sin(angleend);
        WholeNumberOfNavigationPoints++;
    }
}

/// 计算两点线段上某点的y值
/// \param x0
/// \param x1
/// \param y0
/// \param y1
/// \param x
/// \return
double RoadModel::TwoPointLine_y(double x0, double x1, double y0, double y1, double x)
{
    double y = (x - x0) / (x1 - x0) * (y1 - y0) + y0;
    return y;
}

/// 计算两点线段上某点的x值
/// \param x0
/// \param x1
/// \param y0
/// \param y1
/// \param y
/// \return
double RoadModel::TwoPointLine_x(double x0, double x1, double y0, double y1, double y)
{
    double x = (y - y0) / (y1 - y0) * (x1 - x0) + x0;
    return x;
}

/// 两点直线插入导航点
/// \param startx
/// \param starty
/// \param endx
/// \param endy
void RoadModel::TwoPointLine(double startx, double starty, double endx, double endy)//构造两点直线
{
    //double lenth = Math.Sqrt((startx - endx) * (startx - endx) + (starty - endy) * (starty - endy));
    //cout << "startx" << startx <<endl;
    //cout << "endx" << endx <<endl;
    //cout << "starty" << starty <<endl;
    //cout << "endy" << endy <<endl;
    double lenth = sqrt((startx - endx) * (startx - endx) + (starty - endy) * (starty - endy));
    double k = lenth / step_lenth;
    //cout << "aaaa"<< lenth << endl;
    //cout << "sssdff"<< k << endl;
    if (k > 1.0)
    {//如果两点间距离大于一个导航点的距离，则插入多个导航点
        if (fabs(startx - endx) > fabs(starty - endy))
        {//如果两点间距离大于一个导航点的距离，则插入多个导航点
            for (int j = 1; j < k; j++)
            { //插入多个导航点
                double x_temp = startx + j / k * (endx - startx);
                double y_temp = TwoPointLine_y(startx, endx, starty, endy, x_temp);
                if (WholeNumberOfNavigationPoints < NAVIGATIONPOINTMAX)
                {
                    x_new[WholeNumberOfNavigationPoints] = x_temp;
                    y_new[WholeNumberOfNavigationPoints] = y_temp;

                    // speedlimit[WholeNumberOfNavigationPoints] = received_targetspeed[]//20200506 hong speedlimit

                    WholeNumberOfNavigationPoints++;
                    //cout << "r_hermite.x_new[" << WholeNumberOfNavigationPoints - 1 << "]:" << x_new[WholeNumberOfNavigationPoints - 1] << endl;
                }
                else
                    break;
            }
        }
        else
        {
            for (int j = 1; j < k; j++)
            {
                double y_temp = starty + j / k * (endy - starty);
                double x_temp = TwoPointLine_x(startx, endx, starty, endy, y_temp);
                if (WholeNumberOfNavigationPoints < NAVIGATIONPOINTMAX)
                {
                    x_new[WholeNumberOfNavigationPoints] = x_temp;
                    y_new[WholeNumberOfNavigationPoints] = y_temp;
                    WholeNumberOfNavigationPoints++;
                    //cout << "r_hermite.x_new[" << WholeNumberOfNavigationPoints - 1 << "]:" << x_new[WholeNumberOfNavigationPoints - 1] << endl;
                }
                else
                    break;
            }
        }
    }
    else
    {//如果两点间距离小于一个导航点的距离，则插入一个导航点
        x_new[WholeNumberOfNavigationPoints] = endx;
        y_new[WholeNumberOfNavigationPoints] = endy;
        WholeNumberOfNavigationPoints++;
        //cout << "r_hermite.x_new[" << WholeNumberOfNavigationPoints - 1 << "]:" << x_new[WholeNumberOfNavigationPoints - 1] << endl;
    }
    //cout << "ssss" << x_new[WholeNumberOfNavigationPoints-1]<<endl;
    //cout << y_new[WholeNumberOfNavigationPoints-1]<<endl;
}
/// 起点插值直接用初始点
/// \param startx
/// \param starty
void RoadModel::startpoint(double startx, double starty)
{
    x_new[WholeNumberOfNavigationPoints] = startx;
    y_new[WholeNumberOfNavigationPoints] = starty;
    WholeNumberOfNavigationPoints++;
    //cout << "r_hermite.x_new[" << WholeNumberOfNavigationPoints - 1 << "]:" << x_new[WholeNumberOfNavigationPoints - 1] << endl;
}

/// 终点插值直接用初始点
/// \param endx
/// \param endy
void RoadModel::endpoint(double endx, double endy)
{
    x_new[WholeNumberOfNavigationPoints] = endx;
    y_new[WholeNumberOfNavigationPoints] = endy;
    WholeNumberOfNavigationPoints++;
    //cout << "r_hermite.x_new[" << WholeNumberOfNavigationPoints - 1 << "]:" << x_new[WholeNumberOfNavigationPoints - 1] << endl;
    //cout << "r_hermite.WholeNumberOfNavigationPoints:" << WholeNumberOfNavigationPoints << endl;
}

/*//20200519 hong 终点冲线，根据终点附近点，拟合直线，增加路径。
class ENDPoints{
public:
ENDPoints(float x=0, float y=0):x(x),y(y){}
float GetX() const {return x;}
float GetY() const {return y;}
private:
float x,y;
};*/
/*
float lineFit(int nPoint) //友元函数体
{
float avgX=0,avgY=0;    //定义变量
float lxx=0,lyy=0,lxy=0;
for(int i=0;i<nPoint;i++)   //计算X、Y的平均值
{
    avgX+=points[i].GetX()/nPoint;
    avgY+=points[i].GetY()/nPoint;
}
for(int i=0;i<nPoint;i++)   //计算Lxx、Lyy和Lxy
{
    lxx+=(points[i].GetX()-avgX)*(points[i].GetX()-avgX);
    lyy+=(points[i].GetY()-avgY)*(points[i].GetY()-avgX);
    lxy+=(points[i].GetX()-avgX)*(points[i].GetY()-avgY);
}
//cout<<"This line can be fitted by y=ax+b."<<endl;
//cout<<"a="<<lxy/lxx;  //输出回归系数a
//cout<<" b="<<avgY-lxy*avgX/lxx<<endl;   //输出回归系数b
return float(lxy/sqrt(lxx*lyy)); //返回相关系数r
}*/

/********************************************************************
 * 全局+航相匹配搜索
 * 功能：找离当前点最近和次近的点（为了防止重复路段），
 * 用Number_of_Overlap_Road来选择是哪一段路段上的点
 ********************************************************************/
int RoadModel::find_present_index(double present_x, double present_y)//1024
{
    //double distance[WholeNumberOfNavigationPoints];
    //double copy_distance[WholeNumberOfNavigationPoints];
    vector<double> distance;
    vector<double> copy_distance;
    for (int k = 0; k < WholeNumberOfNavigationPoints; k++)
    {
        double angle = getangle(x_new[(k + 1)] - x_new[(k)], y_new[(k + 1)] - y_new[(k)]);
        if (abs(abs(angle - azimuth) - 180.0) < 30.0)//如果不满足航向匹配给个9999
            distance.push_back(9999);
        else
            distance.push_back(sqrt((present_x - x_new[k]) * (present_x - x_new[k]) + (present_y - y_new[k]) * (present_y - y_new[k])));
        copy_distance.push_back(distance[k]);
    }

    std::sort(distance.begin(), distance.end());

    min_index = 0;
    for (int i = 0; i < WholeNumberOfNavigationPoints; i++)
    {
        if (abs(copy_distance[i] - distance[0]) < 0.0001)
        {
            min_index = i;
            break;
        }
    }

    second_min_index = min_index;
    int index = 1;
    while (abs(second_min_index - min_index) < 10)
    {
        double d = distance[index];
        for (int j = 0; j < WholeNumberOfNavigationPoints; j++)
        {
            if (abs(copy_distance[j] - d) < 0.0001)
            {
                second_min_index = j;
                break;
            }
        }
        index++;
        if(index>=WholeNumberOfNavigationPoints-1)
        {
            break;
        }
    }

    if (Number_of_Overlap_Road == 1)
    {
        int temp = min_index < second_min_index ? min_index : second_min_index;
        return temp;
    }
    else
    {
        int temp = min_index > second_min_index ? min_index : second_min_index;
        return temp;
    }
}

///  找寻要发送的点
/// \param present_x
/// \param present_y
/// \param Find_Whole 三种状态，0代表按序号找寻，1代表全局找+航向匹配，2代表(start_search_index, end_search_index)全局找（没有航向匹配）
void RoadModel::find_send_points(double present_x, double present_y, int Find_Whole)
{
    long start_index = 0;
    long end_index = 0;
    if (Find_Whole == 1)//1024
    {

        present_point_index = find_present_index(present_x, present_y);//1024
    }
    else if (Find_Whole == 2)
    {
        present_point_index = find_present_point_only_distance(start_search_index, end_search_index, present_x, present_y);
    }
    else
    {
        present_point_index = find_present_point(start_search_index, end_search_index, present_x, present_y, Find_Whole);
    }
    last_present_point_index = present_point_index;
    //向前找
    long i = present_point_index;
    if (WholeNumberOfNavigationPoints == 0)
    {
        return;
    }

    while ((x_new[i] > x_new[present_point_index] - distance_for_search_index) &&
        (x_new[i] < x_new[present_point_index] + distance_for_search_index) &&
        (y_new[i] > y_new[present_point_index] - distance_for_search_index) &&
        (y_new[i] < y_new[present_point_index] + distance_for_search_index) && i > 0)
    {
        start_index = i;
        //start_index = (i + WholeNumberOfNavigationPoints) % WholeNumberOfNavigationPoints;
        i--;

    }

    //向后找
    i = present_point_index;
    while ((x_new[i] > x_new[present_point_index] - distance_for_search_index) &&
        (x_new[i] < x_new[present_point_index] + distance_for_search_index) &&
        (y_new[i] > y_new[present_point_index] - distance_for_search_index) &&
        (y_new[i] < y_new[present_point_index] + distance_for_search_index) && i < WholeNumberOfNavigationPoints)
    {
        end_index = i;
        //end_index = (i + WholeNumberOfNavigationPoints) % WholeNumberOfNavigationPoints;
        i++;
    }

    if (present_point_index == WholeNumberOfNavigationPoints)//2019年8月6日前为present_point_index == WholeNumberOfNavigationPoints我觉得这个应该进不去-了1
    {
        start_search_index = 0;
        end_search_index = WholeNumberOfNavigationPoints/2;
    }
    else
    {
        start_search_index = start_index;
        end_search_index = end_index;
    }
}
//bool find_points = false;
/// 找寻当前点的序号
/// \param start 开始点
/// \param end 终止点
/// \param present_x 当前x
/// \param present_y 当前y
/// \param Find_Whole 三种状态，0代表按序号找寻，1代表全局找+航向匹配，2代表全局找（没有航向匹配）
/// \return 找到点的index
long RoadModel::find_present_point(long start, long end, double present_x, double present_y, int Find_Whole)
{

    long _present_point_index = start;
    double angle_fisrt = getangle(x_new[start + 1] - x_new[start], y_new[start + 1] - y_new[start]);
    double d = sqrt((present_x - x_new[start]) * (present_x - x_new[start]) + (present_y - y_new[start]) * (present_y - y_new[start]));
    if (abs(abs(angle_fisrt - azimuth) - 180.0) < 30.0 || start + 1 == WholeNumberOfNavigationPoints)
    {
        d=9999;
    }

    double d_min = d;
    //find_points = false;
    if (WholeNumberOfNavigationPoints != 0)
    {
        for (long i = 0; i < (end - start); i++)
        {
            d = sqrt((present_x - x_new[(i + start + 1)]) * (present_x - x_new[(i + start + 1)]) + (present_y - y_new[(i + start + 1)]) * (present_y - y_new[(i + start + 1)]));
            double angle = getangle(x_new[(i + start + 1)] - x_new[(i + start)], y_new[(i + start + 1)] - y_new[(i + start)]);
                            

            if (Find_Whole == 1)
            {
                //航向匹配
                if (abs(abs(angle - azimuth) - 180.0) < 30.0 || i + start + 1 == WholeNumberOfNavigationPoints)
                    continue;
                if (d < d_min)
                {
                    d_min = d;
                    _present_point_index = (i + start + 1);
                    //find_points = true;
                }
            }
            if (Find_Whole == 2)
            {
                if (d < d_min)
                {
                    d_min = d;
                    _present_point_index = (i + start + 1);
                    //find_points = true;
                }
            }
            if (Find_Whole == 0)
            {
                //1025
                if (abs(abs(angle - azimuth) - 180.0) < 30.0 || i + start + 1 == WholeNumberOfNavigationPoints)
                {
                    //cout<<"i:"<<i<<"angle not ok"<<endl;
                    continue;
                }
                if (d < d_min && abs(i + start + 1 - last_present_point_index) < index_difference_for_present_index)
                {
                    d_min = d;
                    _present_point_index = (i + start + 1);
                    //find_points = true;
                }
            }
            ///////deug
        }
    }
    //if (find_points)
    //{

    return _present_point_index;
    //}
    //else
    //{
    //    return present_point_index;
    //}
}

/// 只根据距离找点
/// \param start 开始点
/// \param end 结束点
/// \param present_x 当前x
/// \param present_y 当前y
/// \return
long RoadModel::find_present_point_only_distance(long start, long end, double present_x, double present_y)
{

    long _present_point_index = start;//当前的点的序号
    double d = sqrt((present_x - x_new[start]) * (present_x - x_new[start]) + (present_y - y_new[start]) * (present_y - y_new[start]));//当前点到起点的距离
    double d_min = d;
    if (WholeNumberOfNavigationPoints != 0)
    {
        for (long i = 0; i < (end - start); i++)
        {
            d = sqrt((present_x - x_new[(i + start + 1)]) * (present_x - x_new[(i + start + 1)]) + (present_y - y_new[(i + start + 1)]) * (present_y - y_new[(i + start + 1)]));
            double angle = getangle(x_new[(i + start + 1)] - x_new[(i + start)], y_new[(i + start + 1)] - y_new[(i + start)]);
            if (d < d_min)
            {
                d_min = d;
                _present_point_index = (i + start + 1);
            }
        }
    }
    return _present_point_index;
}

/// 计算角度
/// \param detax
/// \param detay
/// \return
double RoadModel::getangle(double detax, double detay)
{
    double tangle;
    if (abs(detax) < 0.0001)
    {
        if (detay > 0.0)
        {
            return 0.0;
        }
        else
        {
            return 180.0;
        }
    }
    else
    {
        if (abs(detay) < 0.0001)
        {
            if (detax > 0.0)
            {
                return 90.0;
            }
            else
            {
                return 270.0;
            }
        }
        else
        {

            tangle = detax / detay;
            if (detax > 0.0)
            {
                if (detay > 0.0)
                {
                    //右侧象限

                    return (atan(tangle) / PI_ * 180);
                }
                else
                {
                    return (atan(tangle) / PI_ * 180 + 180.0);
                }
            }
            else
            {
                if (detay > 0.0)
                {
                    //右侧象限

                    return (atan(tangle) / PI_ * 180 + 360.0);
                }
                else
                {
                    return (atan(tangle) / PI_ * 180 + 180.0);
                }

            }
        }
    }
}

bool RoadModel::enable_only_id_match_flag() {
    only_id_match_flag = false;
    only_id_match_first_flag = true;
    only_id_match_first_end_id = 50;
    return true;
}

bool RoadModel::set_only_id_match_first_flag(bool flag) {
    only_id_match_first_flag = flag;
    if (only_id_match_first_flag) {
        only_id_match_first_end_id = 50;
    }
    return true;
}
