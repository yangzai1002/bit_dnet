//
// Created by inin on 19-7-1.
//
#include <para_plan.h>
using namespace std;
using namespace cngicuvc;


para_plan::para_plan():
MaxSpeedGoal{25000},g_distancefront{0.0},is_estop{false},
MY_INF{200000}, Rulecostweight2{10}, DistancecostMax2_Min{80.0},
DistancecostMax2_Max{300.0},DistancecostMax2{50.0},Obstaclecostweight2{200000.0f},
g_best_id{-1}, g_best_id_last{-1}, print_cost{false},print_speed{false},linecostdistance{0.8},
frontoffset{0.58f},L_coe{10.0f},PI{3.14159265358},estop_cnt{0}
{}

// used to "V" cost, not id filter
int para_plan::SelectNearestWay(CvPoint plines[100][301], int lines_num) {

    double distance1;
    double distancemin1;
    double distancemin2 = MY_INF;
    int nearest_id = 0;

    for (int i = 0; i < lines_num; i++) {

        distancemin1 = MY_INF;
        for (int j = 0; j < 301; j++) {

            distance1 = ((double)plines[i][j].x - 1500.0) * ((double)plines[i][j].x - 1500.0) +
                        ((double)plines[i][j].y - 1000.0) * ((double)plines[i][j].y - 1000.0);
            if(distance1 < distancemin1) distancemin1 = distance1;
        }
        if (distancemin1<distancemin2) {

            distancemin2 = distancemin1;
            nearest_id = i;
        }
    }

    return nearest_id;
}
//选取发送的轨迹
void para_plan::SelectSentWay(CvPoint plines[100][301], int lines_num, int nearest_id, int center_id) {

    int best_id = 0;
    static int change_filter_delay_time = 0;

// ****** select best_id ****** //
    double* Rulecost = new double[lines_num];
    double* Obstaclecost = new double[lines_num];
    double* Lanecost = new double[lines_num];
    double* Rankdistance = new double[lines_num];
    double* Distancecost = new double[lines_num];

    double* Maxcost = new double[lines_num];/*每条线上是否有障碍物*/
    double* ObstacleDiscost = new double[lines_num]; /*障碍物距离代价*/
    // double costMin = MY_INF;
    double costMin = 1e15;
    double neardistance;
    double distancemax = -0.1, distancemin = MY_INF;
    double cost_max;

    // 标识阻塞路径
    bool* blocked_lines = new bool[lines_num];
    for (int i = 0; i < lines_num; i++) {
        blocked_lines[i] = (Maxcost[i] > 80);
    }

    // caculate the obstacle cost for each line
    for (int i = 0; i < lines_num; i++) {

        if (i == nearest_id) {
	    
            Obstaclecost[i] = CaculateObstaclecost1(plines[i], neardistance,cost_max);
            Rankdistance[i] = neardistance;
            Maxcost[i] = cost_max;
        }
        else {
	   
            Obstaclecost[i] = CaculateObstaclecost2(plines[i], neardistance,cost_max);
            Rankdistance[i] = neardistance;
            Maxcost[i] = cost_max;
        }
    }
    
// 计算每条路径与阻塞路径的最小索引距离
    for (int i = 0; i < lines_num; i++) {
        double min_blocked_distance = MY_INF;
        
        for (int j = 0; j < lines_num; j++) {
            if (blocked_lines[j]) {
                double distance = abs(i - j); // 索引距离
                if (distance < min_blocked_distance) {
                    min_blocked_distance = distance;
                }
            }
        }
        
        // 如果没有阻塞路径，设置默认距离
        if (min_blocked_distance == MY_INF) {
            min_blocked_distance = lines_num / 2.0; // 默认值为总路径数的一半
        }
        
        // 距离阻塞路径越远，代价越小
        ObstacleDiscost[i] = 1.0 / (min_blocked_distance + 1.0); // 加1防止除零
    }
// 归一化阻塞距离代价
    double max_obstacle_discost = 0;
    double min_obstacle_discost = MY_INF;
    
    for (int i = 0; i < lines_num; i++) {
        if (ObstacleDiscost[i] > max_obstacle_discost) max_obstacle_discost = ObstacleDiscost[i];
        if (ObstacleDiscost[i] < min_obstacle_discost) min_obstacle_discost = ObstacleDiscost[i];
    }
    
    for (int i = 0; i < lines_num; i++) {
        if (max_obstacle_discost - min_obstacle_discost > 1e-5) {
            ObstacleDiscost[i] = (ObstacleDiscost[i] - min_obstacle_discost) / 
                                (max_obstacle_discost - min_obstacle_discost) * 100.0;
        } else {
            ObstacleDiscost[i] = 0;
        }
    }


    for (int i = 0; i < lines_num; i++) {
        if (Rankdistance[i] > distancemax) 
            distancemax = Rankdistance[i];
        if (Rankdistance[i] < distancemin) 
            distancemin = Rankdistance[i];
    }

    distancemax = sqrt(distancemax);
    distancemin = sqrt(distancemin);
    for (int i = 0; i < lines_num; i++)
        Distancecost[i] = (sqrt(Rankdistance[i])-distancemin)/(distancemax-distancemin)*DistancecostMax2;

    if (lines_num > 1) {
        for (int i = 0; i < lines_num; i++) {
            if (i == 0) {
                if (Obstaclecost[i+1] >= MY_INF) Obstaclecost[i] += 200.0;
            }
            else if (i == lines_num - 1) {
                if (Obstaclecost[i-1] >= MY_INF) Obstaclecost[i] += 200.0;
            }
            else {
                if ((Obstaclecost[i-1] >= MY_INF) || (Obstaclecost[i+1] >= MY_INF)) 
                    Obstaclecost[i] += 200.0;
            }
        }
    }

// 在总代价中加入阻塞距离代价
    double obstacle_dis_weight = 10.0; // 阻塞距离代价权重，可根据需要调整

    // for (int i = 0; i < lines_num; i++)
    //     Rulecost[i] = (double)abs(center_id - i) * 100.0 / (double)lines_num;
    // 改进的中心线代价计算 - 更加规范的归一化
    for (int i = 0; i < lines_num; i++) {
        // 计算与中心线的绝对距离
        double absolute_distance = abs(center_id - i);
        
        // 计算最大可能距离（中心线到最边缘的距离）
        double max_possible_distance = max(center_id, lines_num - 1 - center_id);
        
        // 归一化到0-100范围
        if (max_possible_distance > 0) {
            Rulecost[i] = (absolute_distance / max_possible_distance) * 100.0;
        } else {
            Rulecost[i] = 0; // 如果只有一条线，则代价为0
        }
        
        // 可选：添加非线性变换以强调偏离中心的代价
        // Rulecost[i] = pow(Rulecost[i] / 100.0, 1.5) * 100.0;
    }

    for (int i = 0; i < lines_num; i++) {

        Lanecost[i] = Rulecost[i] * Rulecostweight2 +
                      Obstaclecost[i] * Obstaclecostweight2 + 2 * Distancecost[i];
                      + ObstacleDiscost[i] * obstacle_dis_weight;
		//Lanecost[i] = Obstaclecost[i] * Obstaclecostweight2 + 2 * Distancecost[i];
		//printf("lanecost [%d]: %F.\n",i,Lanecost[i]);
        if (Lanecost[i] < costMin) {
            costMin = Lanecost[i];
            best_id = i;
        }
		//printf("lanecost [%d]: %F.\n",i,Lanecost[i]);
        if (print_cost) {
            cout << showpoint << "Lane[" << i << "]: " << Lanecost[i] << "\t";
            cout << showpoint << "Obs[" << i << "]: " << Obstaclecost[i] * Obstaclecostweight2 << "\t";
            cout << showpoint << "Rule[" << i << "]: " << Rulecost[i] * Rulecostweight2 << "\t";
            cout << showpoint << "Dis[" << i << "]: " << Distancecost[i] << endl;
            cout << showpoint << "DisObs[" << i << "]: " << ObstacleDiscost[i] * obstacle_dis_weight << endl;
        }
    }

    if (print_cost) {

        cout << "best_id: " << best_id << endl;
        cout << "Lanecost[" << best_id << "]: " << Lanecost[best_id] << endl;
    }
	//cout << "best_id: " << best_id << endl;
     //cout << "Lanecost[" << best_id << "]: " << Lanecost[best_id] << endl;
    for (int i = 0; i < 301; i++)
        sent_pts[i] = plines[best_id][i];

    delete[] Rulecost;
    delete[] Obstaclecost;
    delete[] Lanecost;
    delete[] Rankdistance;
    delete[] Distancecost;
    delete[] ObstacleDiscost;
    delete[] Maxcost;

    if (g_best_id_last == -1) 
        g_best_id_last = best_id;
    else                      
        g_best_id_last = g_best_id;
    if(costMin > MY_INF)
        best_id = int(g_best_id_last);
    // fangdou
    if(abs(best_id - int(g_best_id_last)) > 10.0){
        change_filter_delay_time++;
        if(change_filter_delay_time > 10)
            change_filter_delay_time = 10;
        else if(change_filter_delay_time < 10)
            best_id = int(g_best_id_last);
    }
    else
        change_filter_delay_time = 0;

    g_best_id = (float)best_id * 0.1 + (float)g_best_id_last * 0.9;
	cout << "g_best_id_last: " << g_best_id_last<<", g_best_id : " <<g_best_id  << endl;
    for (int i = 0; i < 301; i++)
        sent_pts[i] = plines[(int)g_best_id][i];
}
//障碍物代价计算方法1
double para_plan::CaculateObstaclecost1(CvPoint* pathway, double &neardistance,double& cost_max) {

    double cost;
    double distancetemp;
    double distancemintemp = MY_INF;
    int nearcarindextemp;
    for(int i=0;i<301;i++) {
        distancetemp = ((double)pathway[i].x-1500.0)*((double)pathway[i].x-1500.0)+((double)pathway[i].y-1000.0)*((double)pathway[i].y-1000.0);
        if(distancetemp < distancemintemp) {
            distancemintemp = distancetemp;
            nearcarindextemp = i;
        }
    }
    neardistance = distancemintemp;

    double distancefront = 0.0;
    for(int i=(nearcarindextemp+1);i<301;i++)
    {
        if(pathway[i].y<1)
            pathway[i].y = 1;
        if(pathway[i].y>2999)
            pathway[i].y = 2999;
        if(pathway[i].x<1)
            pathway[i].x = 1;
        if(pathway[i].x>2999)
            pathway[i].x = 2999;

        distancefront += sqrt( ((double)pathway[i].x-(double)pathway[i-1].x)*((double)pathway[i].x-(double)pathway[i-1].x)+((double)pathway[i].y-(double)pathway[i-1].y)*((double)pathway[i].y-(double)pathway[i-1].y) );

        //if( cvGet2D(CostMap,(3000-pathway[i].y),pathway[i].x).val[0] > 160)
        if (cost_map.at<uchar>((3000 - pathway[i].y) / L_coe, pathway[i].x / L_coe) > 80) {
            if(distancefront<225.0) // 4.5m
                return MY_INF;
            else
                break;
        }
    }

    cost = getLineCost(pathway,nearcarindextemp,cost_max);
    return cost;
}
//第二种代价计算方法
double para_plan::CaculateObstaclecost2(CvPoint* pathway, double &neardistance,double& cost_max) {

    double cost;
    double distancetemp;
    double distancemintemp = MY_INF;
    int nearcarindextemp;
    int nearcarindextemp2;
    double distancetemp2;

    for(int i=0;i<301;i++) {
        distancetemp = ((double)pathway[i].x-1500.0)*((double)pathway[i].x-1500.0)+((double)pathway[i].y-1000.0)*((double)pathway[i].y-1000.0);
        if(distancetemp<distancemintemp) {
            distancemintemp = distancetemp;
            nearcarindextemp = i;
        }
    }
    neardistance = distancemintemp;

    //find the start point
    for(int i=nearcarindextemp;i<301;i++) {
        distancetemp2 = ((double)pathway[i].x-(double)pathway[nearcarindextemp].x)*((double)pathway[i].x-(double)pathway[nearcarindextemp].x)+
                        ((double)pathway[i].y-(double)pathway[nearcarindextemp].y)*((double)pathway[i].y-(double)pathway[nearcarindextemp].y);
        nearcarindextemp2 = i;
        if(distancetemp2>=(frontoffset*distancemintemp))
            break;
    }

    if(nearcarindextemp2>=299)
        return MY_INF;

    double distancefront = 0.0;
    for(int i=(nearcarindextemp2+1);i<301;i++) {
        if(pathway[i].y<1)
            pathway[i].y = 1;
        if(pathway[i].y>2999)
            pathway[i].y = 2999;
        if(pathway[i].x<1)
            pathway[i].x = 1;
        if(pathway[i].x>2999)
            pathway[i].x = 2999;

        distancefront += sqrt(((double)pathway[i].x-(double)pathway[i-1].x)*((double)pathway[i].x-(double)pathway[i-1].x)+
                        ((double)pathway[i].y-(double)pathway[i-1].y)*((double)pathway[i].y-(double)pathway[i-1].y) );

        //if( cvGet2D(CostMap,(3000-pathway[i].y),pathway[i].x).val[0] > 160)
        if (cost_map.at<uchar>((3000 - pathway[i].y) / L_coe, pathway[i].x / L_coe) > 80) {
            if(distancefront<200.0)//4m
                return MY_INF;
            else
                break;
        }
    }

    cost = getLineCost(pathway,nearcarindextemp2,cost_max);
    return cost;
}
//代价计算
double para_plan::getLineCost(CvPoint* pts, int start, double& cost_max) {

    double costtemp = 0.0;
    CvPoint *CaculatePoints = new CvPoint[301];
    long CacPointNum = 0;
    long sumnum = 0;
    long numtemp = 0;
    bool PointCheck = true;
    double costsum = 0.0;

    //Remove the same points in caculate points group
    for(int i=start;i<301;i++) {
        for(int j=0;j<CacPointNum;j++) {
            if((pts[i].x==CaculatePoints[j].x)&&(pts[i].y==CaculatePoints[j].y)) {
                PointCheck = false;
                break;
            }
            else
                PointCheck = true;
        }
        if(PointCheck)
            CaculatePoints[CacPointNum++]=pts[i];
    }//select caculate points and store in CaculatePoints[]
	
	double costpxelmax = 0.0;
    for(int i=1;i<CacPointNum;i++) {
        numtemp = linecostdistance * (CacPointNum-i)*(CacPointNum-i);

        if(CaculatePoints[i].y<1)
            CaculatePoints[i].y = 1;
        if(CaculatePoints[i].y>2999)
            CaculatePoints[i].y = 2999;
        if(CaculatePoints[i].x<1)
            CaculatePoints[i].x = 1;
        if(CaculatePoints[i].x>2999)
            CaculatePoints[i].x = 2999;
		costsum += sqrt( ((double)CaculatePoints[i].x-(double)CaculatePoints[i-1].x)*((double)CaculatePoints[i].x-(double)CaculatePoints[i-1].x)+((double)CaculatePoints[i].y-(double)CaculatePoints[i-1].y)*((double)CaculatePoints[i].y-(double)CaculatePoints[i-1].y) );
        double costpxel = (double)cost_map.at<uchar>((3000 - CaculatePoints[i].y) / L_coe, CaculatePoints[i].x / L_coe);
		if(costpxel > 80) {
			//costsum = (301-i)*(301-i);
			costpxelmax = costpxel;
			break;
		}
        //costsum += costpxel * (double)numtemp;
        //sumnum += numtemp;
    }

    /*if (sumnum == 0) {
        if (costsum > 0.001)       costtemp =  MY_INF;
        else if (costsum < -0.001) costtemp = -MY_INF;
        else                       costtemp =  0;
    }
    else
        costtemp = costsum / (double)sumnum;
    */
		if(costsum <= 0 )
			costsum = MY_INF;
        else
			costsum = 1/costsum*costpxelmax;
    delete[] CaculatePoints;
    cost_max = costpxelmax;
    return(costsum);
}
//速度处理
long int para_plan::processGisSpeed() {

    double distancefront = 0.0;
    double distancetemp;
    double distancemintemp = MY_INF;
    int nearcarindextemp;
    int nearcarindextemp2;
    double distancetemp2;
    double angletemp,angle;
    double speed_decay_coe = 1.0;

    sent_speed = MaxSpeedGoal;
    //find the nearest sent point to the car
    //and the distance of the nearest sent point to the car
    //
    for (int i = 0; i < 301; i++) {

        distancetemp = sqrt(((double)sent_pts[i].x-1500.0)*((double)sent_pts[i].x-1500.0) +
                            ((double)sent_pts[i].y-1000.0)*((double)sent_pts[i].y-1000.0));

        if(distancetemp < distancemintemp) {

            distancemintemp = distancetemp;
            nearcarindextemp = i;
        }
    }

    // find the start point
    for (int i = nearcarindextemp; i < 301; i++) {

        distancetemp2 = ((double)sent_pts[i].x-(double)sent_pts[nearcarindextemp].x)*((double)sent_pts[i].x-(double)sent_pts[nearcarindextemp].x) +
                        ((double)sent_pts[i].y-(double)sent_pts[nearcarindextemp].y)*((double)sent_pts[i].y-(double)sent_pts[nearcarindextemp].y);
        nearcarindextemp2 = i;
        if (distancetemp2 >= (frontoffset * distancemintemp)) break;
    }
    // check whether is blocked
    for (int i = nearcarindextemp2 + 1; i < 301; i++) {

        if(sent_pts[i].y < 1) sent_pts[i].y = 1;
        if(sent_pts[i].y > 2999) sent_pts[i].y = 2999;
        if(sent_pts[i].x < 1) sent_pts[i].x = 1;
        if(sent_pts[i].x > 2999) sent_pts[i].x = 2999;

        distancefront += sqrt(((double)sent_pts[i].x-(double)sent_pts[i-1].x)*((double)sent_pts[i].x-(double)sent_pts[i-1].x) +
                              ((double)sent_pts[i].y-(double)sent_pts[i-1].y)*((double)sent_pts[i].y-(double)sent_pts[i-1].y));

        if (cost_map.at<uchar>((3000 - sent_pts[i].y) / L_coe, sent_pts[i].x / L_coe) > 225) {


            distancefront = distancefront - 75; // 1.5m
            cout << "distancefront = " << distancefront << endl;
            

            //cout << "distancefront: " << distancefront << endl;

				
            if (distancefront < 250.0)
                estop_cnt++;
            else
                estop_cnt = 0;
	    
            if (distancefront < 500.0) distancefront = 500.0;
            else if (distancefront > 1900) distancefront = 1900;

            g_distancefront = distancefront;
		    sent_speed = (distancefront/1900.0)*sent_speed;
            //is_estop = false;
            if (estop_cnt >= 3) {

                cout << "[INFO] Obstacle 6.0m stop car!" << endl;
                sent_speed = 0;
                is_estop = true;
                return 0;
            }

            break;
        }
    }

    double distance2car = distancemintemp;
    double decay_den = 200-18;
    if (distance2car > 200.0) distance2car = 200.0;
    if (distance2car < 18.0)  distance2car = 18.0;
    cout<< "nearcarindextemp: "<< nearcarindextemp << endl;
    //While the nearest sent point  to car is in the range of GIS points between 10 to 290
    if (nearcarindextemp > 5 && nearcarindextemp < 285 )  {
        //
        if(sent_pts[nearcarindextemp-10].y == sent_pts[nearcarindextemp+10].y) {

            if(sent_pts[nearcarindextemp-10].x != sent_pts[nearcarindextemp+10].x)
                sent_speed = 5000;
            else
                speed_decay_coe = 1.0 - (distance2car-18.0)/decay_den;
        }
        else {

            //angletemp = 180.0*atan((abs((double)sent_pts[nearcarindextemp+15].x-(double)sent_pts[nearcarindextemp-5].x))/(abs((double)sent_pts[nearcarindextemp+15].y-(double)sent_pts[nearcarindextemp-5].y)))/PI;
			angle = 180.0*atan2(((double)sent_pts[nearcarindextemp+15].y-(double)sent_pts[nearcarindextemp-5].y), ((double)sent_pts[nearcarindextemp+15].x-(double)sent_pts[nearcarindextemp-5].x))/PI;
			angletemp = angle;
			if(angletemp <= 0) 
                angletemp = 35.0;
			else 
                angletemp = abs(angletemp - 90);
			cout<< "angletemp: "<< angletemp << endl;
            if(angletemp<1.0)
                angletemp=1.0;
            if(angletemp>35.0)
                angletemp=35.0;
            speed_decay_coe = (1.0 - (distance2car-18.0)/decay_den)*(1.0 - (distance2car-18.0)/decay_den)*(1.0-(angletemp-1.0)/35.0);
        }
    }
    else
        {//speed_decay_coe = 1.0 - (distance2car-18.0)/decay_den;
			if(nearcarindextemp < 5)
			angle = 180.0*atan2(((double)sent_pts[nearcarindextemp+15].y-(double)sent_pts[nearcarindextemp].y), ((double)sent_pts[nearcarindextemp+15].x-(double)sent_pts[nearcarindextemp].x))/PI;
			angletemp=35.0;
            speed_decay_coe = (1.0 - (distance2car-18.0)/decay_den)*(1.0 - (distance2car-18.0)/decay_den)*(1.0-(angletemp-1.0)/35.0);	
		}
    if (print_speed) {

        cout << "processGisSpeed(): sent_speed = " << sent_speed << endl;
        cout << "processGisSpeed(): speed_decay_coe = " << speed_decay_coe << endl;
    }

    if (sent_speed >= 4000) {
        sent_speed = (long)((double)sent_speed * speed_decay_coe);
    }
	  if (sent_speed < 4000) sent_speed = 4000;
    return sent_speed;
}


