// yxw
#include <dnet.h>
#include <signal.h>

#include <memory>

#include "gis_module.h"

using namespace std;
using namespace cngicuvc::messages;
using namespace cngicuvc;

int main(int argc, char *argv[]) {
  // ros::init(argc, argv, "gis_pub");  //初始化ros，节点命名为gis_pub
  // ros::NodeHandle node_gispub;       //为这个进程的节点创建一个句柄
  // sub_path = node_gispub.subscribe(TOPIC_MISSIONPATH, 10, getpath);
  // sub_mode = node_gispub.subscribe(TOPIC_MODE, 10, getmode);
  // sub_ins = node_gispub.subscribe(TOPIC_INS, 10, getpos);
  // sub_target = node_gispub.subscribe(TOPIC_TRACKTARGET, 10,
  // getvehicletarget); gis_msg_pub =
  // node_gispub.advertise<common::GISInfo>(TOPIC_GIS, 1); GISModule module;
  // //dnet_thread_t 的子类
  /******************2021.10.9  dnet通讯模块初始化（开始）*******************/
  std::unique_ptr<GISModule> module_ptr = std::make_unique<GISModule>();

  // 给个初值
  module_ptr->t_pos_x = 0;  // 428080.354417;
  module_ptr->t_pos_y = 0;  // 4411999.97939;
  module_ptr->t_pos_yaw = 3.14;

  // start
  module_ptr->img = cv::Mat::zeros(500, 500, CV_8UC3);
  // module_ptr->img.create(500, 500, CV_8UC3);
  module_ptr->status = 0;
  module_ptr->deratedflag = 1;
  module_ptr->circlingflag = 0;
  char c = ' ';
  // ros::Rate loop_rate(20); //循环发送的频率为1，即一秒钟1次
  module_ptr->start(2);
  // cv::namedWindow("gis", CV_WINDOW_AUTOSIZE);
  bool saveflag = true;
  bool ins_flag = false;

  while (1) {
    module_ptr->ins_break_down_watchdog--;
    // module_ptr->send_heartBeatData();
    /******************2021.10.9  dnet通讯模块初始化（结束）*******************/
    // 键盘设置mode
    //  cout << "while in \n";
    //  cv::imshow("gis", image);
    cv::imshow("gis_send", module_ptr->img);
    // cout << "show back\n";
    c = cv::waitKey(1);
    // t: trajectory tracking
    if (c == 'l') {
      module_ptr->status = NetStatusAndNavigateMode::PATH_RECORD_START;
      saveflag = true;
    }
    if (c == 'e')
      module_ptr->status = NetStatusAndNavigateMode::PATH_RECORD_STOP;
    if (c == 't')
      module_ptr->status = NetStatusAndNavigateMode::PATH_TRACKING_NORMAL;
    // p: person tracking
    if (c == 'p')
      module_ptr->status = NetStatusAndNavigateMode::PERSON_FOLLOWING_NORMAL;
    // // P: person around pile
    // if (c == 'P')
    //     module_ptr->status =
    //     NetStatusAndNavigateMode::PEOPLE_AROUND_PILE_FOLLOW;
    if (c == 'v')
      module_ptr->status = NetStatusAndNavigateMode::VEHICLE_FOLLOWING_NORMAL;
    // r: return
    if (c == 'r')
      module_ptr->status = NetStatusAndNavigateMode::ONE_RETURN_NOMAL;
    if (c == 'c')
      module_ptr->status = NetStatusAndNavigateMode::PATH_TRACKING_CIRCLE;
    // q: quit the process
    if (c == 'q') break;
    if (c == 'a')
      module_ptr->left_right_offset =
          (module_ptr->left_right_offset < MINOFFSET)
              ? MINOFFSET
              : (module_ptr->left_right_offset - 1);
    if (c == 'd')
      module_ptr->left_right_offset =
          (module_ptr->left_right_offset > MAXOFFSET)
              ? MAXOFFSET
              : (module_ptr->left_right_offset + 1);
    if (c == 's')
      module_ptr->up_down_offset = (module_ptr->up_down_offset < MINOFFSET)
                                       ? MINOFFSET
                                       : (module_ptr->up_down_offset - 1);
    if (c == 'w')
      module_ptr->up_down_offset = (module_ptr->up_down_offset > MAXOFFSET)
                                       ? MAXOFFSET
                                       : (module_ptr->up_down_offset + 1);

    std::cout << "\033[1;31m offset: " << module_ptr->left_right_offset
              << "\n\033[0m";
    module_ptr->status_first = module_ptr->status % 256;
    module_ptr->status_second = module_ptr->status / 256;
    // cout << "md_ptr:" << module_ptr->status << endl;
    if (module_ptr->ins_break_down_watchdog < 0) {
      if (!ins_flag) {
        printf(
            "\033[40;33m[WARN] No Ins Message for more than 5 seconds, check "
            "communication! \033[0m\n");
        ins_flag = true;
      }
      // module_ptr->pub_gis(module_ptr->pos_x, module_ptr->pos_y, 0);
      continue;
    } else {
      ins_flag = false;
    }

    // if (status==2&&missionpath_break_down_watchdog == 0)
    //{
    //     cout << "No Ins Message for more than 5 seconds, check
    //     communication!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!! " << endl;
    //    pub_gis(pos_x, pos_y, 0);
    //     continue;
    // }
    // cout<<"t_pos_x=  "<<t_pos_x;//331
    // cout<<"t_pos_y=  "<<t_pos_y;//331

    module_ptr->his_pos_x = module_ptr->pos_x;
    module_ptr->his_pos_y = module_ptr->pos_y;
    module_ptr->his_pos_yaw = module_ptr->pos_yaw;
    ////getpos
    module_ptr->pos_x = module_ptr->t_pos_x;
    module_ptr->pos_y = module_ptr->t_pos_y;
    module_ptr->pos_yaw = module_ptr->t_pos_yaw;
    // status=6;//20200326test
    // 调试用
    // pos_x=429205.617494;//428080.354417;
    // pos_y=4412469.03263;//4411999.97939;
    // pos_yaw=3.14;

    // 任务标志位 1.路点记录2.路径跟踪行驶3.一键返航4.人员低速跟随5.人员绕桩跟随6.人员目标远距离探测7.车辆目标跟随8.暂停9.恢复自动驾驶功能10.停止自动驾驶功能11.语音引导跟随12.手势引导跟随
    //  cout << "md_ptr:" << module_ptr->status << endl;
    //  if(module_ptr->status_first == 3) module_ptr->status_first = 2;
    //  //路径跟随、一键返航采用操控端下发路点 模式3视同模式2 if
    //  (module_ptr->status_first == 4) module_ptr->status_first = 1;
    //  //人员低速跟随视同路点记录 模式5视同模式4，同1 if
    //  (module_ptr->status_first == 5) module_ptr->status_first = 1;
    //  //人员绕桩跟随视同路点记录 模式5视同模式4，同1 if
    //  (module_ptr->status_first == 6) module_ptr->status_first = 1;
    //  //人员目标远距离探测同路点记录 模式6视同模式4，同1 if
    //  (module_ptr->status_first == 7) module_ptr->status_first = 1;
    //  //车辆目标跟随  模式7视同模式4，同1 原车辆历史目标跟随设为模式13，为空
    //  if (module_ptr->status_first == 8) module_ptr->status_first = 1;
    //  //暂停视同路点记录  模式8视同模式1 if (module_ptr->status_first == 9)
    //  module_ptr->status_first = 1; //恢复自动驾驶功能视同路点记录
    //  模式9视同模式1 if (module_ptr->status_first == 10)
    //  module_ptr->status_first = 1; //停止自动驾驶功能视同路点记录
    //  模式10视同模式1 if (module_ptr->status_first == 11)
    //  module_ptr->status_first = 1; //语音引导跟随视同路点记录 模式11视同模式1
    //  if (module_ptr->status_first == 12) module_ptr->status_first = 1;
    //  //手势引导跟随视同路点记录 模式12视同模式1 cout << "md_ptr:" <<
    //  module_ptr->status << endl;
    /******************2020.3.9 鸿 车辆目标跟踪（开始）*******************/
    if (module_ptr->status_first != 13) {
      module_ptr->his_tarx.clear();
      module_ptr->his_tary.clear();
      module_ptr->histarnum = 0;
      module_ptr->position_x = 1500.0;
      module_ptr->position_y = 1000.0;
    }
    /******************2020.3.9 鸿 车辆目标跟踪（结束）*******************/

    /*******************车辆模式判断******************************/
    cout << "md_status:" << module_ptr->status << endl;
    cout << "md_first_status:" << module_ptr->status_first << endl;
    cout << "md_start_id:" << (int)module_ptr->start_id_flag << endl;

    // 记录路点模式
    if (module_ptr->status_first == 1 &&
        module_ptr->status_second == 5)  // 人员跟踪时，记录路点，不发局部路径
    {
      // 人员目标跟踪时，把GIS置为待更新
      module_ptr->gis_init_flag = 0;
      module_ptr->Initflags.FlagInitSuccess = false;
      // 人员目标跟踪时记录路点
      //  int64_t t0 = gtm();

      if ((module_ptr->lastx - module_ptr->pos_x) *
                  (module_ptr->lastx - module_ptr->pos_x) +
              (module_ptr->lasty - module_ptr->pos_y) *
                  (module_ptr->lasty - module_ptr->pos_y) >
          0.09) {
        module_ptr->writelog("path.log", module_ptr->pos_x, module_ptr->pos_y,
                             saveflag);
        module_ptr->lastx = module_ptr->pos_x;
        module_ptr->lasty = module_ptr->pos_y;
        // if(module_ptr->pos_x == 0 || module_ptr->pos_y == 0)
        // 	std::abort();
        // cout << "write" << endl;
        printf("[INFO]############### write ####################\n");
        saveflag = false;
      }
      // int64_t t1 = gtm();
      // printf("time cost %ld \n", t1 -t0);
      module_ptr->pub_gis(module_ptr->pos_x, module_ptr->pos_y, 0);
      module_ptr->return_flag = false;
    } else if (module_ptr->status_first == 2 ||
               module_ptr->status_first == 3)  // 轨迹跟踪模式或返航模式
    {
      // 轨迹跟踪模式记录路点
      //    if(module_ptr->status_first ==2)
      //    {
      //        if((module_ptr->lastx-module_ptr->pos_x)*(module_ptr->lastx-module_ptr->pos_x)+
      //        (module_ptr->lasty-module_ptr->pos_y)*(module_ptr->lasty-module_ptr->pos_y)>0.09)
      //        {
      //            module_ptr->writelog("path.log",module_ptr->pos_x,module_ptr->pos_y);
      //            module_ptr->lastx=module_ptr->pos_x;
      //            module_ptr->lasty=module_ptr->pos_y;
      //            cout<<"write"<<endl;
      //            cout<<"status="<<module_ptr->status_first<<endl;
      //        }
      //    }

      ///////////////////////////////////////////////////////////////////////////////////////////////////////
      ////////////////////以下为GIS初始化
      ////////////////////////////////////////////////////////////////////////////////////////////////////////
      // 如果是返航模式
      if (module_ptr->status_first == 3) {
        // cout << "i have init 3--------------------------------" << endl;
        printf("i have init 3-------------------------------- \n");
        if (module_ptr->gis_init_flag != 1)  // GIS初始化
        {
          // cout << "go back" << endl;
          printf("[INFO] go back \n");
          module_ptr->readlog("path.log");
          module_ptr->Initflags.FlagInitSuccess = false;
          module_ptr->r_hermite.dispose();
          module_ptr->tf.start_index = 0;
          module_ptr->tf.end_index = 0;
          module_ptr->r_hermite.Task_Num = module_ptr->global_path_x.size();
          // cout << "r_hermite.Task_Num=" << module_ptr->r_hermite.Task_Num <<
          // endl;
          printf("r_hermite.Task_Num= %d \n", module_ptr->r_hermite.Task_Num);
          if (module_ptr->global_path_x.size() == 0) {
            // module_ptr->pub_gis(module_ptr->pos_x, module_ptr->pos_y, 0);
            continue;
          }
          // GIS全局路点赋值
          for (int i = 0; i < module_ptr->global_path_x.size(); i++) {
            module_ptr->r_hermite.TaskPointX[i] =
                module_ptr
                    ->global_path_x[module_ptr->global_path_x.size() - i - 1];
            module_ptr->r_hermite.TaskPointY[i] =
                module_ptr
                    ->global_path_y[module_ptr->global_path_x.size() - i - 1];
            // cout << "point[" << i << "] =  " <<
            // module_ptr->r_hermite.TaskPointX[i] << "   ,   "
            //      << module_ptr->r_hermite.TaskPointY[i] << endl;
            printf("point [ %d ] = %lf, %lf \n", i,
                   module_ptr->r_hermite.TaskPointX[i],
                   module_ptr->r_hermite.TaskPointY[i]);
          }
          module_ptr->end_posx = module_ptr->global_path_x[0];
          module_ptr->end_posy = module_ptr->global_path_y[0];
          module_ptr->InitHermite();
          module_ptr->gis_init_flag = 1;
          module_ptr->Initflags.FlagInitSuccess = true;
          module_ptr->return_flag = true;
          // ofstream OutFile("path.log",ios::ate);
          // OutFile.close();
        }
      }
      // 如果是轨迹跟踪模式
      else if (module_ptr->status_first == 2) {
        // cout << "i have init 2--------------------------------" << endl;
        printf("i have init 2-------------------------------- \n");
        // 初始化成功
        if (module_ptr->gis_init_flag != 2)  // GIS初始化
        {
          printf("navigation \n");
          module_ptr->readlog("path.log");
          module_ptr->Initflags.FlagInitSuccess = false;
          module_ptr->r_hermite.dispose();
          module_ptr->tf.start_index = 0;
          module_ptr->tf.end_index = 0;
          // module_ptr->r_hermite.Task_Num =
          // module_ptr->received_path_x.size();
          // // cout << "Task_Num=" << module_ptr->r_hermite.Task_Num << endl;
          // cout<<"module_ptr->received_path_x.size() "<<
          // module_ptr->received_path_x.size()<<endl; printf("Task_Num= %d \n",
          // module_ptr->r_hermite.Task_Num); if
          // (module_ptr->received_path_x.size() == 0) {
          //     // module_ptr->pub_gis(module_ptr->pos_x, module_ptr->pos_y,
          //     0); continue;
          // }

          // for (int i = 0; i < module_ptr->received_path_x.size(); i++) {
          //     module_ptr->r_hermite.TaskPointX[i] =
          //     module_ptr->received_path_x[i];
          //     module_ptr->r_hermite.TaskPointY[i] =
          //     module_ptr->received_path_y[i];
          //     // cout << "x=" << module_ptr->r_hermite.TaskPointX[i] << "
          //     ,y="
          //     //      << module_ptr->r_hermite.TaskPointY[i] << endl;
          //     //printf("x= %lf ,y= %lf \n",
          //     module_ptr->r_hermite.TaskPointX[i],
          //     module_ptr->r_hermite.TaskPointY[i]);
          //     //r_hermite.speedlimit[i]=received_targetspeed[i];
          // }
          module_ptr->r_hermite.Task_Num = module_ptr->global_path_x.size();
          // cout << "r_hermite.Task_Num=" << module_ptr->r_hermite.Task_Num <<
          // endl;
          printf("r_hermite.Task_Num= %d \n", module_ptr->r_hermite.Task_Num);
          if (module_ptr->global_path_x.size() == 0) {
            // module_ptr->pub_gis(module_ptr->pos_x, module_ptr->pos_y, 0);
            continue;
          }
          // GIS全局路点赋值
          for (int i = 0; i < module_ptr->global_path_x.size(); i++) {
            module_ptr->r_hermite.TaskPointX[i] = module_ptr->global_path_x[i];
            module_ptr->r_hermite.TaskPointY[i] = module_ptr->global_path_y[i];
            // cout << "point[" << i << "] =  " <<
            // module_ptr->r_hermite.TaskPointX[i] << "   ,   "
            //      << module_ptr->r_hermite.TaskPointY[i] << endl;
            printf("point [ %d ] = %lf, %lf \n", i,
                   module_ptr->r_hermite.TaskPointX[i],
                   module_ptr->r_hermite.TaskPointY[i]);
          }

          // 计算Hermite插值并发送
          module_ptr->InitHermite();
          // cout << "Init 111 wholepointsnumber" <<
          // module_ptr->r_hermite.WholeNumberOfNavigationPoints << endl;
          printf("Init 111 wholepointsnumber %ld \n",
                 module_ptr->r_hermite.WholeNumberOfNavigationPoints);
          module_ptr->gis_init_flag = 2;
          module_ptr->return_flag = true;
          // module_ptr->end_posx = module_ptr->received_path_x.back();
          // module_ptr->end_posy = module_ptr->received_path_y.back();
          module_ptr->end_posx = module_ptr->global_path_x[0];
          module_ptr->end_posy = module_ptr->global_path_y[0];
          module_ptr->Initflags.FlagInitSuccess = true;
          module_ptr->missionpath_break_down_watchdog = 1;
        }
      }
      ////////////////////////////////////////////////////////////////////////////////////////
      ////////////////////GIS初始化结束
      ////////////////////////////////////////////////////////////////////////////////////////
      module_ptr->pub_gis(module_ptr->pos_x,
                          module_ptr->pos_y);  // 调用健恒GIS模块，发局部路点
      // std::cout << "gis send" << module_ptr->pos_x << module_ptr->pos_y <<
      // std::endl;
      printf("gis send %lf, %lf \n", module_ptr->pos_x, module_ptr->pos_y);
      saveflag = true;
      // cout<< "enddistance  " << pub_msg.enddistance<<endl;//331
    } else {
      module_ptr->gis_init_flag = 0;
      module_ptr->pub_gis(module_ptr->pos_x, module_ptr->pos_y, 0);
      saveflag = true;
    }
    /*******************车辆模式判断（结束）******************************/
    // loop_rate.sleep();
    dnet_msleepx(50);
  }
  module_ptr->stop();
  cv::destroyAllWindows();
  return 0;
}
