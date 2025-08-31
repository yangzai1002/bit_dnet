//
// Created by LinZhao on 19-12-1.
//

#ifndef THREAD_MTHREAD_H
#define THREAD_MTHREAD_H

#include <iostream>
#include <mutex>
#include <thread>
#include <zconf.h>

class MThread{          //类定义
public:
    MThread(int &ms);   //构造函数
    ~MThread();         //析构函数
    void Run();         //运行函数
    void RunTimer();    //定时器函数

public:
    long int rNum;
    int _ms;
};

#endif //THREAD_MTHREAD_H
