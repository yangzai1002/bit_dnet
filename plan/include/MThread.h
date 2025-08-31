//
// Created by LinZhao on 19-12-1.
//

#ifndef THREAD_MTHREAD_H
#define THREAD_MTHREAD_H

#include <iostream>
#include <mutex>
#include <thread>
#include <zconf.h>

class MThread{
public:
    MThread(int &ms);
    ~MThread();
    void Run();
    void RunTimer();

public:
    long int rNum;
    int _ms;
};

#endif //THREAD_MTHREAD_H
