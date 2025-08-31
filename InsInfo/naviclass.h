#ifndef NAVICLASS_H_
#define NAVICLASS_H_

#include <exception>
#include <iostream>
#include "serial.h"
using namespace std;
using namespace serial;

class naviclass
{
public:
    naviclass();
    ~naviclass();
    int connect(const char *port, const unsigned int baud = 115200,
                bytesize_t bytesize = eightbits, parity_t parity = parity_none,
                stopbits_t stopbits = stopbits_one);
    void disconnect();
    int packslip(int DataLength, const unsigned char *lpdata,
            unsigned char *Sbuf);
    int unpackslip(int DataLength, unsigned char *lpdata,
            unsigned char *Rbuf);
    bool checkConfirm(unsigned char *recv, int len);
    int send(const unsigned char *send, unsigned int dataLength);
    int receive(unsigned char *recv, unsigned int dataLength, unsigned char mark);
    Serial *serial;
    //设备是否连接成功,初始值为FALSE，执行INIT命令后变为TRUE, 执行HALT命令后变为FALSE
    bool inited;
    //unsigned char pack[47*5+2] = {0};// = new unsigned char[dataLength * 2 + 2];
};
#endif
