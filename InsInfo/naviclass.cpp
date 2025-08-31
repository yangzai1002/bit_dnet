#include "naviclass.h"



naviclass::naviclass()
{
}

naviclass::~naviclass()
{}

int naviclass::connect(const char *port, const unsigned int baud,
        bytesize_t bits, parity_t partiy, stopbits_t stop) {
    try {
        serial = new Serial(port, baud, serial::Timeout::simpleTimeout(60*60*1000),
                bits, partiy, stop);
        if (serial->isOpen())
          //  std::cout<<"the serial /dev/ttyS2 is connect succese"<<std::endl;
            return 1;
        return 0;
    } catch (PortNotOpenedException &notopen) {
        std::cout << "open serial port exception" << std::endl;
        return 0;
    } catch (IOException &io) {
        std::cout << io.what() << std::endl;
        return 0;
    } catch (...) {
        std::cout << "connect error" << std::endl;
        return 0;
    }
    //return serial->Connect(port, baud, bits, partiy, stop);
}

void naviclass::disconnect() {
    if (serial->isOpen()) {
        //this->stopRecieve();
        serial->close();
    }
}

/**
 * 发送惯导数据
 * send: 原始命令
 * dataLength: send长度
 * return: 发送的字节长度
 */
int naviclass::send(const unsigned char *send, unsigned int dataLength) {
    if (serial->isOpen()) {
        try {
            unsigned char pack[dataLength * 3 + 2];// = new unsigned char[dataLength * 2 + 2];
            int packLen = packslip(dataLength, send, pack);
            int res = serial->write(pack, packLen);
            //delete pack;
            //pack = NULL;
            return res;
        } catch (...) {
            std::cout << "send message error" << std::endl;
        }
    }
    return 0;
}
int naviclass::packslip(int DataLength, const unsigned char *lpdata,
        unsigned char *Sbuf) {
    int i, j;

    j = 0;
    Sbuf[j++] = 0xC0;
    for (i = 0; i < DataLength; i++) {
        switch (lpdata[i]) {
        case 0xC0: {
            Sbuf[j++] = 0xDB;
            Sbuf[j++] = 0xDC;

            break;
        }
        case 0xDB: {
            Sbuf[j++] = 0xDB;
            Sbuf[j++] = 0xDD;

            break;
        }
        default: {
            Sbuf[j++] = lpdata[i];

            break;
        }
        }
    }
    Sbuf[j++] = 0xC0;
    Sbuf[j] = '\0';

    return j;
}
int naviclass::unpackslip(int DataLength, unsigned char *lpdata,
        unsigned char *Rbuf) {
    int i, j;

    j = 0;
    i = 0;
    do {
        switch (Rbuf[i]) {
            case 0xC0: {
                break;
            }
            case 0xDB: {
                i += 1;
                switch (Rbuf[i]) {
                    case 0xDC: {
                        lpdata[j++] = 0xC0;
                        break;
                    }
                    case 0xDD: {
                        lpdata[j++] = 0xDB;
                        break;
                    }
                }
                break;
            }
            default: {
                lpdata[j++] = Rbuf[i];
                break;
            }
        }
        i += 1;

    } while (i < DataLength);

    lpdata[j] = '\0';

    return j;
}
/**
 * 接收惯导数据
 * recv: 接收解包之后的数据,如果没有收到数据或者数据非法返回0
 * dataLength: recv长度
 * return: 接收的字节
 */
int naviclass::receive(unsigned char *recv, unsigned int dataLength,
        unsigned char mark) {
    //printf("111\n");
    //std::cout<<"1111"<<std::endl;
    if (serial->isOpen()) {
        //printf("222\n");
        try {
            bool find = false;
            //serial->flush();
            //int pack_len = DATA_LEN * 3 + 2;
            unsigned char pack[1000] = {0};// = new unsigned char[dataLength * 2 + 2];
            int recvLen = 0, tempLen = 0;
            //first try to read header
            //int test = 0;
            //int pack_len = 1;
             while (true) {
                //test++;
                recvLen = serial->read(pack, 1);

                // printf("receLen: %d\n", recvLen);
                //only recvLen = 2 is correct
                if (recvLen == 1) {
                    if (pack[0] == mark) {
                        //std::cout<<"pack[0]"<<pack[0]<<std::endl;
                        //printf("%02X\n", pack[0]);
                        tempLen = serial->read(pack+recvLen, 1);
                        //printf("tempLen: %d\n", tempLen);
                        if(tempLen == 1 && pack[1] != mark){
                            find = true;
                            break;
                        }
                        else if(tempLen == 1 && pack[1] == mark)
                        {
                            tempLen = serial->read(pack+recvLen, 1);
                            if(tempLen == 1 && pack[1] != mark)
                            {
                                find = true;
                                break;
                            }
                        }
                    }
                }
            }

            /**int test = 50;
            int len = 2;
            while (test--) {
                recvLen = serial->read(pack, len);
                if (len == 2) {
                    if(pack[0] == mark && pack[1] != mark){
                        find = true;
                        break;
                    }else if(pack[0] == mark && pack[1] == mark) {
                        len = 1;
                    }
                }else {
                    if(pack[0] == mark) {
                        find = true;
                        break;
                    }
                }
            }*/

            if(!find)
            {
                //printf("kkkk\n");
                return 0;
            }
            //printf("Test %d\n", test);
            //read content
            recvLen = 2;
            //recvLen += serial->read(pack + 1, DATA_LEN);
            //if (pack[recvLen - 1] != mark) {
            //end mark
            while (true) {
                tempLen = serial->read(pack + recvLen, 1);
                if (tempLen == 1) {
                    recvLen++;
                    //std::cout<<"recvLen"<<recvLen<<std::endl;
                    //printf("tempLen: %d\n", tempLen);
                    //std::cout<<"pack[recvLen]"<<recvLen<<std::endl;
                    //printf("%02X\n", pack[recvLen]);
                    if (pack[recvLen - 1] == mark) {
                        //std::cout<<"recvLen"<<recvLen<<std::endl;
                        break;
                    }
                }
            }
            //}
            //recvLen += serial->read(pack + 1, 100);

            int res = 0;
            if (recvLen > 0) {
                res = unpackslip(recvLen, recv, pack);
            }
            //delete pack;
            //pack = NULL;
            if (checkConfirm(recv, res)) {
                return res;
            }
            return 0;

        } catch (SerialException &se) {
            std::cout << se.what() << std::endl;
            return 0;
        } catch (IOException &io) {
            std::cout << io.what() << std::endl;
            return 0;
        } catch (...) {
            std::cout << "recieve message error" << std::endl;
            return 0;
        }
    }
    return 0;
}
bool naviclass::checkConfirm(unsigned char *recv, int len) {
    if (len > 0) {
        unsigned char res = recv[0];
        int i = 1;
        while (i < len - 1) {
            res ^= recv[i++];
        }
        if (res == recv[len - 1]){
            return true;
        }else{
            return false;
        }
    } else{
        return false;
    }
    return false;
}
