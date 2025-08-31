#include <common++/usbcom.h>
//#include <chrono>
#include <locale>
//#include <tuple>
#include <algorithm>
#include <iostream>
#include <string>
#include <sstream>

extern "C" {
#include <fcntl.h>
#include <getopt.h>
#include <poll.h>
#include <time.h>
#include <errno.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <assert.h>
#include <unistd.h> //  close
#include <string.h> //  strerror
}


cngicuvc::common::CUSBCom::CUSBCom(const std::string &device) : device_(device),fd_(0)  
{
	
}

cngicuvc::common::CUSBCom::~CUSBCom() 
{ 
	disconnect(); 
}

bool cngicuvc::common::CUSBCom::connect() 
{
	if (fd_ > 0) 
	{
		printf("Socket is already open\n");
	}

	const char *path = device_.c_str();
	fd_ = ::open(path, O_RDWR | O_NOCTTY | O_NDELAY); //read/write, no controlling terminal, non blocking access
	if (fd_ < 0) 
	{
		printf("Failed to open USB device\n");
		return false;
	}

	//  make sure it is non-blocking
	if (fcntl(fd_, F_SETFL, FNONBLOCK) < 0) 
	{ 
		printf("USB device is blocking\n");
		disconnect();
		//throw io_error(strerror(errno));
		return false;
	}

	struct termios toptions;
	if (tcgetattr(fd_, &toptions) < 0) //get terminal parameters
	{
		printf("Failed to get terminal related parameters\n");
		disconnect();
		//throw io_error(strerror(errno));
		return false;
	}

	//  set default baud rate
	cfsetispeed(&toptions, B115200);
	cfsetospeed(&toptions, B115200);

	toptions.c_cflag &= ~PARENB; //  no parity bit
	toptions.c_cflag &= ~CSTOPB; //  disable 2 stop bits (only one used instead)
	toptions.c_cflag &= ~CSIZE;  //  disable any previous size settings
	toptions.c_cflag |= HUPCL;   //  enable modem disconnect
	toptions.c_cflag |= CS8;     //  bytes are 8 bits long

	toptions.c_cflag &= ~CRTSCTS; //  no hardware RTS/CTS switch

	toptions.c_cflag |=	CREAD | CLOCAL; //  enable receiving of data, forbid control lines (CLOCAL)
	toptions.c_iflag &= ~(IXON | IXOFF | IXANY); //  no software flow control
	toptions.c_iflag &= ~(INLCR|ICRNL); //  disable NL->CR and CR->NL

	//  disable the following
	//  ICANON = input is read on a per-line basis
	//  ECHO/ECHOE = echo enabled
	//  ISIG = interrupt signals
	toptions.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
	toptions.c_oflag &= ~OPOST; //  disable pre-processing of input data
	toptions.c_oflag &= ~(ONLCR|OCRNL); //  disable NL->CR and CR->NL

	toptions.c_cc[VMIN] = 0;  //  no minimum number of bytes when reading
	toptions.c_cc[VTIME] = 0; //  no time blocking

	//  TCSAFLUSH = make change after flushing i/o buffers
	if (tcsetattr(fd_, TCSAFLUSH, &toptions) < 0) //set terminal parameters
	{
		printf("Failed to set terminal parameters\n");
		disconnect();
		//throw io_error(strerror(errno));
		return false;
	}
	return true;
}

void cngicuvc::common::CUSBCom::disconnect() 
{
	if (fd_ > 0) 
	{
		//  send the idle command first
		//idle(false);  //  we don't care about reply here ?????
		close(fd_);
	}
	fd_ = 0;
}

bool cngicuvc::common::CUSBCom::setBaudRate(unsigned int baud) 
{
	struct termios toptions;
	if (tcgetattr(fd_, &toptions) < 0) 
	{
		return false;
	}

	speed_t speed;
	switch (baud) 
	{
		case 9600:
			speed = B9600;
			break;
		case 19200:
			speed = B19200;
			break;
		case 115200:
			speed = B115200;
			break;
		case 230400:
			speed = B230400;
			break;
		case 460800:
			speed = B460800;
			break;
		case 921600:
			speed = B921600;
			break;
		default:
			assert(false);
	}
	//set baud rate with cfsetospeed() and cfsetispeed()
	//get baud rate with cfgetispeed() and cfgetospeed()
	//modify only the baud rate
	cfsetispeed(&toptions, speed);
	cfsetospeed(&toptions, speed);

	if (tcsetattr(fd_, TCSAFLUSH, &toptions) < 0) 
	{
		return false;
	}

	usleep(200000); //  wait for connection to be negotiated
	//  found this length through experimentation
	return true;
}

int cngicuvc::common::CUSBCom::receiveBytes(unsigned int number, char* receive_buff) 
{
  int num = pollInput(5, number, receive_buff);
  return num;
}


/*
number = read(handle, buffer ,n)；
handle： 这是一个已经打开的文件句柄，表示从这个文件句柄所代表的文件读取数据。
buffer： 指缓冲区，即读取的数据会被放到这个缓冲区中去。
n： 表示调用一次read操作，应该读多少数量的字符。
number：表示系统实际所读取的字符数量。
*/  
int cngicuvc::common::CUSBCom::pollInput(unsigned int timeout, unsigned int number, char* receive_buff) 
{
	//  poll socket for inputs
	struct pollfd p;
	p.fd = fd_;
	p.events = POLLIN;//decide if the device file is readable

	int rPoll = poll(&p, 1, timeout); // timeout is in millis, poll: detect waiting events
	if (rPoll > 0) 
	{
		const ssize_t amt = ::read(fd_, receive_buff, number);
		//printf("read byte number=%ld\n", amt);		
		return amt;		
	} 
	else if (rPoll == 0) 
	{
		//printf("polled no event\n");
		return 0; //  no socket can be read
	}

	if (errno == EAGAIN || errno == EINTR) 
	{
		printf("timeout errors\n");
		//  treat these like timeout errors
		return 0;
	}
	printf("poll() or read() failed\n");
	//  poll() or read() failed
	return 0;
}

