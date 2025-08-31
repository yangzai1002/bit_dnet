#ifndef _USB_COM_H
#define _USB_COM_H

#include <termios.h>			 		//tcgetattr, tcsetattr 
#include <stdio.h>  					// perror, printf, puts, fprintf, fputs
#include <unistd.h> 					// read, write, close
#include <fcntl.h>  					// open 
#include <string.h> 					// bzero, memcpy
#include <sys/signal.h>

#include <vector>
#include <deque>
#include <string>

using namespace std;

namespace cngicuvc
{
namespace common
{	
	class   CUSBCom
	{
		public:		

			CUSBCom(void);

			/**
			* @brief USBCOM Constructor
			* @param device Path to the device in /dev, eg. /dev/ttyACM0
			* @param verbose If true, packet reads are logged to console.
			*/
			CUSBCom(const std::string &device);
		
			/**
			* @brief ~CUSBCom Destructor
			* @note Calls disconnect() automatically.
			*/
			~CUSBCom();

			/**
			* @brief connect Open a file descriptor to the serial device.
			* @throw runtime_error if already open or path is invalid.
			* io_error for termios failures.
			*/
			bool connect();

			/**
			* @brief runOnce Poll for input and read packets if available.
			*/
			//void runOnce();

			/**
			* @brief disconnect Close the file descriptor, sending the IDLE command
			* first.
			*/
			void disconnect();

			/**
			* @brief selectBaudRate Select baud rate.
			* @param baud The desired baud rate. Supported values are:
			* 9600,19200,115200,230400,460800,921600.
			*
			* @note This command will attempt to communicate w/ the device using all
			* possible baud rates. Once the current baud rate is determined, it will
			* switch to 'baud' and send the UART command.
			*
			* @throw std::runtime_error for invalid baud rates.
			*/
			bool setBaudRate(unsigned int baud);
			int receiveBytes(unsigned int number, char* receive_buff);

		private: 			
			int pollInput(unsigned int timeout, unsigned int number, char* receive_buff);
			const std::string device_;			
			int fd_;		
	};

}
}
#endif  

