
/**************************************************************************************
* 
* Description:	A common class for different sensors offering a serial port instance to communicate.
*			 
* Version: 	1.0.0
*

*
**************************************************************************************/
#ifndef SERIALCOM_H
#define SERIALCOM_H

#include <termios.h>			 		//tcgetattr, tcsetattr 
#include <stdio.h>  					// perror, printf, puts, fprintf, fputs
#include <unistd.h> 					// read, write, close
#include <fcntl.h>  					// open 
#include <string.h> 					// bzero, memcpy
#include <sys/signal.h>

namespace cngicuvc
{
namespace common
{
	class   CSerial
	{
		public: 
			
		/*******************************************************************************
		*
		* Function: 		CSerial
		*   					
		* Description: 	Constructor
		*
		* Input: 			N/A
		*
		* Output: 		N/A
		*
		* Return: 		N/A
		*
		********************************************************************************/

			CSerial(void);

		/*******************************************************************************
		*
		* Function: 		CSerial
		*   					
		* Description: 	Constructor
		*
		* Input: 			"n_databit"		@Description: number of data bit
		*								@Parameter type: int
		*				"n_parity"		@Description: number of parity bit
		*								@Parameter type: int
		*				"n_stopbit"		@Description: number of stop bit
		*								@Parameter type: int
		*				"cflow"			@Description: flow control
		*								@Parameter type: int
		* Output: 		N/A
		*
		* Return: 		N/A
		*
		********************************************************************************/
		
			CSerial(int n_databit, int n_parity, int n_stopbit, int cflow);
		
		/*******************************************************************************
		*
		* Function: 		CSerial
		*   					
		* Description: 	destructor
		*
		* Input: 			N/A
		*
		* Output: 		N/A
		*
		* Return: 		N/A
		*
		********************************************************************************/

			~CSerial(void); 

		/*******************************************************************************
		*
		* Function: 		Initial
		*   					
		* Description: 	Initialize Serial Port    
		*
		* Input: 			"tty"		@Description: Serial Port Number 0~N,Represents Serial Port 1~N+1 
		*						@Parameter type: int
		*		   		"baut"	@Description:Baud Rate,For Example B9600 
		*						@Parameter type: int
		*
		* Output: 		N/A
		*
		* Return: 		"true" 	if successful.
		*				"false"	if false.
		*
		********************************************************************************/

			bool Initial(int tty, int baut); 

		/*******************************************************************************
		*
		* Function: 		Cleanup
		*   					
		* Description: 	clean up serial port    
		*
		* Input: 			void
		*
		* Output: 		void
		*
		* Return: 		void
		*
		********************************************************************************/

			void Cleanup(void); 

		/*******************************************************************************
		*
		* Function: 		Send
		*   					
		* Description: 	send  bytes through serial port    
		*
		* Input: 			"data"		@Description: the first address of the sent bytes
		*							@Parameter type: char*
		*				"datalen"		@Description: length of the sent bytes
		*							@Parameter type: int
		*
		* Output: 		N/A
		*
		* Return: 		"total_len"	@Description: 	-1: 	fail 
		*											> 0:	byte number of being read
		*							@Parameter type: int
		*
		********************************************************************************/

			int Send(char* data, int datalen); 

		/*******************************************************************************
		*
		* Function: 		Receive
		*   					
		* Description: 	read bytes from the serial port    
		*
		* Input: 			"data"		@Description: the first address of the sent bytes
		*							@Parameter type: char*
		*				"datalen"		@Description: length of read bytes
		*							@Parameter type: int
		*				"timeout"		@Description: in second, <0 waitting for ever.	
		*							@Parameter type: int
		* Output: 		N/A
		*
		* Return: 		"readlen"		@Description: 	-1: 	fail 
		*											> 0:	byte number of being read
		*							@Parameter type: int
		*
		* Others: 	  	public, timeout=-1 by default
		*	
		********************************************************************************/

			int Receive(char* data, int datalen, int timeout = -1); 

		private: 
		/*******************************************************************************
		*
		* Description: 	Class member variable
		*   						
		********************************************************************************/
			char m_sTTY[10]; 	//tty:   0~9 

			int m_hCom; 	 	//handle (file descriptor) 

			int m_nBaut;	 		//baudrate 

			char m_cDataBit; 	//data   bits,   5~8

			char m_cParityBit; 	//parity   0:   none,   1:   odd,   2:   even 

			char m_cStopBit; 	//stop   bits,   1,   2 

			char m_cFlow; 		//flow   control,   0:   none,   1:   hardware,   2:   software 

	};

}
}
#endif  

