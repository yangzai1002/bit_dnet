
#include <common++/serialcom.h>

#define TIMEOUT_SEC(buflen,baud) (buflen*20/baud+2)
#define TIMEOUT_USEC 0

/*******************************************************************************************
* 
* Function: 	CSerial
*
* input: 		N/A
*
* output:	N/A
*
* return:  	N/A
*
********************************************************************************************/

cngicuvc::common::CSerial::CSerial(void)
{
	m_cDataBit = 8; 	//number of data bit

	m_cParityBit = 0;	//number of parity bit

	m_cStopBit = 1;	//number of stop bit

	m_cFlow = 0; 		//flow control

	m_hCom = -1; 	//serial port state: open or close
}

/*******************************************************************************************
* 
* Function: 	CSerial
*
* input: 		1. n_databit
*			2. n_parity
*			3. n_stopbit
*			4. cflow
*
* output:	N/A
*
* return:  	N/A
*
********************************************************************************************/

cngicuvc::common::CSerial::CSerial(int n_databit, int n_parity, int n_stopbit, int cflow)		//constructor specified parameters
{
	m_cDataBit = n_databit; 

	m_cParityBit = n_parity; 

	m_cStopBit = n_stopbit; 

	m_cFlow = cflow; 

	m_hCom = -1;
}

/*******************************************************************************************
* 
* Function: 	~CSerial
*
* input: 		N/A
*
* output:	N/A
*
* return:  	N/A
*
********************************************************************************************/

cngicuvc::common::CSerial::~CSerial(void)		//destructor of class CSerial
{
	if (m_hCom != -1)
	{
		close(m_hCom);
	}
} 

/*******************************************************************************************
* 
* Function: 	Initial
*
* input: 		1. tty
*			2. baut
*
* output:	N/A
*
* return:  	"true"
*
********************************************************************************************/

bool cngicuvc::common::CSerial::Initial(int tty, int baut)
{
	termios termios_old, termios_new; 

	if (m_hCom != -1)
	{
		close(m_hCom);
	}

	sprintf(m_sTTY, "/dev/ttyS%d", tty); 		//ttyS "/dev/ttyM%d" is for multi port cabel, please write the port number into "m_sTTY"
											// "/dev/ttyS%d" is for single port interface, "m_sTTY = 0"

	/*-------------------------------Open serial port------------------------------------
	* 
	* O_NOCTTY: notify system that this program doesn't want to be the port's "control termination",
	*			or if doesn't be set, any input (e.g. the interrupt signal of keyboard) will affect the 
	*			program's running
	* O_NODELAY: this program doesn't care about the state of DCD signal line.
	*----------------------------------------------------------------------------------*/																	
	m_hCom = open(m_sTTY, O_RDWR | O_NOCTTY | O_NDELAY);  	

	if (m_hCom == -1)
	{
		perror("serialcom.cpp error at: ");		
		return false;
	}
        
        switch (baut)	
	{
            case 2400:
		m_nBaut=B2400;
		break; 
	 
            case 9600:
		m_nBaut=B9600;
		break; 

	  case 38400:
		m_nBaut=B38400; 
		break; 

          case 115200:
		m_nBaut=B115200; 
		break; 

	  default:
		m_nBaut = baut; 
		break;
	} 


	bzero(&termios_old, sizeof(termios_old)); 

	bzero(&termios_new, sizeof(termios_new)); 

	cfmakeraw(&termios_new); 

	tcgetattr(m_hCom, &termios_old); //get the serial port attributions 
	
	/*-----------------------------------set port attributes------------------------------ -----*/
	
	cfsetispeed(&termios_new, m_nBaut); 		//baudrates setting, fill in the baudrate of serial port input

	cfsetospeed(&termios_new, m_nBaut); 		//baudrates setting,  fill in the baudrate of serial port output 

	termios_new.c_cflag |= CLOCAL;     			//control mode ,ensure this program not to be the occupant of the port

	termios_new.c_cflag |= CREAD; 				//control mode,enable the port read the input data

	
	switch (m_cFlow)							// control mode,flow control 
	{
	  case 1:
		termios_new.c_cflag |= CRTSCTS; 		//hardware flow control 
		break; 

	  case 2:
		termios_new.c_iflag |= IXON | IXOFF | IXANY; //software flow control 
		break; 

	  default:
		termios_new.c_cflag &= ~CRTSCTS;  		 //no flow control 
		break;
	} 
		
	
	termios_new.c_cflag &= ~CSIZE;  	 		//control mode,to shield character big or small bit

	switch (m_cDataBit)
	{
	  case 5:
		termios_new.c_cflag |= CS5; 
		break;

	  case 6:
		termios_new.c_cflag |= CS6;
		break;

	  case 7:
		termios_new.c_cflag |= CS7; 
		break;

	  default:
		termios_new.c_cflag |= CS8;
		break;
	} 

	
	switch (m_cParityBit)						// control mode,parity check 
	{
	  case 1:
		termios_new.c_cflag |= PARENB;     		//odd check 
		termios_new.c_cflag &= ~PARODD; 
		break; 

	  case 2:
		termios_new.c_cflag |= PARENB;     		//even check 
		termios_new.c_cflag |= PARODD; 
		break; 

	  default:
		termios_new.c_cflag &= ~PARENB;   		//no parity check 
		break;
	} 

	
	switch (m_cStopBit)						// control mode,stop bits 
	{
	  case 2:
		termios_new.c_cflag |= CSTOPB;   //2 stop bits 
		break; 

	  default:
		termios_new.c_cflag &= ~CSTOPB; //1 stop bits 
		break;
	} 

	/*------------------------------- other attributions default --------------------------------*/ 
	
	termios_new.c_oflag &= ~OPOST; 		//output mode,raw data output

	termios_new.c_cc[VMIN] = 1; 			//control mode,the minimal number of character to be read 

	termios_new.c_cc[VTIME] = 1; 			//control mode,the waitting time to read the first character,unit: (1/10)second 

	tcflush(m_hCom, TCIFLUSH); 			//the overflow data can be received,but cann't be read

	tcsetattr(m_hCom, TCSANOW, &termios_new); //set new attributes,TCSANOW:all the changes take effect immediately 

	return true;
} 

/*******************************************************************************************
* 
* Function: 	Cleanup
*
* input: 		N/A
*
* output:	N/A
*
* return:  	"true"
*
********************************************************************************************/

void cngicuvc::common::CSerial::Cleanup(void)
{
	if (m_hCom != -1)
	{
		close(m_hCom);
	}
} 

/*******************************************************************************************
* 
* Function: 	Send
*
* input: 		1. data
*			2. datalen
*
* output:	N/A
*
* return:  	"total_len"
*
********************************************************************************************/

int cngicuvc::common::CSerial::Send(char* data, int datalen)
{
	int retval, len = 0, total_len = 0; 

	fd_set fs_write; 

	struct timeval tv_timeout;

	if (m_hCom == -1) 		//the port isn't in opening state
	{
		return -1;
	}

	FD_ZERO(&fs_write);

	FD_SET(m_hCom, &fs_write);

	tv_timeout.tv_sec = TIMEOUT_SEC(datalen, m_nBaut);

	tv_timeout.tv_usec = TIMEOUT_USEC;

	for (total_len = 0, len = 0; total_len < datalen;)
	{
		retval = select(m_hCom + 1, NULL, &fs_write, NULL, &tv_timeout);

		if (retval)
		{
			len = write(m_hCom, &data[total_len], datalen - total_len);
			if (len > 0)
			{
				total_len += len;
			}
		}
		else
		{
			tcflush(m_hCom, TCOFLUSH);   // flush all output data
			break;
		}

	}
	return (total_len);

} 

/*******************************************************************************************
* 
* Function: 	Receive
*
* input: 		1. data
*			2. datalen
*			3. timeout
*
* output:	N/A
*
* return:  	"readlen"
*
********************************************************************************************/

int cngicuvc::common::CSerial::Receive(char* data, int datalen, int timeout)
{
	int readlen, fs_sel; 

	fd_set fs_read; 

	struct timeval tv_timeout; 

	if (m_hCom == -1) 							//the port isn't in opening state
	{
		return -1;
	} 

	FD_ZERO(&fs_read); 

	FD_SET(m_hCom, &fs_read); 

	if (timeout > 0)
	{
		tv_timeout.tv_sec = timeout; 				//time   out   :   unit   sec   
		tv_timeout.tv_usec = 0;
		fs_sel = select(m_hCom + 1, &fs_read, NULL, NULL, &tv_timeout);
	}
	else
	{
		fs_sel = select(m_hCom + 1, &fs_read, NULL, NULL, NULL);
	}

	if (fs_sel)
	{ 
		readlen = read(m_hCom, data, datalen);
		return readlen;
	}
	else
	{
		return(-1);
	}

	return readlen;

}

