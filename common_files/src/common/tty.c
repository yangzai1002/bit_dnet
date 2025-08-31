/**
 * @file
 * @brief  Implementation of tty handling.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common/tty.h>

#include <stdio.h>
#include <stdbool.h>
#include <unistd.h>
#include <termios.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <string.h>


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

#if 0
/** all possible baud rates, as specified in <termios.h> */
static int indexes[] = { B0, B50, B75, B110, B134, B150, B200, B300,
                         B600, B1200, B1800, B2400, B4800, B9600, B19200, B38400,
                         B57600, B115200, B230400 };

#define NUM_INDEXES  19

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/** return the baudrate in format appropriate for cfsetospeed(),
  * given the real baudrate, or -1 if no such rate exists */
static int get_baudrate_from_index(int indx) {
	static int rates[] = { 0, 50, 75, 110, 134, 150, 200, 300,
	                       600, 1200, 1800, 2400, 4800, 9600, 19200, 38400,
	                       57600, 115200, 230400 };
	int i;

	for (i=0; i<NUM_INDEXES; i++) {
		if (indexes[i] == indx)
			return rates[i];
	}

	return -1;
}

/** return the real baudrate, given the baudrate in cfsetospeed() format,
  * or -1 if no such rate exists */
static int get_index_from_baudrate(int baudrate) {
	int i;

	for (i=0; i<NUM_INDEXES; i++) {
		if (get_baudrate_from_index(indexes[i]) == baudrate)
			return indexes[i];
	}

	return -1;
}
#endif

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

#if 0
int tty_init_raw(int fd, int baudrate, struct termios *oldterm)
{
	struct termios term;
//	int fd;
	int ret;
	int speed = B9600;

//	fd = open(device, O_RDWR | O_NOCTTY);
//	if (fd < 0) {
//		perror("couldn't open tty");
//		return -1;
//	}
	bzero(&term, sizeof(struct termios));
	if (oldterm != NULL) {
		tcgetattr(fd, oldterm);
		printf("ori cflag: %08x\n", oldterm->c_cflag);
		printf("ori ispeed: %d\n", cfgetispeed(oldterm));
		printf("ori ospeed: %d\n", cfgetospeed(oldterm));
		speed = cfgetospeed(oldterm);
	}

	term.c_cflag = speed;           // terminal bit rate
	term.c_cflag |= CS8;            // character size 8 bits
	term.c_cflag |= CLOCAL;         // ignore modem control lines
	term.c_cflag |= CREAD;          // enable receiver
//	term.c_cflag |= CRTSCTS;        // enable hardware flow control

	term.c_iflag = IGNBRK;          // ignore BREAK condition on input
	term.c_iflag |= IGNPAR;         // ignore framing and parity errors

	term.c_oflag = OPOST | ONLCR;   // (this seems to be the default?)
//	term.c_oflag = 0;

	term.c_lflag = 0;
	term.c_lflag |= ISIG;           // generate signals

	if (get_index_from_baudrate(baudrate) != -1) {
		ret = cfsetospeed(&term, get_index_from_baudrate(baudrate));
		if (ret < 0) {
			return -1;
			//printf("illegal baudrate: %d\n", baudrate);
			//close(fd);
		}
	} else {
		printf("invalid baudrate: %d, using default of %d\n", baudrate, get_baudrate_from_index(B9600));
		ret = cfsetospeed(&term, B9600);
	}
	cfsetispeed(&term, 0);
	tcflush(fd, TCIFLUSH);
	ret = tcsetattr(fd, TCSANOW, &term);

//	ret = tcgetattr(fd, &term);
//	ret = cfgetispeed(&term);

	return fd;
}

int tty_release(int fd)
{
	return close(fd);
}
#endif

static int tty_setraw(int fd, struct termios *oldterm, bool input, bool output)
{
	struct termios term;

	if (tcgetattr(fd, oldterm) < 0)
		return -1;

	term = *oldterm;

	// control flags: clear size bits, no parity checking, and set 8 bits/char
	term.c_cflag &= ~(CSIZE | PARENB);
	term.c_cflag |= CS8;

	// local flags: echo off, canonical mode off, extended input processing off, signal chars off
	term.c_lflag &= ~(ECHO | ICANON | IEXTEN | ISIG);
	if (input) {
		// input flags: no SIGINT on BRK, CR-to-NL off, no input parity, no 8-bit strip, no output flow control
		term.c_iflag &= ~(BRKINT | ICRNL | INPCK | ISTRIP | IXON);
	}
	if (output) {
		// output flags: output processing off
		term.c_oflag &= ~(OPOST);
	}

	term.c_cc[VMIN] = 1;            // expect min. 1 char
	term.c_cc[VTIME] = 0;           // no timer

	if (tcsetattr(fd, TCSAFLUSH, &term) < 0)
		return -1;

	return 0;
}

int tty_setrawinput(int fd, struct termios *oldterm)
{
	return tty_setraw(fd, oldterm, true, false);
}

/**
 * @brief  Set specified tty for raw output.
 * @param  fd  file descriptor of tty
 * @param  oldterm  pointer to old termios structure
 * @return 0 on success, -1 on error
 */
int tty_setrawoutput(int fd, struct termios *oldterm)
{
	return tty_setraw(fd, oldterm, false, true);
}

/**
 * @brief   Configure specified tty to let signals pass-through to the application.
 * @param   fd  file descriptor of tty
 * @return  0 for success, -1 on error
 */
int tty_activateSignals(int fd, struct termios *oldterm)
{
	// Re-activate signal pass-through.
	struct termios term;
	if (tcgetattr(fd, &term) < 0)
		return -1;

	if (oldterm != NULL)
		*oldterm = term;

	term.c_lflag |= ISIG;
	return tcsetattr(fd, TCSAFLUSH, &term);
}

// TODO:

#if 0
/** initialize tty in RAW mode with specified baudrate,
  * storing original state of device in specified struct (unless NULL) */
int tty_init_raw(int fd, int baudrate, struct termios *oldterm);


/** release specified tty */
int tty_release(int fd);
#endif

// int tty_read()
// int tty_write()
