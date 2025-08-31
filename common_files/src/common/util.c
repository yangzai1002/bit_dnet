/**
 * @file
 * @brief  Generic system helper functions.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <unistd.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <string.h>
#include <time.h>
#include <signal.h>
#include <errno.h>
#include <limits.h>

#include <common/stacktrace.h>
#include <common/log.h>
#include <common/util.h>
#include <common/xstring.h>


/*------------------------------------------------------------------------*
 *  local defines                                                         *
 *------------------------------------------------------------------------*/


/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/


/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

static pid_t Fork(void)
{
	pid_t pid;

	if ((pid = fork()) == -1) {
		log_err("Error on fork()\n");
		stacktrace();
		exit(3);     // this is DEBUG_EXIT_CODE in mosro...
	}
	return pid;
}

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

int calc_int_len(unsigned int value)
{
	unsigned n = 10;
	int cnt = 0;

	// possible check values are:
	// 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000
	static const int numcheck = 9;
	while ((cnt < numcheck) && (value >= n)) {
		n *= 10;
		cnt += 1;
	}
	return (cnt + 1);
}


void dump_text(const char *pretext, const char *buf, int len, int columns)
{
	const unsigned char *ubuf = (const unsigned char *)buf;
	static const size_t BUFSIZE = 1023;
	char destbuf[BUFSIZE + 1];

	size_t cols = (size_t)columns;
	size_t slen = (size_t)len;
	size_t cnt = xsnprintf(destbuf, BUFSIZE, 0, "%s", pretext);
	size_t i; for (i = 0; i < slen; i++) {
		if ((ubuf[i] < 32) || (ubuf[i] == 127)) {
			cnt += xsnprintf(destbuf, BUFSIZE, cnt, "\\x%02x", (unsigned)ubuf[i]);
		} else {
			cnt += xsnprintf(destbuf, BUFSIZE, cnt, "%c", ubuf[i]);
		}
		if (((i+1) % cols) == 0)
			cnt += xsnprintf(destbuf, BUFSIZE, cnt, "\n");
	}
	xsnprintf(destbuf, BUFSIZE, cnt, "' (len = %d)\n", len);
	printf("%s", destbuf);
}

void dump_buf(const char *pretext, const char *buf, int len, int columns)
{
	const unsigned char *ubuf = (const unsigned char *)buf;
	static const size_t BUFSIZE = 1023;
	char destbuf[BUFSIZE + 1];

	size_t cols = (size_t)columns;
	size_t slen = (size_t)len;
	size_t cnt = xsnprintf(destbuf, BUFSIZE, 0, "%s", pretext);
	size_t i; for (i = 0; i < slen; i++) {
		cnt += xsnprintf(destbuf, BUFSIZE, cnt, "%02x ", (unsigned)ubuf[i]);
		if (((i+1) % cols) == 0)
			cnt += xsnprintf(destbuf, BUFSIZE, cnt, "\n");
	}
	xsnprintf(destbuf, BUFSIZE, cnt, "' (len = %d)\n", len);
	printf("%s", destbuf);
}


const char *get_self_filename(void)
{
	static char filebuf[PATH_MAX];
	static bool obtained = false;

	const char *name = &filebuf[0];
	if (!obtained) {
		ssize_t ret = readlink("/proc/self/exe", filebuf, PATH_MAX-1);
		if (ret < 0) {
			name = NULL;
		} else {
			filebuf[ret] = '\0';
		}
		obtained = true;
	}
	return name;
}


const char *get_self_basename(void)
{
	static char pathbuf[PATH_MAX];
	static bool obtained = false;

	const char *name = &pathbuf[0];
	if (!obtained) {
		ssize_t ret = readlink("/proc/self/exe", pathbuf, PATH_MAX-1);
		if (ret < 0) {
			name = NULL;
		} else {
			pathbuf[ret] = '\0';
			char *file = strrchr(pathbuf, '/');
			if (file) *file = '\0';
		}
		obtained = true;
	}
	return name;
}


Sigfunc *Signal(int signo, Sigfunc *func)
{
	struct sigaction act, old;

	act.sa_handler = func;
	sigemptyset(&act.sa_mask);
	act.sa_flags = 0;
	if (signo == SIGALRM)
		act.sa_flags |= SA_INTERRUPT;   // force SIGALRM to interrupt
	else
		act.sa_flags |= SA_RESTART;     // auto-restart on any other signal

	if (sigaction(signo, &act, &old) < 0)
		return SIG_ERR;

	return old.sa_handler;
}


/*
 * Setup this process as daemon (ie. detach from any controlling terminal).
 */
int daemonize(void)
{
	pid_t pid;

	// let control flow return to caller (like eg. the shell)
	// also avoids being process group leader
	if ((pid = Fork()) != 0)
		exit(EXIT_SUCCESS);

	// 1st child continues (now cannot be process group leader)
	if (setsid() < 0) {
		log_err("Cannot become session leader.\n");   // shouldn't happen
		exit(EXIT_FAILURE);
	}
	// now I am process group leader and session leader

	// Being a daemon, must not react to SIGHUP.
	Signal(SIGHUP, SIG_IGN);

	// 1st child (the session group leader) terminates,
	// which makes us a non-session group leader, and as such,
	// unable to gain a controlling terminal (which is exactly what we want,
	// being a daemon) - so init becomes our parent (which avoids zombie-state)
	if ((pid = Fork()) != 0)
		exit(EXIT_SUCCESS);
	// 2nd child continues

	// Don't keep any directory (other than "/") in use.
	if (chdir("/") < 0) {
		log_err("Could not chdir() to /: %s\n", strerror(errno));
		exit(EXIT_FAILURE);
	}
	(void) umask(0);

	// Close standard file streams. I'm using fclose() for these instead of relying
	// on close() below, because mixing stream I/O and raw fd I/O operations
	// can have strange effects that I would very much like to avoid.
	fclose(stderr);
	fclose(stdout);
	fclose(stdin);
	// Close all other file descriptors, too.
	long maxfd = sysconf(_SC_OPEN_MAX);
	int i; for (i = 0; i < maxfd; ++i) {
		// Ignore any errors from close(), because we cannot not
		// do anything about it anyway.
		(void) close(i);
	}

	//openlog("mosro", LOG_PID, LOG_USER);

	return 0;
}
