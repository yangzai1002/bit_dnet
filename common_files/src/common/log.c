/**
 * @file
 * @brief  Flexible debugging and logging facilities.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common/log.h>
#include <common/xthread.h>
#include <common/timestamp.h>
#include <common/xmath.h>
#include <common/xstring.h>

#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdarg.h>
#include <string.h>
#include <errno.h>
#include <syslog.h>
#include <time.h>
#include <pthread.h>
#include <assert.h>


/*------------------------------------------------------------------------*
 *  local defines                                                         *
 *------------------------------------------------------------------------*/

/**
 * Max. number of components.
 * Currently, we're using two 32-bit words for components, whereof 2 bits (bits #30 and #31
 * of the first 32-bit word) are taken as debug level. The remaining bits are used as
 * on/off switch for up to 62 components.
 */
#define DBG_MAX_COMPONENTS  62


/* max. length of filenames */
#define MAX_FILENAMELEN 256

/* internal flags (used as bitmask) */
#define LOG_FLAG_MASK   0x00ff      // (this one must not intersect with the following)
#define LOG_USE_ERRNO   0x0100      // convert and display errno
//#define xxx 0x0200    // no longer used
#define LOG_IS_LOG      0x0400      // write to protocol file
#define LOG_IS_DEBUG    0x0800      // write to debug file


/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

static int dbg_max = DBG_MAX_COMPONENTS;

/* global debug flags, specified by user */
static int global_flags = LOG_TO_CONSOLE;

/* flag whether debugging has been used already since last log_reopen() */
static bool debug_active;

/* flag whether debug file has been and shall remain closed until next reopen() */
static bool debug_stopped;

/* name of the application */
static char appname[MAX_FILENAMELEN];

/* names of components, used for prepending debug-messages with them */
static const char *compnames[DBG_MAX_COMPONENTS];


/* file names of log and debug files */
static char logfilename[MAX_FILENAMELEN];
static char dbgfilename[MAX_FILENAMELEN];

/* file descriptors for log and debug files */
static FILE *logfile_fd;
static pthread_rdwr_t logfile_lock;     // lock for above
static FILE *dbgfile_fd;
static pthread_rdwr_t dbgfile_lock;     // lock for above


/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

static void log_doit(int type, const struct timeval *tim, const char *fmt, va_list ap, int flags)
{
	(void)type;     // currently not used
	int errno_save;
	char buf[LOG_MAXLEN];
	// argument 'type' currently unused (useful mainly for use with syslogd)

	errno_save = errno;

	// filter out globally disabled flags
	flags = (flags & (~LOG_FLAG_MASK)) | (flags & global_flags);
	// add in globally enabled flags
	flags |= global_flags;


	// Will probably need current time anyway.
	time_t t_mytime;
	if (tim == NULL)
		time(&t_mytime);
	else
		t_mytime = (time_t)tim->tv_sec;
	struct tm localTime;
	struct tm *pt_time = localtime_r(&t_mytime, &localTime);


	bool preamble = false;
	int off = 0;
	const int LOG_WITH_TIME = 4;   // deprecated
	if (flags & LOG_WITH_TIME) {
		// Old-style time specification; always prepends date and realtime,
		// and disallow any new-style flags.
		flags &= ~LOG_WITH_DATE & ~LOG_WITH_REALTIME & ~LOG_WITH_MSEC & ~LOG_WITH_USEC;
		// DEPRECATED; use combination of LOG_WITH_DATE and LOG_WITH_REALTIME
		// instead!
		off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), "%02d.%02d.%04d  %02d:%02d:%02d  ",
		                pt_time->tm_mday, pt_time->tm_mon+1, pt_time->tm_year+1900,
		                pt_time->tm_hour, pt_time->tm_min, pt_time->tm_sec);
	}

	if (flags & LOG_WITH_DATE) {
		// This will always be first; no padding possible.
		off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), "%04d-%02d-%02d  ",
		                pt_time->tm_year+1900, pt_time->tm_mon+1, pt_time->tm_mday);
	}
	if (flags & LOG_WITH_REALTIME) {
		preamble = true;
		off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), "%02d:%02d:%02d",
		                pt_time->tm_hour, pt_time->tm_min, pt_time->tm_sec);
	}
	if (flags & LOG_WITH_USEC) {
		preamble = true;
		timestamp_t us = xtime_microseconds();
		if (flags & LOG_WITH_REALTIME) {
			off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), ".%06lld", (us % 1000000));
		} else {
			// 13 digits for microsecond timestamps is sufficient for approx. 115 days before wraparound.
			off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), "%013lld", (us % 10000000000000));
		}
	} else if (flags & LOG_WITH_MSEC) {
		preamble = true;
		timestamp_t ms = xtime_microseconds() / 1000;
		if (flags & LOG_WITH_REALTIME) {
			off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), ".%03lld", (ms % 1000));
		} else {
			// 10 digits for millisecond timestamps is sufficient for approx. 115 days before wraparound.
			off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), "%10lld", (ms % 10000000000));
		}
	}
	if (preamble)
		off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), "  ");


	// print main content of log message
	off += vsnprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), fmt, ap);

	// must have errno handling first, because it changes the string
	if (flags & LOG_USE_ERRNO) {
		off += snprintf(buf+off, (size_t)SAT_0(LOG_MAXLEN-off), ": %s\n", strerror(errno_save));
		(void)off;  // no longer needed
	}

	if (flags & LOG_IS_LOG) {
		if (flags & LOG_TO_FILE) {
			// do log to protocol-file
			pthread_rdwr_rlock_np(&logfile_lock);
			if (logfile_fd != NULL) {
				fputs(buf, logfile_fd);
				fflush(logfile_fd);
			}
			pthread_rdwr_runlock_np(&logfile_lock);
		}
	}
	if (flags & LOG_IS_DEBUG) {
		if (flags & LOG_TO_FILE) {
			// do log to debug-file
			// open debug-file if first message since last log_reopen() and not already open
			// To avoid spurious write-locking, I'm checking 'dbgfile_fd' without lock.
			// This is safe because it's a single pointer that's only being read.
			// However, I must re-evaluate it later, with lock held.
			if ((dbgfile_fd == NULL) && (debug_active) && (dbgfilename[0] != '\0')) {
				pthread_rdwr_wlock_np(&dbgfile_lock);
				// Don't reopen if it was previously explicitly closed.
				if (!debug_stopped && (dbgfile_fd == NULL)) {
					dbgfile_fd = fopen(dbgfilename, "a+");
					//if (dbgfile_fd == NULL)
					//	fprintf(stderr, "### Couldn't open '%s' for writing.\n", dbgfilename);
				}
				pthread_rdwr_wunlock_np(&dbgfile_lock);
			}
			pthread_rdwr_rlock_np(&dbgfile_lock);
			if (dbgfile_fd != NULL) {
				fputs(buf, dbgfile_fd);
				fflush(dbgfile_fd);
			}
			pthread_rdwr_runlock_np(&dbgfile_lock);
		}
	}

	if (flags & LOG_TO_CONSOLE) {
		// do log to stderr
		fflush(stdout);
		fputs(buf, stderr);
		fflush(stderr);
	}
}


/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

int log_close(void)
{
	int ret = 0;

	pthread_rdwr_wlock_np(&logfile_lock);
	if (logfile_fd != NULL) {
		fclose(logfile_fd);
		logfile_fd = NULL;
	}
	pthread_rdwr_wunlock_np(&logfile_lock);

	pthread_rdwr_wlock_np(&dbgfile_lock);
	if (dbgfile_fd != NULL) {
		fclose(dbgfile_fd);
		dbgfile_fd = NULL;
	}
	pthread_rdwr_wunlock_np(&dbgfile_lock);
	debug_active = false;
	debug_stopped = true;

	return ret;
}


int log_reopen(void)
{
	int ret = 0;

	if ((logfile_fd != NULL) || (dbgfile_fd != NULL)) {
		fprintf(stderr, "### Log (%d) or Debug (%d) not null on log_reopen()\n", (logfile_fd != NULL), (dbgfile_fd != NULL));
		return -1;
	}

	if (global_flags & LOG_TO_FILE) {
		if (logfilename[0] != '\0') {
			pthread_rdwr_wlock_np(&logfile_lock);
			logfile_fd = fopen(logfilename, "a+");
			if (logfile_fd == NULL)
				ret = LOG_ERR_OPENLOGFILE;
			pthread_rdwr_wunlock_np(&logfile_lock);
		}
		// NOTE: debug-file is only opened on first output
		debug_stopped = false;
	}
	return ret;
}


int log_init(int flags, const char *lappname, const char *llogfilename, const char *ldbgfilename)
{
	int ret = 0;

	pthread_rdwr_init_np(&logfile_lock, NULL);
	pthread_rdwr_init_np(&dbgfile_lock, NULL);

	// initialize global logging flags with the user's ones
	global_flags = flags & LOG_FLAG_MASK;

	// copy application name (or some default if no name was given)
	if (lappname != NULL)
		snprintf(appname, MAX_FILENAMELEN, "%s", lappname);
	else
		snprintf(appname, MAX_FILENAMELEN, "app");

	logfilename[0] = dbgfilename[0] = '\0';
	if (llogfilename != NULL)
		snprintf(logfilename, MAX_FILENAMELEN, "%s", llogfilename);
	if (ldbgfilename != NULL)
		snprintf(dbgfilename, MAX_FILENAMELEN, "%s", ldbgfilename);
	log_close();
	ret = log_reopen();

	return ret;
}

// -------------------------------------

void log_msg(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	log_doit(LOG_INFO, NULL, fmt, ap, LOG_IS_LOG | LOG_IS_DEBUG | LOG_TO_CONSOLE | LOG_TO_FILE);
	va_end(ap);
}

void log_err(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	log_doit(LOG_ERR, NULL, fmt, ap, LOG_IS_LOG | LOG_IS_DEBUG | LOG_TO_CONSOLE | LOG_TO_FILE);
	va_end(ap);
}

void log_protocol(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	log_doit(LOG_ERR, NULL, fmt, ap, LOG_IS_LOG | LOG_IS_DEBUG | LOG_TO_CONSOLE | LOG_TO_FILE);
	va_end(ap);
}

void log_debug(const char *fmt, ...)
{
	va_list ap;

	debug_active = true;        // allow/force opening of debug-file
	va_start(ap, fmt);
	log_doit(LOG_ERR, NULL, fmt, ap, LOG_IS_DEBUG | LOG_TO_CONSOLE | LOG_TO_FILE);
	va_end(ap);
}

void log_errv(int component, const struct timeval *tim, const char *fmt, va_list ap)
{
	char buf[LOG_MAXLEN];
	const char* compstr = (component < 0 || component > dbg_max) ? "???" : compnames[component];
	snprintf(buf, LOG_MAXLEN, "%s[%s,%d]: %s", appname, compstr, 0, fmt);
	log_doit(LOG_ERR, tim, buf, ap, LOG_IS_LOG | LOG_IS_DEBUG | LOG_TO_CONSOLE | LOG_TO_FILE);
}

// still needed for some tools in rw_minitools
void log_sys(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	log_doit(LOG_ERR, NULL, fmt, ap, LOG_IS_LOG | LOG_IS_DEBUG | LOG_TO_CONSOLE | LOG_TO_FILE | LOG_USE_ERRNO);
	va_end(ap);
}

void log_dump(const char *pretext, const char *srcbuf, int len, int columns)
{
	const size_t BUFSIZE = LOG_MAXLEN * 3;      // 3 chars for each original byte
	char buf[BUFSIZE];
	static const char nulltext[1] = "";
	static const char pregap[] = "                      ";
	buf[0] = '\0';   // in case (len == 0), force string termination

	size_t cnt = 0;
	if (pretext == NULL) {
		pretext = nulltext;
	} else {
		size_t prelen = strlen(pretext);
		if (pretext[prelen-1] == '\n')
			cnt += xsnprintf(buf, BUFSIZE, cnt, "%s", pregap);
	}
	const unsigned char *ubuf = (const unsigned char *)srcbuf;
	int i; for (i = 0; i < len; ++i) {
		cnt += xsnprintf(buf, BUFSIZE, cnt, "%02x ", ubuf[i]);
		if ((((i+1) % columns) == 0) && (i+1 < len)) {
			cnt += xsnprintf(buf, BUFSIZE, cnt, "\n%s", pregap);
		}
	}
	// FIMXE: log_msg() truncates at LOG_MAXLEN
	log_msg("%s%s\n", pretext, buf);
}

// vim: set noet ts=4 sw=4:
// kate: indent-width 4; replace-tabs off; tab-width 4; space-indent off;
