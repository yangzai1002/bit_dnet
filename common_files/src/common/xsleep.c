/**
 * @file
 * @brief  Implementation of sleep handling.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#define _POSIX_C_SOURCE 200112L         /* activate symbols from IEEE 1003.1-2004, incl. clock_nanosleep() */

#include <common/xsleep.h>
#include <common/xtime.h>

#include <time.h>
#include <errno.h>


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

#if !defined(__arm__)
void msleep(int msec)
{
	if (msec < 0)
		return;

	struct timespec timeout;
	clock_gettime(CLOCK_REALTIME, &timeout);
	xtime_timespec_add_ms(&timeout, msec);

	while (clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME, &timeout, NULL) < 0) {
		if (errno == EINTR) {
			continue;
		} else {
			// Should not happen.
			break;
		}
	}
}

#else

// Our arm-linux-uclibcgnueabi g++ v4.1.1 doesn't appear to know clock_nanosleep()
void msleep(int msec)
{
	// Negative input msecs will force an EINVAL on first call and just return.

	struct timespec req, rem;
	req.tv_sec = msec / 1000;
	req.tv_nsec = (msec % 1000) * (1000*1000);
	while (nanosleep(&req, &rem) < 0) {
		if (errno == EINTR) {
			// Restart interrupted system call with remaining time.
			req = rem;
			continue;
		} else {
			// Can only be EINVAL, but should only happen on first run.
			break;
		}
	}
}
#endif
