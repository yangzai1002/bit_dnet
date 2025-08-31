/**
 * @file
 * @brief  Implementation of helper functions for time measurement and control.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common/xtime.h>
#include <common/xsleep.h>
#include <common/xmath.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <sys/time.h>
#include <time.h>
#include <string.h>
#include <errno.h>
#include <assert.h>


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

/* Number of bits in a 'char' type. */
#define BITS_PER_CHAR  8

/* Minimum value that a time_t variable can take. */
#ifndef TIME_T_MIN
#define TIME_T_MIN (0 < (time_t)-1 ? (time_t)0 : ~(time_t)0 << (sizeof(time_t) * BITS_PER_CHAR - 1))
#endif

/* Maximum value that a time_t variable can take. */
#ifndef TIME_T_MAX
#define TIME_T_MAX (~(time_t)0 - TIME_T_MIN)
#endif


#if 0
// Currently unused.
typedef struct {
	double correction_rate;
	timestamp_t last_get_time;
	timestamp_t last_time;
	timestamp_t first_time;
	timestamp_t measurement_num;
	timestamp_t initialisation_time;
	timestamp_t diff_time;
} xtime_SyncState;


/** Time sync error codes. */
#define TSYNC_OK        0
#define TSYNC_ERROR     -1
#endif

// Compiler-dependent setting of WARNUNUSEDRESULT declaration.
#ifndef RW_attribute_warn_unused_
# if (__GNUC__ - 0 >= 3)
#  define RW_attribute_warn_unused_  __attribute__((__unused__))
# else
#  define RW_attribute_warn_unused_  /* ignore */
# endif
#endif
#define WARNUNUSEDRESULT RW_attribute_warn_unused_

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

// Currently needed for backwards compatibility; do not use.
// It is not visible in the .h file, but still defined here
// for a transition period.
int xtime_init(void)
{
	return 0;
}

int xtime_wait_until(int milliseconds, int granularity, bool (*finish)(void))
{
	if ((milliseconds < 0) || (granularity < 0))
		return -1;

	unsigned millis = (unsigned)milliseconds;
	timestamp_t usec_start = xtime_microseconds();
	while ((xtime_microseconds() - usec_start) < (millis * 1000LL)) {
		if (finish && finish())
			return 1;
		msleep(granularity);
	}

	return 0;
}

timestamp_t xtime_wait_granular(timestamp_t *starttime, int timeout_ms, int granularity_ms)
{
	if (!starttime)
		return 0;

	if (timeout_ms < 0 || granularity_ms < 0)
		return *starttime = 0;

	if (*starttime == 0)
		return *starttime = xtime_microseconds();  // called first time; set starttime but do not wait/sleep

	if ((xtime_microseconds() - *starttime) > (timeout_ms * 1000LL))
		return *starttime = 0;                  // timeout reached

	msleep(granularity_ms);
	return *starttime;                              // timeout not yet reached
}

void xtime_busy_wait(long microseconds)
{
	unsigned wait = (unsigned)microseconds;
	timestamp_t start = xtime_microseconds();
	while ((xtime_microseconds() - start) < wait)
		/* nothing */;
}

int xtime_timeval_cmp(const struct timeval *__restrict__ tv1, const struct timeval *__restrict__ tv2)
{
	assert((time_t)0.2 == (time_t)0.4);     // time_t is expected to be an integer type

	const time_t diff = tv1->tv_sec - tv2->tv_sec;
	if (diff == 0) {
		// It now all depends on the microseconds portion.
		const long microdiff = tv1->tv_usec - tv2->tv_usec;
		return (microdiff < 0 ? -1 : (microdiff > 0));
	}
	return (diff < 0 ? -1 : 1);
}

int xtime_timeval_add_ms(struct timeval *tv, long milliseconds)
{
	assert(milliseconds >= 0);

	// Avoid overflow of 'tv->tv_usec', which might be only 32-bit wide,
	// by reducing 'milliseconds' to a manageable scale first.
	long seconds = 0;
	if (milliseconds >= 1000) {
		seconds = (milliseconds / 1000);
		milliseconds -= (seconds * 1000);
		if (TIME_T_MAX - tv->tv_sec < seconds) {
			errno = EOVERFLOW;
			return -1;
		}
		tv->tv_sec += seconds;
	}
	tv->tv_usec += milliseconds * 1000;
	if (tv->tv_usec >= 1000*1000) {
		if (TIME_T_MAX - tv->tv_sec < 1) {
			// Roll back any changes that have been done to 'tv'.
			tv->tv_usec -= (milliseconds * 1000);
			tv->tv_sec -= seconds;
			errno = EOVERFLOW;
			return -1;
		}
		tv->tv_usec -= 1000*1000;
		tv->tv_sec += 1;
	}
	return 0;
}

// to be DEPRECATED: use xtime_timeval_cmp() instead
long xtime_timeval_diff(const struct timeval *__restrict__ start, const struct timeval *__restrict__ end)
{
	long sec = end->tv_sec - start->tv_sec;
	long usec = end->tv_usec - start->tv_usec;
	if (usec < 0) {
		sec -= 1;
		usec += 1000*1000;
	}

	// total elapsed time in ms
	const long total = (sec * 1000) + (usec / 1000);

	return total;
}

// to be DEPRECATED: use xtime_timeval_cmp() instead
bool xtime_timeval_is_elapsed(const struct timeval *start, long interval)
{
	assert(interval >= 0);

	struct timeval curr;
	gettimeofday(&curr, NULL);

	const long total = xtime_timeval_diff(start, &curr);
	return (total >= interval);
}

// DEPRECATED: use xtime_timeval_diff() instead
long xtime_time_diff(const struct timeval *__restrict__ start, const struct timeval *__restrict__ end)
{
	return xtime_timeval_diff(start, end);
}

// DEPRECATED: use xtime_timeval_is_elapsed() instead
bool xtime_isElapsed(const struct timeval *start, long msec_wait)
{
	return xtime_timeval_is_elapsed(start, msec_wait);
}

// DEPRECATED; retained for binary compatibility only; use xtime_timeval_add_ms() instead
/**
 * @brief   Add specified number of microseconds to specified struct timeval.
 * @param   start  reference time
 * @param   timeout_us  microseconds to add to @a starttime
 * @return  0 on success, or <0 on error
 */
int xtime_addTimeout_us(struct timeval *start, long timeout_us)
{
	if (timeout_us < 0)
		return -1;

	const long sec = timeout_us / (1000*1000);
	const long usec = timeout_us - (sec * 1000*1000);
	start->tv_sec += sec;
	start->tv_usec += usec;
	if (start->tv_usec >= 1000*1000) {
		start->tv_sec += 1;
		start->tv_usec -= 1000*1000;
	}
	if (start->tv_sec < 0) {
		// Overflow.
		return -1;
	}

	return 0;
}

#define STATIC_ASSERT(COND,MSG) typedef char static_assertion_##MSG[(COND)?1:-1] WARNUNUSEDRESULT

int xtime_timespec_cmp(const struct timespec *ts1, const struct timespec *ts2)
{
	// POSIX.1 states that timespec::tv_nsec is a signed long, and timespec::tv_sec is a time_t,
	// which is defined to be "a signed value".
	// Now, C99 seems to allow time_t to be a non-integer value, even a complex one (though
	// POSIX disallows the latter), but we're content with assuming an integer type for now.
	STATIC_ASSERT((time_t)0.2 == (time_t)0.4, time_t_must_be_an_integer_type);

	const time_t diff = ts1->tv_sec - ts2->tv_sec;
	if (diff == 0) {
		// It now all depends on the nanoseconds portion.
		const long nanodiff = ts1->tv_nsec - ts2->tv_nsec;
		return (nanodiff < 0 ? -1 : (nanodiff > 0));
	}
	return (diff < 0 ? -1 : 1);
}

int xtime_timespec_add_ms(struct timespec *ts, long milliseconds)
{
	assert(milliseconds >= 0);

	// Avoid overflow of 'ts->tv_nsec', which might be only 32-bit wide,
	// by reducing 'milliseconds' to a manageable scale first.
	long seconds = 0;
	if (milliseconds >= 1000) {
		seconds = (milliseconds / 1000);
		milliseconds -= (seconds * 1000);
		if (TIME_T_MAX - ts->tv_sec < seconds) {
			errno = EOVERFLOW;
			return -1;
		}
		ts->tv_sec += seconds;
	}
	ts->tv_nsec += milliseconds * 1000*1000;
	if (ts->tv_nsec >= 1000*1000*1000) {
		if (TIME_T_MAX - ts->tv_sec < 1) {
			// Roll back any changes that have been done to 'ts'.
			ts->tv_nsec -= (milliseconds * 1000*1000);
			ts->tv_sec -= seconds;
			errno = EOVERFLOW;
			return -1;
		}
		ts->tv_nsec -= 1000*1000*1000;
		ts->tv_sec += 1;
	}
	return 0;
}

#if 0
static char *xtime_asc(const struct tm *tp, char *buf)
{
	(void)asctime_r(tp, buf);
	buf[strlen(buf) - 1] = '\0';    // remove trailing '\n'
	return buf;
}

/**
 * @brief   Return string representation (in local time) of specified time_t.
 * @param   tim  a time_t with number of seconds since 00:00:00 UTC, January 1, 1970
 * @param   buf  buffer for resulting string (must be at least 26 chars, according to glibc's asctime_r())
 * @return  pointer to @a buf
 */
// Currently not used.
char *xtime_asctime(const time_t *tim, char *buf);
char *xtime_asctime(const time_t *tp, char *buf)
{
	struct tm ttime;
	(void)localtime_r(tp, &ttime);
	return xtime_asc(&ttime, buf);
}
#endif

// ------------------------------------------------------------------------

#if 0
// Currently unused.
/**
 * @brief  Weekday definitions for return value of xtime_weekday().
 */
enum eTimeWeekday {
	WEEKDAY_MONDAY    = 0,
	WEEKDAY_TUESDAY   = 1,
	WEEKDAY_WEDNESDAY = 2,
	WEEKDAY_THURSDAY  = 3,
	WEEKDAY_FRIDAY    = 4,
	WEEKDAY_SATURDAY  = 5,
	WEEKDAY_SUNDAY    = 6
};

/**
 * @brief   Calculate day of week for specified date.
 * @param   year  the year (1582-????)
 * @param   month  the month (1-12)
 * @param   day  day of month (1-31)
 * @return  weekday (0-6: Monday..Sunday)
 */
int xtime_weekday(int y, int m, int d)
{
	// Cumulative days since last march 1st.
	static const int k[] = { 306, 337, 0, 31, 61, 92, 122, 153, 184, 214, 245, 275 };
	int daynum;

	if (m < 3) y -= 1;              // determine year with last mar-1 */
	daynum = (y * 365) + (y / 4) - (y / 100) + (y / 400);   // daynumber of last mar-1
	daynum += k[m - 1];             // days since last mar-1 till this-1 */
	daynum += d - 1;                // days since this-1 */
	daynum -= 578040;               // normalize to 1582-10-15 (day of calendar reform)
	daynum = (daynum - 3) % 7;      // return weekday in required format */
	return daynum;
}
#endif

// ------------------------------------------------------------------------

#if 0
// Currently unused.
/**
 * @brief   Initialize time synchronization with a certain correction rate.
 * @param   state  synchronization state
 * @param   correction_rate_param  ...
 */
void xtime_init_sync(xtime_SyncState *state, double correction_rate_param);
void xtime_init_sync(xtime_SyncState *state, double correction_rate_param)
{
	state->correction_rate = correction_rate_param;
	state->last_time = 0;
	state->last_get_time = 0;
	state->first_time = 0;
	state->measurement_num = 0;
	state->diff_time = 0;
	state->initialisation_time = 10 * 1000000;
}

/**
 * @brief  Give the two times that are supposed to be as close to each other as possible.
 *
 * There is a relative time given and a absolute time.
 * The absolute time can be noisy and without drift and.
 * The relative time with drift and offset, but without noise.
 *
 * @param  state  synchronization state
 * @param  rel_time  relative time
 * @param  abs_time  absolute time
 */
void xtime_sync_measurement(xtime_SyncState *state, timestamp_t rel_time, timestamp_t abs_time);
void xtime_sync_measurement(xtime_SyncState *state, timestamp_t rel_time, timestamp_t abs_time)
{
	timestamp_diff_t dtime = rel_time - abs_time;

	if (state->measurement_num == 0) {
		state->first_time = rel_time;
	}
	if ((timestamp_diff_t)(rel_time - state->first_time) < (timestamp_t)state->initialisation_time) {
		state->diff_time = (state->measurement_num * state->diff_time + dtime) / (state->measurement_num + 1);
	} else {
		const timestamp_diff_t ddtime_real = llabs(dtime - state->diff_time);
		const timestamp_diff_t dsign = SIGN(dtime - state->diff_time);
		timestamp_t ddtime_allowed = (timestamp_t)(state->correction_rate * dtime);
		ddtime_allowed = dsign * MIN(ddtime_allowed, ddtime_real);
		state->diff_time += ddtime_allowed;
	}
	state->measurement_num += 1;
}

/**
 * @brief  Transfrom relative time into absolute time reference.
 *
 * Absolute can e.g. be the xmicroseconds time or real time.
 *
 * @param  state  synchronization state
 * @param  rel_time  relative time
 * @return absolute time
 */
timestamp_t xtime_get_sync_time(xtime_SyncState *state, timestamp_t rel_time);
timestamp_t xtime_get_sync_time(xtime_SyncState *state, timestamp_t rel_time)
{
	const timestamp_diff_t buffer_time = rel_time - state->diff_time;

	if (state->last_get_time == 0)
		state->last_get_time = (timestamp_t)buffer_time;
	else
		state->last_get_time = MAX(buffer_time, state->last_get_time);

	return buffer_time;
}
#endif

// ------------------------------------------------------------------------

#if 0
/**
 * @brief  Wrapper function for the gettimeofday time interface.
 *
 * Just transforms the timeval struct given by gettimeofday to timestamp_t.
 *
 * @return time of day in microseconds, or -1 for failure
 * @note   Deprecated; use xtime_microseconds() instead.
 */
// This function is deprecated and is to be removed.
timestamp_t xtime_gettimeofday_microseconds(void)
{
	timestamp_t usec_time;
	struct timeval tv;
	const int ret = gettimeofday(&tv, NULL);
	if (ret == 0)
		usec_time = tv.tv_usec + 1000000 * tv.tv_sec;
	else
		usec_time = -1;
	return usec_time;
}

/**
 * @brief   Wrapper function for the gettimeofday time interface
 *
 * This means that it synchronizes the two time values obtained by the
 * gettimeofday and xtime_microseconds functions, based on the CMOS
 * clock and CPU cycle respectively. It's applicable in an analogous
 * manner to the gettimeofday function, without the opion to define a
 * special timezone.
 *
 * @param   tv  revised time
 * @return  0 for success, or -1 for failure (in which case @a errno is
 *          set appropriately)
 * @note    Deprecated; use gettimeofday(2) instead.
 */
// This function is deprecated and is to be removed.
int xtime_gettimeofday(struct timeval *tv)
{
	const int ret = gettimeofday(tv, NULL);
	if (ret == 0) {
		const timestamp_t microXtime = xtime_microseconds();
		const timestamp_t secXtime = microXtime / 1000000;                // portion of the seconds
		const timestamp_t usecXtime = microXtime - secXtime * 1000000;    // portion of the microseconds

		// to ensure the proper difference between
		// between the two portions of the microseconds
		timestamp_t diff = (timestamp_t)tv->tv_usec - usecXtime;
		diff = diff < 0 ? diff + 1000000 : diff;

		const timestamp_t microCorrect = (timestamp_t)tv->tv_sec * 1000000 + (timestamp_t)tv->tv_usec - diff;
		const timestamp_t secCorrect = microCorrect / 1000000;                // portion of the seconds
		const timestamp_t usecCorrect = microCorrect - secCorrect * 1000000;  // portion of the microseconds

		tv->tv_sec = (int)secCorrect;
		tv->tv_usec = (int)usecCorrect;
	}
	return ret;
}
#endif
