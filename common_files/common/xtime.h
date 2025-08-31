/**
 * @file
 * @brief  Interface to helper functions for time measurement and control.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef XTIME_H
#define XTIME_H


#include "timestamp.h"

#include <sys/time.h>


#ifndef _attribute_deprecated_
# if __GNUC_PREREQ(3,3)
#  define _attribute_deprecated_  __attribute__((__deprecated__))
# else
#  define _attribute_deprecated_  /* ignore */
# endif
#endif

#define DEPRECATED  _attribute_deprecated_


#if defined(__cplusplus)
extern "C" {
#endif


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

#define SECOND_TO_USEC_FACTOR    1000000        /** factor to convert seconds to microseconds */
#define USEC_TO_SECOND_FACTOR    0.000001       /** factor to convert microseconds to seconds */
#define SECOND_TO_MSEC_FACTOR    1000           /** factor to convert seconds to milliseconds */
#define MSEC_TO_SECOND_FACTOR    0.001          /** factor to convert milliseconds to seconds */
#define MSEC_TO_USEC_FACTOR      1000           /** factor to convert milliseconds microseconds */
#define USEC_TO_MSEC_FACTOR      0.001          /** factor to convert microseconds to milliseconds */

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief   Sleep for specified amount of milliseconds, or return early when specified
 *          function returns true.
 *
 * @param   milliseconds  number of ms to wait at max in total
 * @param   granularity  number of ms for each poll interval
 * @param   finish  function to call on each poll interval to check for premature end
 * @return  1 if exit forced by specified function, or 0 if timeout reached
 */
int xtime_wait_until(int milliseconds, int granularity, bool (*finish)(void));

/**
 * @brief   Wait in small portions for a specified amount of total milliseconds
 *
 * This is similar to xtime_wait_until() but without a callback function.@n
 * Example usage:
 * @code
 * timestamp_t starttime = 0;
 * while (xtime_wait_granular(&starttime, max_timeout_ms, interval_ms))
 *   if (<check your condition>)   // check will be performed every <interval> ms
 *     break;
 * if (starttime <= 0)
 *   <timeout reached>
 * @endcode
 *
 * @param   starttime  pointer to a timestamp. Has to be 0 on first call of this function!
 * @param   timeout_ms  number of ms to wait at max in total
 * @param   granularity_ms  number of ms for each call
 * @return  same value as in starttime,  ==0 if total timeout is reached, !=0 if timeout is not yet reached
 */
timestamp_t xtime_wait_granular(timestamp_t *starttime, int timeout_ms, int granularity_ms);

/**
 * @brief   Wait for specified amount of microseconds.
 *
 * This does not put the process to normal sleep, but uses busy-looping
 * to achieve sub-millisecond precision. Use with care.@n
 * This function uses xtime_microseconds() internally,
 * so timestamp_init() should have been called before.
 *
 * @param   microseconds  number of us to wait
 */
void xtime_busy_wait(long microseconds);


/**
 * @brief   Compare two absolute times in struct timevals.
 * @param   tv1  first timeval
 * @param   tv2  second timeval
 * @retval  -1  if @a tv1 is less than @a tv2
 * @retval  0  if @a tv1 equals @a tv2
 * @retval  1  if @a tv1 is greater than @a tv2
 */
int xtime_timeval_cmp(const struct timeval *tv1, const struct timeval *tv2);

/**
 * @brief  Add specified number of milliseconds to a struct timeval.
 *
 * On input, the contents of @a tv must be a valid timeval structure, and
 * the parameter @a milliseconds must be positive.
 *
 * On error, the contents of @a tv are kept unmodified.
 *
 * @param  tv  pointer to a valid timeval structure
 * @param  milliseconds  number of milliseconds to add
 * @retval 0  on success
 * @retval -1  with (errno == EOVERFLOW) if the operation would lead to overflow of @a tv->tv_sec
 */
int xtime_timeval_add_ms(struct timeval *tv, long milliseconds);

/**
 * @brief   Return the number of milliseconds between the two specified times.
 * @param   tv1  start time
 * @param   tv2  end time
 * @return  number of milliseconds between @a tv1 and @a tv2
 */
long xtime_timeval_diff(const struct timeval *tv1, const struct timeval *tv2);

/**
 * @brief   Return whether the specified amount of milliseconds has passed.
 * @param   start  reference time
 * @param   milliseconds  number of milliseconds to check for
 * @return  true if at least @a milliseconds ms have been passed, or false otherwise
 */
bool xtime_timeval_is_elapsed(const struct timeval *start, long milliseconds);

/**
 * @brief   Return the number of milliseconds between the two specified times.
 * @param   starttime  start time
 * @param   endtime  end time
 * @return  number of milliseconds between @a starttime and @a endtime
 * @deprecated  Use xtime_timeval_diff() instead.
 */
long xtime_time_diff(const struct timeval *starttime, const struct timeval *endtime) DEPRECATED;

/**
 * @brief   Return whether the specified amount of milliseconds has passed
 *          since the specified start time.
 * @param   starttime  reference time
 * @param   milliseconds  number of milliseconds to check for
 * @return  true if at least @a milliseconds ms have been passed, or false otherwise
 * @deprecated  Use xtime_timeval_is_elapsed() instead.
 */
bool xtime_isElapsed(const struct timeval *starttime, long milliseconds) DEPRECATED;


/**
 * @brief   Compare two absolute times in struct timespecs.
 * @param   ts1  first timespec
 * @param   ts2  second timespec
 * @retval  -1  if @a ts1 is less than @a ts2
 * @retval  0  if @a ts1 equals @a ts2
 * @retval  1  if @a ts1 is greater than @a ts2
 */
int xtime_timespec_cmp(const struct timespec *ts1, const struct timespec *ts2);

/**
 * @brief  Add specified number of milliseconds to a struct timespec.
 *
 * On input, the contents of @a ts must be a valid timespec structure, and
 * the parameter @a milliseconds must be positive.
 *
 * On error, the contents of @a ts are kept unmodified.
 *
 * @param  ts  pointer to a valid timespec structure
 * @param  milliseconds  number of milliseconds to add
 * @retval 0  on success
 * @retval -1  with (errno == EOVERFLOW) if the operation would lead to overflow of @a ts->tv_sec
 */
int xtime_timespec_add_ms(struct timespec *ts, long milliseconds);


#if defined(__cplusplus)
}
#endif


#endif  // XTIME_H
