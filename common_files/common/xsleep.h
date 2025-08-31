/**
 * @file
 * @brief  Interface to sleep handling.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef COMMON_XSLEEP_H
#define COMMON_XSLEEP_H


#if defined(__cplusplus)
extern "C" {
#endif


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief  Block current thread for the specified amount of milliseconds.
 *
 * The amount of time that the current thread is blocked may not be
 * exactly equal to @a msec.
 * First, the granularity of the system timer may not match the timeout
 * specified. Second, scheduling delays may postpone the unblocking
 * of the thread indefinitely.
 *
 * No signals are affected in any way by this function.
 *
 * @param   msec  number of milliseconds to sleep
 */
void msleep(int msec);


#if defined(__cplusplus)
}
#endif


#endif  // COMMON_XSLEEP_H
