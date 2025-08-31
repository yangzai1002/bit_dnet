/**
 * @file
 * @brief  Interface to stack trace capturing.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef STACKTRACE_H
#define STACKTRACE_H


#if defined(__cplusplus)
extern "C" {
#endif


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/**
 * @brief  A stack frame of a stack trace.
 */
typedef struct {
	unsigned long mAddress;
	char *mMethodName;
	char *mFileName;
	int mLineNumber;
} stackframe_t;

/**
 * @brief  A full stack trace consists of a couple of stack frames.
 */
typedef struct {
	const stackframe_t *mFrames;    ///< array of stack frames
	unsigned mNumFrames;            ///< number of stack frames
	int mReason;                    ///< signal number, or 0 for user-requested
} stacktrace_t;

/**
 * @brief  Type of a handler function for catch_signal().
 */
typedef void (*signal_handler_t)(const stacktrace_t *trace);

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief  Set a handler function to call when the specified signal occurs.
 *
 * Currently, only the first such handler is used; subsequent calls to this functions
 * for other signals will use the same old handler.
 *
 * @param  signo  signal to catch
 * @param  func  the function to call on the signal (or NULL for a simple stack trace dump to stderr)
 */
void catch_signal(int signo, signal_handler_t func);

/**
 * @brief  Output stack trace to log via log_err().
 */
void stacktrace(void);

/**
 * @brief  Output stack trace to log via log_err(), but without resolving the addresses.
 *
 * Resolving the addresses into method name and line number can take a considerable
 * amount of time. If that is deemed unacceptable, this function can be used
 * instead of stacktrace(), which imposes no noticeable delay.
 */
void stacktrace_fast(void);


#if defined(__cplusplus)
}
#endif


#endif  // STACKTRACE_H
