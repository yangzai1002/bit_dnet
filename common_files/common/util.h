/**
 * @file
 * @brief  Some utility and convenience functions.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef UTIL_H
#define UTIL_H


#include <sys/types.h>


#if defined(__cplusplus)
extern "C" {
#endif


/*------------------------------------------------------------------------*
 *  global defines                                                        *
 *------------------------------------------------------------------------*/

/**
 * @deprecated  use <tt>true</tt> instead
 */
#ifndef TRUE
#define TRUE 1
#endif

/**
 * @deprecated  use <tt>false</tt> instead
 */
#ifndef FALSE
#define FALSE 0
#endif


/** Convenience declaration of a signal handler function. */
typedef void Sigfunc(int);

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief   Calculate the order of the specified integer value.
 *
 * This is equal to the number of (decimal) digits.
 * @param   value  the value to process
 * @return  number of decimal digits that @a value has
 */
int calc_int_len(unsigned int value);

/**
 * @brief   Print the specified string to screen, with specified prefix.
 *
 * ASCII control codes (i.e. <32 and 127) are not printed as is,
 * but as escape sequences.
 * @param   pretext  text to use for prepending string
 * @param   buf  the text to print
 * @param   len  number of chars to consider from @a buf
 * @param   columns  number of columns to use per line
 */
void dump_text(const char *pretext, const char *buf, int len, int columns);

/**
 * @brief   Dump the specified memory block to screen, with specified prefix.
 *          Every char is represented as its ASCII code (in hex).
 * @param   pretext  text to use for prepending string
 * @param   buf  the text to print
 * @param   len  number of chars to consider from @a buf
 * @param   columns  number of columns to use per line
 * @deprecated  use log_dump() instead
 */
void dump_buf(const char *pretext, const char *buf, int len, int columns);

/**
 * @brief   Return full filename of own process.
 * @return  filename, or NULL on error
 */
const char *get_self_filename(void);

/**
 * @brief   Return full basename (ie, name of directory) of own process.
 * @return  filename, or NULL on error
 */
const char *get_self_basename(void);

/**
 * @brief   Wrapper for signal() that uses sigaction internally.
 * @param   signo  signal number to process
 * @param   func  pointer to function that is to handle specified signal
 * @return  old signal handler for specified signal
 */
Sigfunc *Signal(int signo, Sigfunc *func);

/**
 * @brief   Detach current process from terminal, making it a daemon.
 * @return  0 on success, <0 on error
 */
int daemonize(void);


#if defined(__cplusplus)
}
#endif


#endif  // UTIL_H
