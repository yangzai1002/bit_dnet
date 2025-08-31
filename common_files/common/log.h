/**
 * @file
 * @brief  Flexible debugging and logging facilities.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef LOG_H
#define LOG_H


#include <stdbool.h>


#if defined(__cplusplus)
extern "C" {
#endif


// Let gcc warn about incorrect printf() format strings.
#ifdef __GNUC__
# ifndef PRINTF_FORMAT
#  define PRINTF_FORMAT(a,b) __attribute__ ((format (printf, a, b)))
# endif
#else
# ifndef PRINTF_FORMAT
#  define PRINTF_FORMAT(a,b)
# endif
#endif


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/*
 * flags for log_init() and log_setflags()
 * (one bit for each flag)
 */

/** Globally enable logging to console. */
#define LOG_TO_CONSOLE          1

/** Globally enable logging to file. */
#define LOG_TO_FILE             2

/** Prepend log-messages with date and time. NO LONGER SUPPORTED. */
//#define LOG_WITH_TIME         4

/** Prepend with date in YYYY-MM-DD format. */
#define LOG_WITH_DATE           8

/** Prepend with real time in HH:MM:SS format. */
#define LOG_WITH_REALTIME       16

/** Prepend time in milliseconds precision. */
#define LOG_WITH_MSEC           32

/** Prepend time in microseconds precision. */
#define LOG_WITH_USEC           64


/**
 * Max. length of a log message
 */
#define LOG_MAXLEN      4096


/**
 * Error codes
 */
#define LOG_ERR_OPENLOGFILE  -1         ///< log file could not be opened
#define LOG_ERR_OPENDBGFILE  -2         ///< debug file could not be opened
#define LOG_ERR_PARAMETER    -3         ///< wrong parameters specified


/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief   Initialize logging.
 * @param   flags  some flags that control the logging
 * @param   appname  application name to include in log messages
 * @param   logfilename  filename of log file
 * @param   dbgfilename  filename of debug file
 * @return  0 on success, or -1 on error
 */
int log_init(int flags, const char *appname, const char *logfilename, const char *dbgfilename);

/**
 * @brief   Close log and debug file(s).
 * @return  0 on success, or -1 on error
 */
int log_close(void);

/**
 * @brief   Reopen log and debug file(s), if not already/still open.
 * @return  0 on success, or -1 on error
 */
int log_reopen(void);

/**
 * @brief   Log an informational message.
 * @param   fmt  printf()-like format string
 */
void log_msg(const char *fmt, ...) PRINTF_FORMAT(1,2);

/**
 * @brief   Log an error message.
 * @param   fmt  printf()-like format string
 */
void log_err(const char *fmt, ...) PRINTF_FORMAT(1,2);

/**
 * @brief   Log a protocol message (ie. both to protocol and debug file).
 *
 * This function is for internal use of the logging system only and should not
 * be used by users. Use log_msg() or log_err() instead.
 *
 * @param   fmt  printf()-like format string
 */
void log_protocol(const char *fmt, ...) PRINTF_FORMAT(1,2);

/**
 * @brief   Log a debug message (ie. to debug file only).
 *
 * This function is for internal use of the logging system only and should not
 * be used by users. Use log_dbg() instead.
 *
 * @param   fmt  printf()-like format string
 */
void log_debug(const char *fmt, ...) PRINTF_FORMAT(1,2);

#ifdef WITH_EXTRA_LOG
/**
 * @brief   Log an error for specified component with specified timestamp. (Currently experimental)
 * @param   component  the component
 * @param   tim  timestamp to use for log message
 * @param   fmt  printf()-like format string
 */
void log_errv(int component, const struct timeval *tim, const char *fmt, va_list ap);
#endif

/**
 * @brief   Log an error that occurred during a system-call (and report its errno).
 * @param   fmt  printf()-like format string
 */
void log_sys(const char *fmt, ...) PRINTF_FORMAT(1,2);

/**
 * @brief   Log a message as hex dump with an (optional) pretext.
 * @param   pretext  text to prepend to log message
 * @param   buf  buffer with raw message data
 * @param   len  number of bytes to log from \a buf
 * @param   columns  number columns to use per line
 */
void log_dump(const char *pretext, const char *buf, int len, int columns);


/**
 * Macro to convert a numeric literal to a string literal.
 * Has to use indirection, due to the way the preprocessor works.
 */
#define STR_INTERNAL(a) #a
#define STR(a)          STR_INTERNAL(a)


/** Print an error message if the specified condition is true. */
#define TRACE(expr)                                              \
  do {                                                           \
    if (expr) {                                                  \
      log_err("file %s:%d (%s): trace condition '%s' matched\n", \
              __FILE__, __LINE__, __PRETTY_FUNCTION__,           \
              #expr);                                            \
    }                                                            \
  } while (0)


/** Print an error message if the specified condition is not true. */
#define ASSERT(expr)                                             \
  do {                                                           \
    if (expr) { } else {                                         \
      log_err("file %s:%d (%s): assertion '%s' failed\n",        \
              __FILE__, __LINE__, __PRETTY_FUNCTION__,           \
              #expr);                                            \
      abort();                                                   \
    }                                                            \
  } while (0)


#if defined(__cplusplus)
}
#endif


#endif  // LOG_H
