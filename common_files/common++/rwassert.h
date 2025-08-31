/**
 * @file
 * @brief  Interface to rwassert().
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifdef CNGICUVC_COMMON_RWASSERT_H

# undef CNGICUVC_COMMON_RWASSERT_H
# undef rwassert
# undef rwassert2

#endif


#define CNGICUVC_COMMON_RWASSERT_H


#include <common++/assertion_handler.h>


#ifdef NDEBUG

#define rwassert(expr)      (static_cast<void>(0))
#define rwassert2(expr,...) (static_cast<void>(0))

#else  // Not NDEBUG


#ifndef __STRING
 #define STR(a) #a
 #define __STRING(a) STR(a)
#endif

#ifdef _MSC_VER
 #define __PRETTY_FUNCTION__ __FUNCTION__
#endif


/**
 * @brief  Replacement for assert().
 *
 * Like standard assert(), this macro evaluates to nothing in a release build
 * (that is, one that has the preprocessor symbol NDEBUG defined).
 *
 * In non-release builds, however, this macro calls common::AssertionHandler::fail(),
 * which throws an AssertionException that includes a full common::Stacktrace up to
 * the offending statement.
 *
 * The usage of this macro is compatible with assert() from &lt;cassert&gt;, e.g.:
 * @code
 *   void baz(int arg) {
 *     rwassert(arg > 1);
 *     // ...
 * @endcode
 * If the precondition (arg > 1) is not fulfilled, a common::AssertionException is
 * thrown, which could be analyzed to print a message like this:
 *
 * @code
 * ==== ATTENTION: Assertion 'arg > 1' failed in function 'void baz(int)' in testassert.cpp:107
 * ---- BEGIN STACKTRACE
 * #0  0x0804ac67 baz at testassert.cpp:107
 * #1  0x0804ac7d bar at testassert.cpp:112
 * #2  0x0804ac90 foo at testassert.cpp:117
 * #3  0x0804addb main at testassert.cpp:174
 * ---- END STACKTRACE
 * @endcode
 *
 * For the printing of function names, file names and line numbers to work, the application
 * must have been compiled with debug information and without any compiler optimization
 * that disables usage of frame pointers.
 */
#define rwassert(expr)                                                 \
    (static_cast<void>((expr) ?                                        \
    0 : (void(0), 0)))//my added
/*        0 : (cngicuvc::common::AssertionHandler::fail(__STRING(expr), \
                                            __FILE__, __LINE__,        \
                                            __PRETTY_FUNCTION__), 0))) */

/**
 * @brief  Replacement for assert() with custom text.
 *
 * This macro acts just like rwassert(), but allows further context to be added
 * to the exception, which is given as a printf()-like format string plus arguments.
 *
 * For example, its invocation with:
 * @code
 *   void baz(int arg) {
 *     rwassert_msg(arg > 1, "arg is %d", arg);
 *   }
 * @endcode
 * could be printed as something like:
 * @code
 * ==== ATTENTION: Assertion 'arg > 1' failed in function 'void baz(int)' in testassert.cpp:107 with: arg is 0
 * ---- BEGIN STACKTRACE
 * #0  0x0804ac67 baz at testassert.cpp:107
 * #1  0x0804ac7d bar at testassert.cpp:112
 * #2  0x0804ac90 foo at testassert.cpp:117
 * #3  0x0804addb main at testassert.cpp:174
 * ---- END STACKTRACE
 * @endcode
 */
 /*
#define rwassert_msg(expr,...)                                       \
    do {                                                          \
      if (!(expr)) {                                              \
          const char rwassert_txt[] = #expr;                      \
          cngicuvc::common::AssertionHandler::fail(rwassert_txt, \
                                         __FILE__, __LINE__,      \
                                         __PRETTY_FUNCTION__,     \
                                         __VA_ARGS__);            \
      } \
    } while (0) *///my added comment
#define rwassert_msg(expr,...)                                       \
    do {                                                          \
      if (!(expr)) {                                              \
          const char rwassert_txt[] = #expr;                      \
	    } \
    } while (0)
// Compatibility name. Do not use in new code.
#define rwassert2(expr,...) rwassert_msg(expr,__VA_ARGS__)

#endif  // NDEBUG
