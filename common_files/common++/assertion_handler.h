/**
 * @file
 * @brief  Interface to class AssertionHandler.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_ASSERTION_HANDLER_H
#define CNGICUVC_COMMON_ASSERTION_HANDLER_H


#ifdef __GNUC__
 #include <features.h>
 #ifndef cngicuvc_attribute_noreturn
 # if __GNUC_PREREQ(4,0)
 #  define cngicuvc_attribute_noreturn  __attribute__((__noreturn__))
 # else
 #  define cngicuvc_attribute_noreturn  /* ignore */
 # endif
 #endif
 #define NORETURN cngicuvc_attribute_noreturn
#else
 #define NORETURN
#endif


namespace cngicuvc
{
namespace common
{


/**
 * @brief  Container for assertion-handling functions.
 */
class AssertionHandler
{
public:
	/**
	 * @brief  Signal a failed assertion.
	 *
	 * This function throws an AssertionException that has a full stack trace included.
	 *
	 * @param  assertion  the assertion that failed, as string
	 * @param  file  file name where the failed assertion occurred
	 * @param  line  line number where the failed assertion occurred
	 * @param  function  name of the function where the failed assertion occurred
	 *
	 * @note This function usually is not called directly; use the macro rwassert() instead.
	 */
	static void fail(const char* assertion, const char* file,
	                 unsigned line, const char* function) NORETURN;

	/**
	 * @brief  Signal a failed assertion with custom text.
	 *
	 * This function throws an AssertionException that has a full stack trace included.
	 *
	 * @param  assertion  the assertion that failed, as string
	 * @param  file  file name where the failed assertion occurred
	 * @param  line  line number where the failed assertion occurred
	 * @param  function  name of the function where the failed assertion occurred
	 * @param  fmt  @c printf()-like format string
	 * @param  ...  @c printf()-like arguments
	 *
	 * @note This function usually is not called directly; use the macro rwassert2() instead.
	 */
	static void fail(const char* assertion, const char* file,
	                 unsigned line, const char* function, const char* fmt, ...) NORETURN;

private:
	/** This class is not meant to be instantiated. */
	AssertionHandler();
	~AssertionHandler();
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_ASSERTION_HANDLER_H
