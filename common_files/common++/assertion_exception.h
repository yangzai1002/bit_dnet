/**
 * @file
 * @brief  Interface and implementation of class AssertionException.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_ASSERTION_EXCEPTION_H
#define CNGICUVC_COMMON_ASSERTION_EXCEPTION_H


#include <common++/stacktrace.h>
#include <stdexcept>
#include <string>


namespace cngicuvc
{
namespace common
{


class Stacktrace;


/**
 * @brief  Exception that arose because of a failed assertion.
 *
 * An exception of this type is thrown when an invocation of
 * rwassert() evaluates to @c false.
 *
 * @see rwassert()
 */
class AssertionException : public std::logic_error
{
	const Stacktrace mTrace;

public:
	/**
	 * @brief  Create a new instance with specified message and stack trace.
	 *
	 * @param  message  text message to print on what()
	 * @param  trace  stack trace
	 */
	AssertionException(const std::string& message, const Stacktrace& trace)
		: std::logic_error(message)
		, mTrace(trace)
	{ }

	/** @brief  Destroy this instance */
	virtual ~AssertionException() throw()
	{ }

	/**
	 * @brief  Retrieve the stack trace from this instance.
	 * @return the stack trace
	 */
	virtual const Stacktrace& getStacktrace() const throw() {
		return mTrace;
	}
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_ASSERTION_EXCEPTION_H
