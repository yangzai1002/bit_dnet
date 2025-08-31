/**
 * @file
 * @brief  Implementation of class AssertionHandler.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common++/rwassert.h>
#include <common++/assertion_exception.h>
#include <common++/stacktrace.h>
#include <common++/extended_stacktrace.h>
#include <common++/assertion_handler.h> //my added
#include <iostream>
#include <sstream>
#include <cstdarg>
#include <cstdio>

using std::string;
using std::ostringstream;


namespace cngicuvc
{
namespace common
{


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
 *  class members                                                         *
 *------------------------------------------------------------------------*/

//void AssertionHandler::setAction()
//{
//	// eg, activate throw() or abort()?
//}

//void AssertionHandler::setDump(bool active)
//{
//	// eg, activate dump of every assertion to stderr additionally?
//}

//void AssertionHandler::setLookupSymbols(bool active)
//{
//	// let Stacktrace lookup symbol names or not?
//}
/* //my added comment
void AssertionHandler::fail(const char *assertion, const char *file, unsigned line, const char *function)
{
	ostringstream o;
	o << "Assertion '" << assertion << "' failed in function '" << function << "' in " << file << ":" << line;

	const string& str = o.str();

	// Output assertion text to stderr immediately, so we get at least std::assert() behavior
	// if exceptions have been disabled or are otherwise ignored.
	fprintf(stderr, "%s\n", str.c_str());
	fflush(stderr);
	// Capture stack trace right now, but skip the first entry, because that describes
	// this very function we're currently in, which I neither need nor want in the stack trace.
	Stacktrace trace(1);

	throw AssertionException(str, trace);
}

void AssertionHandler::fail(const char *assertion, const char *file, unsigned line, const char *function, const char *fmt, ...)
{
	ostringstream o;
	o << "Assertion '" << assertion << "' failed in function '" << function << "' in " << file << ":" << line;

	// There does not seem to be a better way of streaming a va_list into an ostream...
	const size_t BUFSIZE = 1024;
	char tmp[BUFSIZE];
	va_list args;
	va_start(args, fmt);
	vsnprintf(tmp, BUFSIZE, fmt, args);
	va_end(args);
	o << " with: '" << tmp << "'";

	const string& str = o.str();

	// Output assertion text to stderr immediately, so we get at least std::assert() behavior
	// if exceptions have been disabled or are otherwise ignored.
	fprintf(stderr, "%s\n", str.c_str());
	fflush(stderr);
	// Capture stack trace right now, but skip the first entry, because that describes
	// this very function we're currently in, which I neither need nor want in the stack trace.
	Stacktrace trace(1);

	throw AssertionException(str, trace);
}
*/

}  // namespace common
}  // namespace cngicuvc
