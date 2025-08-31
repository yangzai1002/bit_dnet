/**
 * @file
 * @brief  Interface to class ExtendedStacktrace.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_EXTENDED_STACKTRACE_H
#define CNGICUVC_COMMON_EXTENDED_STACKTRACE_H


#include <common++/stacktrace.h>

#include <string>
#include <cstddef>
#include <cstdlib>
#include <cstring>


namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/**
 * @brief  Representation of a stack frame with symbols.
 *
 * An ExtendedStackframe consists of an address (the position of the instruction pointer
 * inside the stack frame's function), and the debug symbols associated with
 * this address (i.e. file name, function name, and line number).
 * If the program has not been compiled with debug information, these symbols
 * are not defined.
 */
struct ExtendedStackframe
{
	unsigned long address;          ///< original instruction address

	char* file;                     ///< file name
	char* method;                   ///< name of method/function
	unsigned line;                  ///< line number in file

	ExtendedStackframe()
		: address(0)
		, file(0)
		, method(0)
		, line(0)
	{ }

	~ExtendedStackframe()
	{
		if (file != 0) free(file);
		if (method != 0) free(method);
	}

	unsigned long getAddress() const { return address; }
	const char* getMethodName() const { return method; }
	const char* getFileName() const { return file; }
	unsigned getLineNumber() const { return line; }

	// Compatibility accessor functions, do not use in new code.
	bool hasSymbols() const { return (file != 0); }

private:
	ExtendedStackframe(const ExtendedStackframe& other);            // disable
	ExtendedStackframe& operator=(const ExtendedStackframe& other); // disable
};


/**
 * @brief  Representation of a stack trace with symbols.
 *
 * Unlike a simple Stacktrace, an ExtendedStacktrace allows lookup of symbol names
 * for all its addresses.
 *
 * Be aware that collecting symbol names can be a very time-consuming operation.
 * Currently, it works by exec'ing the @c addr2line program on the currently running
 * process. Thus, it is not async-safe and should not be used from within a
 * sigaction(2)-based signal handler such as ones defined by class SignalHandler.
 *
 * An ExtendedStacktrace can only be created with an existing Stacktrace:
 * @code
 * Stacktrace trace = ...
 * ExtendedStacktrace ext(trace);
 * ext.lookupSymbols();
 * // Can now print full stack trace, inluding symbols
 * for (size_t i = 0; i < ext.size(); ++i) {
 *     const Frame& f = getFrame(i);
 *     printf("#%zu: 0x%x in %s\n", i++, f.getAddress(), f.getMethodName());
 * }
 * @endcode
 * This class is a superset of Stacktrace, which means that it contains all
 * information of the original Stacktrace. In addition, it may contain debug symbols.
 *
 * Also, be aware that certain methods of this class are @em not async-safe,
 * so using them inside signals handlers might lead to undefined behavior.
 */
class ExtendedStacktrace
{
public:
	/** @brief  maximum number of levels in stack trace */
	static const size_t MAX_FRAMES = Stacktrace::MAX_FRAMES;

	/** @brief  convenience alias */
	typedef ExtendedStackframe Frame;

public:
	/**
	 * @brief  Create a new ExtendedStacktrace instance from an existing Stacktrace.
	 */
	explicit ExtendedStacktrace(const Stacktrace& trace)
		: mNumFrames(trace.size())
		, mReason(trace.getReason())
		, mCode(trace.getCode())
		, mCurrentAddress(trace.getCurrentAddress())
		, mFaultAddress(trace.getFaultAddress())
		, mHaveSymbols(false)
	{
		for (size_t i = 0; i < mNumFrames; ++i)
			mFrames[i].address = trace.getFrame(i).getAddress();
	}

	/**
	 * @brief  Return number of frames in this stack trace.
	 * @return number of frames
	 */
	size_t size() const
	{ return mNumFrames; }

	// Compatibility function; do not use in new code.
	size_t getNumFrames() const
	{ return size(); }

	/**
	 * @brief  Return frame with specified index.
	 *
	 * @param  n  index of frame to retrieve
	 * @return the n-th frame
	 */
	const Frame& getFrame(size_t n) const
	{ return mFrames[n]; }

	/**
	 * @brief  Return number of signal by which this stack trace was created.
	 *
	 * If the stack trace was not created as result of a signal caught,
	 * the return value is 0.
	 *
	 * @return signal number, or 0 if created manually
	 */
	int getReason() const
	{ return mReason; }

	/**
	 * @brief  Return signal-depending code.
	 *
	 * See sigaction(2) for details about this code.
	 *
	 * @return code, as described in sigaction(2) for @a si_code
	 */
	int getCode() const
	{ return mCode; }

	/**
	 * @brief  Return address of CPU instruction pointer during signal reception.
	 *
	 * When the stack trace did not originate from a signal, the returned address is 0.
	 * Otherwise, if a stack trace is contained in this object, this address
	 * is the same as getFrame(0).getAddress().
	 * It is only really useful when handling a synchronous signal (like eg.
	 * SIGSEGV), because then this address will determine the exact instruction
	 * that caused the fault.
	 *
	 * Please note the difference between this address (the address of the
	 * offending instruction) with the address returned by getFaultAddress(),
	 * which is the memory location that this instruction tried to access.
	 *
	 * @return  address, or 0 if not defined
	 */
	unsigned long getCurrentAddress() const
	{ return mCurrentAddress; }

	/**
	 * @brief  Return memory location which caused fault.
	 *
	 * See sigaction(2) for details about this value.
	 * It is only meaningful for SIGSEGV, SIGFPE, SIGILL, and SIGBUS.
	 * For other signals, the value is undefined.
	 *
	 * @return  address, as described in sigaction(2) for @a si_addr
	 */
	unsigned long getFaultAddress() const
	{ return mFaultAddress; }

	/**
	 * @brief  Return whether debug symbols are available.
	 *
	 * This method returns true after lookupSymbols() has been called. However,
	 * it only indicates that the corresponding fields of each Stackframe
	 * are not NULL; it does not necessarily mean that they have any
	 * meaningful values.
	 *
	 * @return true if debug symbols are available
	 */
	bool hasSymbols() const
	{ return mHaveSymbols; }

	// Compatibility method; do not use.
	bool isLookupSymbols() const
	{ return hasSymbols(); }

	// CAREFUL: This method is not async-safe! Use at your own risk!
	void lookupSymbols();

	// CAREFUL: This method is not async-safe! Use at your own risk!
	static void getSymbols(unsigned long addr, std::string* file, std::string* method, unsigned* line);

private:
	Frame mFrames[MAX_FRAMES];
	size_t mNumFrames;
	int mReason;
	int mCode;
	unsigned long mCurrentAddress;
	unsigned long mFaultAddress;
	bool mHaveSymbols;
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_EXTENDED_STACKTRACE_H
