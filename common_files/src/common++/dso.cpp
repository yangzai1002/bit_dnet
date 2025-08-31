/**
 * @file
 * @brief  Implementation of class Dso.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

/*
Fixes:
---

Feature:
- allow settings of flags to dlopen(); don't assume RTLD_NOW
*/

#include <common++/dso.h>
#include <common++/mutex.h>
#include <common++/scoped_lock.h>

//#include <logger/logger.h>

#include <dlfcn.h>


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
 *  static class members                                                  *
 *------------------------------------------------------------------------*/

Mutex Dso::mMutex;

/*------------------------------------------------------------------------*
 *  class methods                                                         *
 *------------------------------------------------------------------------*/

Dso::Dso()
	//: mLog(logx_get_logger("common++.Dso"))
	: mHandle(0)
	, mValid(false)
	, mLastError()
{
	//logx(mLog, LOG_INFO, "Object created.\n");
}

Dso::~Dso()
{
	close();
	//logx(mLog, LOG_INFO, "Object destroyed.\n");
}

int Dso::open(const char *filename)
{
	// NOTE: there seems to be a bug in glibc <2.6:
	// "The short version of the bug: lazy symbol resolving in glibc is not
	// threadsafe and can deadlock."
	// The fix for this glibc bug was posted Tue, 18 Sep 2007.
	// see https://bugzilla.redhat.com/show_bug.cgi?id=284171
	//
	// I'm using RTLD_NOW, so should not experience it myself, but
	// that does not help with other libs that do dlopen() themselves.
	// Could use workaround by setting LD_BIND_NOW to 1.

	// Must serialize all calls to this method, because dlerror() by itself is not thread-safe.
	ScopedLock lock(mMutex);

	mHandle = dlopen(filename, RTLD_NOW);
	if (mHandle == NULL) {
		const char *error = dlerror();
		mLastError = error;
		//logx(mLog, LOG_INFO, "Could not open shared object '%s': %s.\n", filename, mLastError.c_str());
		return -1;
	}
	mValid = true;
	mLastError.clear();
	//logx(mLog, LOG_INFO, "DSO '%s' opened.\n", filename);

	return 0;
}

void Dso::close()
{
	if (mValid) {
		::dlclose(mHandle);
		//logx(mLog, LOG_INFO, "DSO closed.\n");
		mValid = false;
		mHandle = NULL;
		mLastError = "";
	}
}

bool Dso::isValid() const
{
	return mValid;
}

void *Dso::getSymbol(const char *symbol)
{
	if (!mValid) {
		mLastError.clear();
		return NULL;
	}

	// Must serialize all calls to this method, because dlerror() is not thread-safe.
	ScopedLock lock(mMutex);

	// Reset any error state.
	(void)::dlerror();
	// Fetch symbol.
	void *sym = ::dlsym(mHandle, symbol);
	// Get and store any error. This also clears dlerror()'s error condition.
	char *error = ::dlerror();
	if (error == NULL) {
		// No error happened during dlsym().
		mLastError.clear();
	} else {
		mLastError = error;
	}

	return sym;
}

std::string Dso::getError() const
{
	return mLastError;
}

void Dso::resetError()
{
	mLastError.clear();
}


}  // namespace common
}  // namespace cngicuvc
