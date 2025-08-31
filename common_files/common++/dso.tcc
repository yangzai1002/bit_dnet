#ifdef USE_EXPORT_TEMPLATES
/**
 * @file
 * @brief  Implementation of class Dso.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */
 #include <common++/dso.h>
#else
 #define export /*nothing*/
#endif

#include <common++/scoped_lock.h>

#include <dlfcn.h>


namespace cngicuvc
{
namespace common
{


export template<typename T>
T Dso::getTypedSymbol(const char *symbol)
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
	// Get and store any error. This also clears libdl's error condition for this process.
	const char *error = ::dlerror();
	if (error == NULL) {
		// No error happened during dlsym().
		mLastError.clear();
	} else {
		mLastError = error;
	}

	union {
		void *sym;
		T func;
	} foo;
	foo.sym = sym;
	return foo.func;
}


}  // namespace common
}  // namespace cngicuvc
