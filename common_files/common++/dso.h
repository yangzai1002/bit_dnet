/**
 * @file
 * @brief  Interface to class Dso.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_DSO_H
#define CNGICUVC_COMMON_DSO_H


#include <common++/mutex.h>

//#include <logger/logger.h>
#include <string>


namespace cngicuvc
{
namespace common
{


/**
 * @brief   Dynamic shared object loader.
 *
 * DSO is short for <em>Dynamic Shared Object</em> and denotes an executable
 * file that can be accessed by other executable files for retrieval
 * of its symbols. It is often also referred to as "shared library".
 *
 * An instance of class Dso has to be active as long as the symbols
 * from that DSO are needed. The destructor of class Dso closes the
 * DSO, invalidating all symbols that have been read from the DSO.
 *
 * This class was conceived because calling the POSIX function @c dlsym()
 * requires subsequent invocation of @c dlerror() to reliably recognize
 * all error conditions (on error, @c dlsym() returns NULL, which however
 * may also be a valid symbol value). When performing the sequence
 * @c dlsym()/dlerror(), there is however a race condition when another
 * thread does these actions at the same time.
 *
 * This class makes symbol loading from DSOs thread-safe, but only
 * if @em all @c dlopen()/dlsym()/dlerror() calls are replaced with using
 * this class.
 *
 * Accessing one Dso object from several threads is not thread-safe
 * by itself. Use an own Mutex to protect against concurrent accesses.
 *
 * Example usage:
 * @code
 * static Dso* g_dso;
 * // ...
 * int load_dso()
 * {
 *   g_dso = new Dso;
 *   int ret = g_dso->open("libfoo.so");
 *   if (ret < 0) {
 *     std::cerr << "Failed to open DSO: " << g_dso->getError();
 *     return -1;
 *   }
 *   // Reset any old error message, so can recognize if a new error occurs.
 *   // This is not necessary when loading the first symbol after open();
 *   // it is shown here for clarity.
 *   g_dso->resetError();
 *   void* foo = g_dso->getSymbol("foo");
 *   // After fetching a symbol, must check for errors from this operation.
 *   const std::string& error = g_dso->getError();
 *   if (!error.empty()) {
 *     std::cerr << "Failed to read symbol: " << g_dso->getError();
 *     return -1;
 *   } else {
 *     // Cast 'foo' to correct type of this symbol.
 *     // Since C++ does not allow casting of void* to a function pointer,
 *     // can only do this by using a union, e.g.:
 *     // Could also use Dso::getTypedSymbol() instead.
 *     typedef int (*foo_function)(int, const char*);
 *     union {
 *       void* sym;
 *       foo_function* func;
 *     } un;
 *     un.sym = foo;
 *     foo_function foo_ptr = un.func;
 *     return 0;
 *   }
 * }
 * @endcode
 */
class Dso
{
public:
	/**
	 * @brief   Construct a new DSO loader.
	 */
	Dso();

	/**
	 * @brief   Destruct object.
	 *
	 * Upon destruction, close() is called.
	 */
	~Dso();

	/**
	 * @brief   Open the specified DSO.
	 * @param   filename  filename of DSO
	 * @retval  0  on success
	 * @retval  <0  on error
	 */
	int open(const char *filename);

	/**
	 * @brief   Close the previously opened DSO.
	 *
	 * Closing the DSO implies losing all references to it.
	 * That means that any function or data pointers that have been
	 * fetched from the DSO via getSymbol() become invalid.
	 *
	 * From this follows that the DSO needs to be open for the
	 * lifetime of the application that uses symbols from it.
	 */
	void close();

	/**
	 * @brief   Return whether the DSO is valid.
	 *
	 * The DSO is valid if and only if it has been opened successfully
	 * with open().
	 *
	 * @retval  true  if DSO is valid
	 * @retval  false  otherwise
	 */
	bool isValid() const;

	/**
	 * @brief   Fetch symbol with specified name from DSO.
	 *
	 * Since NULL can be a valid symbol value in a given DSO, it
	 * cannot be used as error return value.
	 * Therefore, you should call getError() afterwards to determine
	 * whether the symbol has indeed been found in the DSO before using it.@n
	 * However, please note that getError() does not necessarily
	 * return an error for the last call of getSymbol() - to make sure
	 * one specific call to getSymbol() succeeded, use the following
	 * sequence:
	 * @code
	 * dso.resetError();
	 * void *sym = dso.getSymbol("foo");
	 * const char *error = dso.getError();
	 * if (error != NULL)
	 *     printf("Failed to load symbol 'foo'.\n");
	 * @endcode
	 *
	 * @param   symbol  name of the symbol
	 * @return  symbol value, or 0 if not found in DSO
	 */
	void *getSymbol(const char *symbol);

	/**
	 * @brief   Fetch typed symbol with specified name from DSO.
	 *
	 * This template member function works just like getSymbol(),
	 * except that it returns a pointer to the type specified
	 * as a template argument. The type is created by performing
	 * a union-cast from the original void* to the specified
	 * type T.
	 *
	 * @param  symbol  name of the symbol
	 * @return symbol value, or 0 if not found in DSO
	 */
	template <typename T>
	T getTypedSymbol(const char *symbol);

	/**
	 * @brief   Return last error that may have occurred.
	 *
	 * @return  error string from system's low-level library
	 */
	std::string getError() const;

	/**
	 * @brief   Reset any errors from previous calls of getSymbol().
	 */
	void resetError();

private:
	//Logger_t *mLog;                 ///< logger for use by class Dso
	void *mHandle;                  ///< internal handle of DSO
	bool mValid;                    ///< flag whether a DSO has been opened successfully
	std::string mLastError;         ///< error message of last symbol lookup

	static common::Mutex mMutex;    ///< mutex for making usage of dlsym()/dlerror() thread-safe
};


}  // namespace common
}  // namespace cngicuvc


#ifndef USE_EXPORT_TEMPLATES
#include "dso.tcc"
#endif


#endif  // CNGICUVC_COMMON_DSO_H
