/**
 * @file
 * @brief  Helper functions for string handling.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef XSTRING_H
#define XSTRING_H


#include <stdbool.h>
#include <stdarg.h>
#include <sys/types.h>


#if defined(__cplusplus)
extern "C" {
#endif

#ifdef _MSC_VER
#ifndef snprintf
#define snprintf _snprintf
#endif
#ifndef vsnprintf
#define vsnprintf   _vsnprintf
#endif
#ifndef ssize_t
#include <BaseTsd.h>
typedef SSIZE_T ssize_t;
#endif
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

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief   A "better" snprintf().
 *
 * With this function, it becomes easy to successively build a string
 * from primitives. It works similar to snprintf(), but also expects
 * the start offset to be passed to it.
 *
 * The return value of this function is the number of characters that
 * would have been written to a target buffer of unlimited size.
 * Thus, any truncation of the written string can be detected by
 * checking whether the return value plus @a offset is higher or
 * same as @a size. In other words, non-truncation can be assumed
 * if the return value plus @a offset is lower than @a size. (Since
 * the written string is always zero-terminated, only @a size-1
 * characters are available for the resulting string in @a buf).
 *
 * Example usage:
 * @code
 *   char buf[1024];
 *   size_t len = 0;
 *   len += xsnprintf(buf, 1024, len, "foo ");
 *   ...
 *   len += xsnprintf(buf, 1024, len, "bar ");
 *   if (len >= 1024)
 *     printf("Buffer too small!\n");
 * @endcode
 *
 * @param   buf  the buffer to write into
 * @param   size  the size of the buffer
 * @param   offset  offset into @a buf
 * @param   format  printf-like format string
 * @return  number of characters written (never <0)
 */
size_t xsnprintf(char *buf, size_t size, size_t offset, const char *format, ...) PRINTF_FORMAT(4,5);

/**
 * @brief   A "better" vsnprintf().
 *
 * @param   str  the buffer to write into
 * @param   size  the size of the buffer
 * @param   offset  offset into @a str
 * @param   format  printf-like format string
 * @param   args  printf-arguments
 * @return  number of characters written (never <0)
 * @see xsnprintf()
 */
size_t xvsnprintf(char *str, size_t size, size_t offset, const char *format, va_list args);

/**
 * @brief   Remove whitespace from start and end of specified string and return ptr to
 *          first non-whitespace char of string.
 *
 * The passed string @a line is modified in the process.
 *
 * @param   line  the text line to process
 * @return  pointer to trimmed string
 */
char *xstring_trimString(char *line);

/**
 * @brief   Parse unsigned decimal int in specified text line.
 * @param   textline  the text line to process
 * @param   value  pointer to return value
 * @return  0 on success, or -1 if not a valid unsigned int
 */
int xstring_parseUnsignedDecimal(const char *textline, unsigned int *value);

/**
 * @brief   Parse (possibly signed) decimal int in specified text line.
 * @param   textline  the text line to process
 * @param   value  pointer to return value
 * @return  0 on success, or -1 if not a valid unsigned int
 */
int xstring_parseSignedDecimal(const char *textline, long *value);

/**
 * @brief   Parse unsigned int in specified text line. May have prefix '0' (for octal) or '0x' (for hex).
 * @param   textline  the text line to process
 * @param   value  pointer to return value
 * @return  0 on success, or -1 if not a valid unsigned int
 */
int xstring_parseUnsignedNumber(const char *textline, unsigned long *value);

/**
 * @brief   Check if 'len' bytes at 'text' can be parsed as an int.
 * @param   text  the text line to process
 * @param   len  number of chars to consider (or <0 for "use strlen()")
 * @return  true if the first @a len chars in @a text form a valid int
 */
bool xstring_isValidInt(const char *text, int len);

/**
 * @brief   Check if 'len' bytes at 'text' can be parsed as a float.
 * @param   text  the text line to process
 * @param   len  number of chars to consider
 * @return  true if the first @a len chars in @a text form a valid float
 */
bool xstring_isValidFloat(const char *text, int len);

/**
 * @brief   Check if @a len characters at @a text can be parsed as a double.
 *
 * The string in @a text must only contain significant characters; no other
 * characters are permitted, including whitespace.
 * @a len may be -1 to consider strlen(text) chars from @a text.
 *
 * NOTE: Currently, values other than -1 for @a len are not supported.
 *
 * @param   text  the text line to process
 * @param   len  number of chars to consider in @a text
 * @return  true if the first @a len chars in @a text form a valid double
 */
bool xstring_isValidDouble(const char *text, ssize_t len);

/**
 * @brief   Parse and interpret a string as a boolean value.
 *
 * The functions tries to accept as many reasonable ways as possible
 * a user might enter a boolean value.
 *
 * The string may begin with an arbitrary amount of whitespace (as
 * recognized by isspace()), followed by a string representation of @c true
 * or @c false. This string can take one of these forms:
 * "1", "true", "yes", "enabled", "enable" for @c true,
 * and "0", "false", "no", "disabled", "disable" for @c false.
 * All texts are treated case-insensitive.
 *
 * If @a endptr is not 0, the address of the first character that has not
 * been used in the conversion process is stored into @c *endptr.
 *
 * If no valid tokens have been found at all, then the original value
 * of @a text is stored into @c *endptr (and @c false is returned).
 * Additionally, if @c *text is not '\\0' but @c **endptr is '\\0'
 * on return, then the entire string @a text is valid.
 *
 * The error handling of this function is supposed to match that of
 * the standard library's @c strtol() and @c strtod() as closely
 * as possible. However, since no overflow can happen with bool values,
 * @c errno is never touched.
 *
 * @param   text  string to parse
 * @param[out]  endptr  pointer to end of successful parsing
 * @return  the converted value, or @c false on error
 */
bool xstring_strtobool(const char *text, char **endptr);

/**
 * @brief   strsep() compatible string tokenizer that also returns the delimiter that was found.
 * @param   stringp  pointer to string (parser state)
 * @param   delims  string token delimiter characters
 * @param   found  pointer to return value (exact delimiter found on this pass)
 * @return  pointer to current (null-terminated) token
 */
char *xstring_tok(char **stringp, const char *delims, char *found);

/**
 * @brief   Convert @a text into a text string that does not contain certain characters.
 * @param   text  source text
 * @param   escaped  buffer for escaped text
 * @param   maxlen  size of @a escaped
 * @return  0 on success, or <0 on error
 */
int xstring_escape(const char *text, char *escaped, size_t maxlen);

/**
 * @brief   Convert a previously escaped text string to the original text.
 * @param   escaped  escaped text
 * @param   text  buffer for resulting original text
 * @param   maxlen  size of @a text
 * @return  0 on success, or <0 on error
 */
int xstring_unescape(const char *escaped, char *text, size_t maxlen);


#if defined(__cplusplus)
}
#endif


#endif  // XSTRING_H
