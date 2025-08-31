/**
 * @file
 * @brief  Helper functions for string handling.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common/xstring.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdarg.h>
#include <string.h>
#include <ctype.h>
#include <limits.h>
#include <errno.h>
#include <assert.h>
#include <math.h>       // for HUGE_VAL

#ifdef _MSC_VER
#ifndef strdup
#define strdup _strdup
#endif
#ifndef strncasecmp
#define strncasecmp _strnicmp
#endif
#endif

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
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

size_t xvsnprintf(char *str, size_t size, size_t offset, const char *format, va_list args)
{
	if (offset >= size) {
		// Avoid overflow of 'str', but still call vsnprintf(),
		// in order to obtain its would-have-written count.
		size = 0;
	} else {
		str += offset;
		size -= offset;
	}

	int ret = vsnprintf(str, size, format, args);

	// Since this function's typical usage consists of chaining several calls
	// together (see xstring.h), I don't want the return value ever to be
	// negative, because the caller relies on it being strictly monotone.
	// The man page doesn't specify it, but I cannot think of any reason
	// vsnprintf() should return -1.
	assert(ret >= 0);
	if (ret < 0)
		ret = 0;

	return (size_t)ret;
}

size_t xsnprintf(char *str, size_t size, size_t offset, const char *format, ...)
{
	va_list args;
	va_start(args, format);
	size_t ret = xvsnprintf(str, size, offset, format, args);
	va_end(args);
	return ret;
}

char *xstring_trimString(char *line)
{
	while (isspace(line[0]))
		line += 1;

	size_t len = strlen(line);

	while (len > 0) {
		len -= 1;
		if (isspace(line[len]))
			line[len] = '\0';
		else
			break;
	}

	return line;
}


int xstring_parseUnsignedDecimal(const char *textline, unsigned int *value)
{
	char *line, *tline, *endp;
	int ret = 0;

	line = strdup(textline);
	tline = xstring_trimString(line);
	if (*tline == '-') {
		// strtoul() allows negative, we don't
		free(line);
		return -1;
	}
	unsigned long val = strtoul(tline, &endp, 10);
	if ((val == ULONG_MAX) && (errno == ERANGE)) {
		// overflow
		ret = -1;
	} else {
		if ((*tline == '\0') || (*endp != '\0')) {
			// either null input string, or non-digit chars remaining
			ret = -1;
		}
	}
	if (value)
		*value = (unsigned int)val;
	free(line);

	return ret;
}

int xstring_parseSignedDecimal(const char *textline, long *value)
{
	char *line = strdup(textline);
	char *tline = xstring_trimString(line);
	char *endp;
	long val = strtol(tline, &endp, 10);
	int ret = 0;
	if ((val == LONG_MIN || val == LONG_MAX) && (errno == ERANGE)) {
		// overflow
		ret = -1;
	} else {
		if ((*tline == '\0') || (*endp != '\0')) {
			// either null input string, or non-digit chars remaining
			ret = -1;
		}
	}
	if (value)
		*value = val;
	free(line);

	return ret;
}

int xstring_parseUnsignedNumber(const char *textline, unsigned long *value)
{
	char *line, *tline, *endp;
	unsigned long val;
	int ret = 0;

	line = strdup(textline);
	tline = xstring_trimString(line);
	if (*tline == '-') {
		// strtoul() allows negative, we don't
		free(line);
		return -1;
	}
	val = strtoul(tline, &endp, 0);
	if ((val == ULONG_MAX) && (errno == ERANGE)) {
		// overflow
		ret = -1;
	} else {
		if ((*tline == '\0') || (*endp != '\0')) {
			// either null input string, or non-digit chars remaining
			ret = -1;
		}
	}
	if (value)
		*value = (unsigned int)val;
	free(line);

	return ret;
}


bool xstring_isValidInt(const char *text, int len)
{
	if (len == 0)
		return false;
	unsigned real_len = (unsigned)len;
	if (len == -1)
		real_len = (unsigned)strlen(text);

	size_t i; for (i = 0; i < real_len; i++) {
		if (text[i] == '\0') {
			// reached end of string
			if (i == 0)             // no digits found; is not valid
				return false;
			return true;            // have at least 1 digit; is valid
		}
		// Allow minus sign as first character only.
		if ((i == 0) && (text[i] == '-')) {
			continue;
		} else if (!isdigit(text[i])) {
			//log_dbg(.., 1, "invalid int in '%s'\n", text);
			return false;
		}
	}
	return true;
}


bool xstring_isValidFloat(const char *text, int len)
{
	// NOTE: 'len' is currently ignored, but -1 indicates 'use all until \0'
	(void)len;
	char *end;
	double val;

	val = strtod(text, &end);
	if ((val == 0.0) && (text == end)) {
		// no conversion has taken place; probably erroneous string
		return false;
	}
	if (((val == HUGE_VAL) || (val == 0.0)) && (errno == ERANGE)) {
		// overflow
		return false;
	}
	return true;

#if 0
	int i;
	bool content = false;
	char c;

	for (i=0; i<len; i++) {
		c = text[i];
		if (c == '\0') {
			if (i == 0)
				return false;
			return true;
		}
		// FIXME: only one '.' is allowed, and no ' ' inbetween
		if (!isdigit(c) && (c != '.') && (c != ' ')) {
			if (!content && (c == '-')) {
				content = true;
				continue;
			}
			//log_dbg(.., 1, "invalid float in '%s'\n", text);
			return false;
		}
	}
	return true;
#endif
}

bool xstring_isValidDouble(const char *text, ssize_t maxlen)
{
	if (maxlen == 0)
		return false;
	// -1 for 'len' means "use all until \0"
	if (maxlen < 0)
		maxlen = (ssize_t)strlen(text);
	size_t len = (size_t)maxlen;

	// Skip any leading whitespace.
	size_t idx = 0;
	while (idx < len && isspace(text[idx]))
		idx += 1;
	text += idx;

	// Find out where trailing whitespace begins.
	// This loop always terminates, because I've handled all-whitespace strings above.
	idx = len - idx;
	while (isspace(text[idx-1]))
		idx -= 1;
	const char* realEnd = text + idx;

	char *end;
	errno = 0;
	double val = strtod(text, &end);
	if (end == text) {
		// no conversion has taken place; probably erroneous string
		return false;
	}
	if (end < realEnd) {
		// Not all chars could be converted; probably garbage at the end.
		return false;
	}
	if (((val == HUGE_VAL) || (val == 0.0)) && (errno == ERANGE)) {
		// overflow/underflow
		return false;
	}
	return true;
}


// Helper function for xstring_strtobool().
// Compare specified two strings and return pointer to first non-matching char
// after conversion.
static bool mystrcmp(const char *s1, const char *s2, char **endptr)
{
	const size_t s2len = strlen(s2);

	if (strncasecmp(s1, s2, s2len) == 0) {
		// s1 starts with s2
//		// Now, if s1 has further chars, is the next char a whitespace?
//		// --> NO! strtoX() has to accept valid tokens, regardless of
//		//     what characters are following!
//		if (!((strlen(s1) > s2len) && !isspace(s1[s2len]))) {
//		if ((strlen(s1) == s2len) || isspace(s1[s2len])) {
//			if (endptr)
//				*endptr = (char*)s1 + s2len;
//			return true;
//		}
		if (endptr)
			*endptr = (char*)s1 + s2len;
		return true;
	}

	// If no match, then return pointer to start of string.
	// Rationale: Even strings like "enable" have to be treated +as one token+,
	// which is either matched (see above) or not (below).
	if (endptr)
		*endptr = (char*)s1;
	return false;
}

bool xstring_strtobool(const char *text, char **endptr)
{
	const size_t len = strlen(text);

	size_t idx = 0;
	while ((idx < len) && (isspace(text[idx])))
		idx += 1;

	bool result = false;
	// Check for "1" and "0" first, being the fast path.
	if (mystrcmp(&text[idx], "1", endptr)) {
		result = true;
	} else if (mystrcmp(&text[idx], "0", endptr)) {
		result = false;

	} else if (mystrcmp(&text[idx], "true", endptr)) {
		result = true;
	} else if (mystrcmp(&text[idx], "yes", endptr)) {
		result = true;
	// Note: must check for "enabled" before "enable", to enable greedyness.
	} else if (mystrcmp(&text[idx], "enabled", endptr)) {
		result = true;
	} else if (mystrcmp(&text[idx], "enable", endptr)) {
		result = true;

	} else if (mystrcmp(&text[idx], "false", endptr)) {
		result = false;
	} else if (mystrcmp(&text[idx], "no", endptr)) {
		result = false;
	// Note: must check for "disabled" before "disable", to enable greedyness.
	} else if (mystrcmp(&text[idx], "disabled", endptr)) {
		result = false;
	} else if (mystrcmp(&text[idx], "disable", endptr)) {
		result = false;
	} else {
		// If no match at all, zero (false) is returned
		// and the value of text is stored in the location
		// referenced by endptr.
		if (endptr)
			*endptr = (char*)text;
	}
	return result;
}


char *xstring_tok(char **stringp, const char *delims, char *found)
{
	char *begin, *end;

	begin = *stringp;
	if (begin == NULL)
		return NULL;

	if (delims[0] == '\0' || delims[1] == '\0') {
		// Special-casing the most common case of just one delimiter (which may be NUL).
		char ch = delims[0];
		if (ch == '\0') {
			end = NULL;
		} else {
			if (*begin == ch)
				end = begin;
			else if (*begin == '\0')
				end = NULL;
			else
				end = strchr(begin + 1, ch);
		}
	} else {
		// General case; one of several delimiters.
		end = strpbrk(begin, delims);
	}

	if (end) {
		// Terminate the token and set state pointer past terminating \0.
		// Also remember the delimiter we have found.
		if (found)
			*found = *end;
		*end++ = '\0';
		*stringp = end;
	} else {
		// No more delimiters found, which means that this is the last token.
		*stringp = NULL;
	}

	return begin;
}


int xstring_escape(const char *text, char *escaped, size_t maxlen)
{
	const size_t BUFSIZE = 4;
	char c, tmpesc[BUFSIZE];

	tmpesc[0] = '%';
	size_t srclen = strlen(text);
	size_t dstlen = srclen;
	size_t i = 0;
	size_t j = 0;
	while (i < srclen) {
		if (dstlen >= maxlen)
			return -1;
		c = text[i];
		switch (c) {
			// Escape ASCII codes 0x20 (' ') and 0x25 ('%').
			case ' ':  // key-value pairs are separated by spaces
			case '%':  // This is used as escape sequence start.
			// '=' also is dangerous to use in our network protocol,
			// because it is used for key=value pairs; it is not escaped,
			// however, since only the very first '=' in a key=value block
			// is relevant, and '=' may well appear as part of a base64
			// encoded string.

			// Also escape all ASCII control codes [0x01 .. 0x1f].
			case 0x01: case 0x02: case 0x03: case 0x04: case 0x05: case 0x06:
			case 0x07: case 0x08: case 0x09: case 0x0a: case 0x0b: case 0x0c:
			case 0x0d: case 0x0e: case 0x0f: case 0x10: case 0x11: case 0x12:
			case 0x13: case 0x14: case 0x15: case 0x16: case 0x17: case 0x18:
			case 0x19: case 0x1a: case 0x1b: case 0x1c: case 0x1d: case 0x1e:
			case 0x1f:
				snprintf(tmpesc+1, BUFSIZE-1, "%02x", c);
				memcpy(&escaped[j], &tmpesc, 3);
				j += 2;         // skip this escape sequence in dest
				dstlen += 2;    // destination's length just increased by 2
				break;
			default:
				escaped[j] = c;
				break;
		}
		i += 1;                 // next char
		j += 1;
	}
	escaped[dstlen] = '\0';

	return 0;
}


int xstring_unescape(const char *escaped, char *text, size_t maxlen)
{
	if (maxlen == 0)
		return -1;

	char tmpesc[3];
	tmpesc[2] = '\0';
	size_t srclen = strlen(escaped);
	size_t dstlen = srclen;
	size_t i = 0;
	size_t j = 0;
	while (i < srclen) {
		if (j >= maxlen-1)
			return -1;
		char c = escaped[i++];
		if (c == '%') {
			tmpesc[0] = escaped[i];
			tmpesc[1] = escaped[i+1];
			unsigned long val = strtoul(tmpesc, NULL, 16);
			c = (char)val;
			i += 2;                 // skip this escape sequence on input
			dstlen -= 2;            // length just decreased by 2
		}
		text[j++] = c;
	}
	text[dstlen] = '\0';

	return 0;
}
