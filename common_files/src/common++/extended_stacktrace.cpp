/**
 * @file
 * @brief  Implementation of class ExtendedStacktrace.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common++/extended_stacktrace.h>
#include <common++/rwassert.h>

#include <common/util.h>

#include <string>
#include <cstring>
#include <cstdlib>
#include <cstdio>


namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

// Try to lookup specified address via 'addr2line'.
// TODO: avoid all async-unsafe functions! --> must avoid popen/fork/exec
// TODO: should not use std::string (or require pre-allocated std::string?)
static int getAddrDetails1(const char* appFileName, unsigned long addr, std::string* file, std::string* method, unsigned* lineNumber)
{
	const size_t BUFSIZE = 1024;
	char buf[BUFSIZE];

	snprintf(buf, BUFSIZE, "LANG=C addr2line -e %s -s -f -C 0x%lx 2>/dev/null", appFileName, addr);
	FILE* fin = popen(buf, "r");
	if (fin == 0) {
		rwassert(!"Unexpected failure while starting addr2line");
		*file = "??";
		*method = "??";
		*lineNumber = 0;
		return -1;
	}

	// addr2line outputs two lines:
	//   line 1: function name
	//   line 2: file name and line number, separated by a colon
	// Both lines may be something like '??' when no(t enough) symbols have been found.
	int line = 0;
	int ret = 0;
	while (fgets(buf, static_cast<int>(BUFSIZE), fin) != 0) {
		char *end = strrchr(buf, '\n');
		if (end)
			*end = '\0';
		switch (line++) {
		case 0:
			*method = buf;
			if (strcmp(buf, "??") == 0)
				ret = -1;
			break;
		case 1:
			*lineNumber = 0;
			if ((end = strchr(buf, ':')) != 0) {
				// This may create a zero, if addr2line gives '??:0'.
				*lineNumber = atoi(end+1);
				*end = '\0';
			}
			*file = buf;
			break;
		default:
			break;
		}
	}
	pclose(fin);

	if (line < 2) {
		// Apparently, addr2line did not write the expected two lines into the pipe.
		*file = "??";
		*lineNumber = 0;
		if (line < 1)
			*method = "??";
		ret = -1;
	}

	return ret;
}

// Try to find specified address in /proc/self/maps
// If found, the calculate offset into that memory area and return an adjusted address,
// so that the caller may try using getAddrDetails1() again with this adjusted address.
static int getAddrDetails2(unsigned long addr, std::string* file, unsigned long* correctedAddr)
{
	const size_t BUFSIZE = 1024;
	char buf[BUFSIZE];
	int ret = -1;

	FILE *fp = fopen("/proc/self/maps", "r");
	while (!feof(fp)) {
		if (fgets(buf, static_cast<int>(BUFSIZE), fp) == 0) {
			// Either and error during read (unlikely, because this is a pseudo-file supplied
			// by the kernel), or EOF (did not find this address in memory map).
			// For valid addresses, this should not really happen, but the call stack
			// may get corrupted, resulting in all kinds of invalid addresses to be
			// handled here.
			break;
		}
		char *end;
		unsigned long startAddr = strtoul(buf, &end, 16);
		unsigned long endAddr = strtoul(end+1, &end, 16);
		if ((addr >= startAddr) && (addr < endAddr)) {
			buf[strlen(buf)-1] = '\0';
			char *curr = strtok_r(end, " ", &end);
			int num = 0;
			do {
				curr = strtok_r(NULL, " ", &end);
				num += 1;
			} while ((curr != NULL) && (num < 4));
			if (curr != NULL) {
				// TODO: could try to use the 4th column (offset into file) also
				*file = curr;
				*correctedAddr = addr - startAddr;
				ret = 0;
			} else {
				// No association with any file; could be in a BSS segment.
				*file = "[???]";
				fclose(fp);
				return -1;
			}
			break;
		}
	}
	fclose(fp);

	if (ret == -1)
		*file = "???";

	return ret;
}

// Lookup debug symbols (file name, method name and line number) for a single address.
void ExtendedStacktrace::getSymbols(unsigned long addr, std::string* file, std::string* method, unsigned* line)
{
	const char* self = get_self_filename();

	// Sometimes, get_self_filename() returns e.g.
	//   "/home/foo/mosro_head/ofro (deleted)"
	// That would destroy my addr2line command-line, so must catch it.
	if (strstr(self, " (deleted)") != 0) {
		// File seems to have been modified/deleted in the meantime,
		// which means that no symbols can be extracted from it.
		*file = "??";
		*method = "??";
		*line = 0;
		return;
	}

	int ret = getAddrDetails1(self, addr, file, method, line);
	if (ret < 0) {
		// Fall-back to using 'cat /proc/self/maps'.
		// We'll only get a filename here, no method and no line number.
		// The offset of the address into the file will be stored into 'correctedAddress'.
		*method = "??";
		*line = 0;
		unsigned long correctedAddr = 0;
		ret = getAddrDetails2(addr, file, &correctedAddr);
		if (ret == 0) {
			// Could be inside a shared library; check it out.
			// We might still get more details (ie, source filename and line number)
			// by applying addr2line on the shared library directly, using our
			// newly adapted address.
			std::string filename = *file;                   // remember best data we have yet
			ret = getAddrDetails1(file->c_str(), correctedAddr, file, method, line);
			if (ret < 0) {
				// Apparently wasn't a shared library after all?
				// Restore the filename that we had determined before.
				*file = filename;
			} else {
				if (*file == "??") {
					// The address is indeed inside a shared library, but we did not get a valid symbol
					// name from it. So, put the shared library filename we had determined earlier
					// in place of the source filename.
					*file = filename;
				}
			}
		}
	}
}

/*------------------------------------------------------------------------*
 *  class methods                                                         *
 *------------------------------------------------------------------------*/

void ExtendedStacktrace::lookupSymbols()
{
	std::string file;
	std::string method;
	unsigned line;

	// TODO: do this smarter - perform a single invokation of addr2line with all addresses
	// or use glibc's dladdr()
	for (size_t i = 0; i < mNumFrames; ++i) {
		Frame& f = mFrames[i];
		getSymbols(f.address, &file, &method, &line);

		f.file = strdup(file.c_str());
		f.method = strdup(method.c_str());
		f.line = line;
	}
	mHaveSymbols = true;
}


}  // namespace common
}  // namespace cngicuvc
