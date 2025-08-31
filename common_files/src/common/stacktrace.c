/**
 * @file
 * @brief  Implementation of stack trace capturing.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#define _GNU_SOURCE     // needed for strsignal()

#include <common/stacktrace.h>
#include <common/util.h>
#include <common/log.h>
#include <common/vector.h>
#include <common/xstring.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <string.h>
#include <errno.h>
#include <assert.h>
#include <sys/ucontext.h>


#if !defined _LIBC && !defined __BOUNDED_POINTERS__
#  define __bounded     /* nothing */
#  define __unbounded   /* nothing */
#  define __ptrvalue    /* nothing */
#endif


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

#if defined(__i386__) || defined(__x86_64__)
/*
 * This is the stack layout we see with every user stack frame.
 *
 * [x86]                 | [x86_64]
 * push   %ebp           | push   %rbp
 * mov    %esp,%ebp      | mov    %rsp,%rbp
 *
 *          +-----------------+        +-----------------+
 *  %ebp -> | %ebp last frame--------> | %ebp last frame--->...
 *          | return address  |        | return address  |
 *          | [arguments]     |        | [arguments]     |
 *          +-----------------+        +-----------------+
 */
struct layout {
	struct layout *__unbounded next;
	void *__unbounded return_address;
};
#elif defined(__aarch64__)
/*
 * From APCS:
 * mov     r12,r13
 * stmdb   r13!,{r11,r12,r14,r15}
 */
struct layout {
	struct layout *__unbounded r11;         // r11
	struct layout *__unbounded next;        // r12
	void *__unbounded return_address;       // r14
	void *__unbounded r15;                  // r15 (not used)
};
#else
#error "Unknown stack frame layout."
#endif


#if 0
#if defined(__i386__) || defined(__x86_64__)
/*
 * This struct is taken from linux/arch/i386/kernel/signal.c and is valid
 * for Linux 2.4.x (tested with 2.4.3 and 2.4.20). It defines the stack frame
 * in a signal handler.
 * Apparently, it's still valid on Linux 2.6 (tested with 2.6.15).
 */
struct sigframe {
	char *pretcode;
	int sig;
	struct sigcontext sc;           // defined in include/asm/sigcontext.h
	struct _fpstate fpstate;
	unsigned long extramask[1];
	char retcode[8];
};
#elif defined(__arm__)
/*
 * Taken from linux-2.6.19.7/arch/arm/kernel/signal.c
 */
struct sigframe {
	struct ucontext uc;             // defined in include/asm/ucontext.h
	unsigned long retcode[2];
};
//#ifdef CONFIG_IWMMXT
// ixmmxt-specific content is available through (iwmmxt_sigframe*)uc.uc_regspace[]
//#define IWMMXT_MAGIC            0x12ef842a
//#define IWMMXT_STORAGE_SIZE     (IWMMXT_SIZE + 8)
//struct iwmmxt_sigframe {
//	unsigned long   magic;
//	unsigned long   size;
//	struct iwmmxt_struct storage;
//} __attribute__((__aligned__(8)));
//#endif
#else
#error "Unknown signal frame layout."
#endif
#endif


/*
 * Initial capacity of vector with stack frames in a stack trace.
 */
static const int DEFAULT_NUMFRAMES = 16;

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*
 * User-provided signal handler.
 */
static signal_handler_t mSignalHandler;

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/*
 * For the specified address, invoke 'addr2line' (from binutils) to lookup function name
 * as well as file name and line number.
 */
static int get_addr_details1(const char *appfilename, unsigned long addr, char *function, size_t fulen, char *filename, size_t filen, int *linenumber)
{
	const size_t BUFSIZE = 1024;
	char buf[BUFSIZE];

	snprintf(buf, BUFSIZE, "LANG=C addr2line -e %s -s -f -C 0x%lx 2>/dev/null", appfilename, addr);
	FILE *fpin;
	if ((fpin = popen(buf, "r")) == NULL) {
		// Doesn't seem to happen, even if command not found.
		assert(!"Unexpected failure while starting addr2line");
		snprintf(function, fulen, "??");
		snprintf(filename, filen, "??");
		*linenumber = 0;
		return -1;
	}

	// addr2line outputs two lines:
	//   line 1: function name
	//   line 2: file name and line number, separated by a colon
	// Both lines may be something like '??' when no(t enough) symbols have been found.
	int line = 0;
	int ret = 0;
	while (fgets(buf, (int)BUFSIZE, fpin) != NULL) {
		char *end = strrchr(buf, '\n');
		if (end)
			*end = '\0';
		switch (line++) {
		case 0:
			snprintf(function, fulen, "%s", buf);
			if (strcmp(buf, "??") == 0)
				ret = -1;
			break;
		case 1:
			*linenumber = 0;
			if ((end = strchr(buf, ':'))  != NULL) {
				// This may create a zero, if addr2line gives '??:0'.
				*linenumber = atoi(end+1);
				*end = '\0';
			}
			snprintf(filename, filen, "%s", buf);
			break;
		default:
			break;
		}
	}
	pclose(fpin);

	if (line < 2) {
		// Apparently, addr2line did not write the expected two lines into the pipe.
		snprintf(filename, filen, "??");
		*linenumber = 0;
		if (line < 1)
			snprintf(function, fulen, "??");
		return -1;
	}

	return ret;
}

/*
 * For the specified address, lookup the filename whose memory map contains it.
 * Uses /proc/self/maps.
 */
int get_addr_details2(unsigned long addr, char *function, size_t fulen, char *filename, size_t filen, int *linenumber, unsigned long *correctedAddress)
{
	const size_t BUFSIZE = 1024;
	char buf[BUFSIZE];
	int ret = -1;

	FILE *fp = fopen("/proc/self/maps", "r");
	while (!feof(fp)) {
		if (fgets(buf, (int)BUFSIZE, fp) == NULL) {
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
				snprintf(function, fulen, "%s", curr);
				if (correctedAddress != NULL)
					*correctedAddress = addr - startAddr;
				ret = 0;
			} else {
				// No association with any file; could be in a BSS segment.
			}
			break;
		}
	}
	fclose(fp);

	if (ret == -1) {
		snprintf(function, fulen, "???");
	}
	snprintf(filename, filen, "???");
	*linenumber = 0;

	return ret;
}

static void get_addr_details(unsigned long addr, bool adaptAddr, char *funcbuf, size_t fulen, char *filebuf, size_t filen, int *linenr)
{
	const char *self = get_self_filename();
	// Sometimes, get_self_filename() returns e.g.
	//   "/home/foo/mosro_head/ofro (deleted)"
	// That would destroy my addr2line command-line, so must catch it.
	if (strstr(self, " (deleted)") != NULL) {
		// File seems to have been modified/deleted in the meantime,
		// which means that no symbols can be extracted from it.
		snprintf(funcbuf, fulen, "??");
		snprintf(filebuf, filen, "??");
		*linenr = 0;
		return;
	}
	const unsigned long midAddr = (adaptAddr ? addr - 1 : addr);
	int ret = get_addr_details1(self, midAddr, funcbuf, fulen, filebuf, filen, linenr);
	if (ret < 0) {
		// Fall-back to using 'cat /proc/self/maps'.
		// We'll only get a filename here, which will be stored into 'filebuf'.
		// The offset of the address into the file will be stored into 'correctedAddress'.
		unsigned long correctedAddress;
		ret = get_addr_details2(midAddr, funcbuf, fulen, filebuf, filen, linenr, &correctedAddress);
		if (ret == 0) {
			// Could be inside a shared library; check it out.
			// We might still get more details (ie, source filename and line number)
			// by applying addr2line on the shared library directly, using our
			// newly adapted address.
			char *filename = strdup(funcbuf);               // make backup of best data we have yet
			const unsigned long midCorrAddr = (adaptAddr ? correctedAddress - 1 : correctedAddress);
			ret = get_addr_details1(funcbuf, midCorrAddr, funcbuf, fulen, filebuf, filen, linenr);
			if (ret < 0) {
				// Apparently wasn't a shared library after all.
				// Restore the filename that I had determined before.
				strncpy(funcbuf, filename, fulen);      // restore backup data
			} else {
				if (strcmp(filebuf, "??") == 0) {
					// The address is inside a shared library, but we did not get a valid symbol
					// name from it. So, put the shared library filename we had determined earlier
					// in place of the source filename.
					strncpy(filebuf, filename, filen);
				}
			}
			free(filename);
		}
	}
}

static void build_stacktrace(const unsigned long framePtr, unsigned skipFrames, vector_t **framesp)
{
	const size_t BUFSIZE = 256;
	char funcbuf[BUFSIZE];
	char filebuf[BUFSIZE];

	struct layout *fp = (struct layout *)framePtr;
	while (fp->next != NULL) {
#if defined(__x86_64__)
		// Nothing.
#else
		// Currently __x86__ and __arm__
		if (fp->next->next == NULL)
			break;
#endif

		// The caller might want to skip the first few frames (most commonly, only the very first one).
		if (skipFrames == 0) {
			int linenr;
			const unsigned long addr = (unsigned long)fp->return_address;
			if (1 /*lookupSymbols*/) {
				// Since 'addr' is the +return address+ (ie. address of code +after+ the call instruction),
				// I'm subtracting 1 to point into the address of the actual call instruction.
				// addr2line seems clever enough to round correctly to the start of the call instruction.
				// Otherwise, I'd have to guess which call-instruction has been used and subtract its size.
				const bool adaptAddr = true;
				get_addr_details(addr, adaptAddr, funcbuf, BUFSIZE, filebuf, BUFSIZE, &linenr);

				stackframe_t sf;
				sf.mAddress = addr-1;
				sf.mMethodName = strdup(funcbuf);
				sf.mFileName = strdup(filebuf);
				sf.mLineNumber = linenr;
				// This call makes a shallow copy of the second argument, which is exactly
				// what we want, since we've just done deep copies of the strings ourselves.
				// We must be careful to free() all those strings later, though.
				vector_append(framesp, &sf);
			} else {
				// No symbol lookup wanted.
				// Still, provide some text, so clients have an easier time doing some output.
				snprintf(funcbuf, BUFSIZE, "??");
				snprintf(filebuf, BUFSIZE, "??");
				// The important hint that no symbols are available is the line number being 0.
				linenr = 0;
			}
		} else {
			// Skip this frame - it shall not appear in the resulting stack trace.
			skipFrames -= 1;
		}

#if defined(__arm__)
		unsigned long fp2 = (unsigned long)fp->r11;
		fp2 -= sizeof(struct layout)-4;
		fp = (struct layout *)fp2;
#else
		fp = fp->next;
#endif
	}
}


static void free_frames(vector_t **vecp)
{
/*
	// Must walk whole vector and free() all strings (which were strdup()ed).
	vector_t *vec = *vecp;
	int num = vector_size(vec);
	stackframe_t *sf;
	int i;
	for (i=0; i<num; ++i) {
		sf = (stackframe_t *)vector_at(vec, i);
		free(sf->mMethodName);
		free(sf->mFileName);
	}
*/
	vector_free(*vecp);
}


static void dump_trace(const stacktrace_t *trace)
{
	const stackframe_t *frames = trace->mFrames;
	unsigned long num = trace->mNumFrames;

	// Store all addresses in a single line for convenience.
	const size_t MAXMSG = 2048;
	char msg[MAXMSG];
	size_t len = 0;

	log_err("---- BEGIN STACKTRACE\n");
	unsigned long i; for (i = 0; i < num; ++i) {
		const stackframe_t *sf = &frames[i];
		len += xsnprintf(msg, MAXMSG, len, " %lx", sf->mAddress);
		log_err("#%lu  0x%0*lx in %s at %s:%d\n", i, 2*(int)sizeof(void*), sf->mAddress, sf->mMethodName, sf->mFileName, sf->mLineNumber);
	}
	log_err("for decoding use: 'addr2line -e %s -s -f -C%s'\n", get_self_filename(), msg);
	log_err("---- END STACKTRACE\n");
}


static void free_stackframe(void *frame)
{
	stackframe_t *sf = (stackframe_t *)frame;
	free(sf->mMethodName);
	free(sf->mFileName);
}


/*
 * Handle signal by collecting a full stack trace,
 * and calling a user-specified handler with it.
 */
static void sig_handler(int no, siginfo_t *info, void *data)
{
	(void)info;  // currently not used
	stacktrace_t st;
	st.mReason = no;
	vector_t *frames = vector_new(DEFAULT_NUMFRAMES, sizeof(stackframe_t), -1, free_stackframe);

	const size_t BUFSIZE = 256;
	char funcbuf[BUFSIZE];
	char filebuf[BUFSIZE];

	// Access stored Instruction Counter register from signal frame.
#if defined(__x86_64__)
	const struct ucontext *uc = (struct ucontext *)data;
#elif defined(__i386__)
	const struct ucontext *uc = (struct ucontext *)data;
#elif defined(__aarch64__)
	const struct ucontext_t *uc = (struct ucontext_t *)data;

#endif
        const mcontext_t *mc = &uc->uc_mcontext;
	unsigned long addr;
#if defined(__x86_64__)
	addr = (unsigned long)mc->gregs[REG_RIP];
#elif defined(__i386__)
	addr = (unsigned long)mc->gregs[REG_EIP];
#elif defined(__aarch64__)
	//addr = (unsigned long)mc->aarch64_pc;
#else
	#error "No signal frame handling supported for this platform."
#endif
//	st.mCurrentAddress = reinterpret_cast<void*>(addr);

	int linenr;
	const bool withStacktrace = true;
	if (withStacktrace) {
		// Start stack trace with data from signal frame.
//		if (st.mLookupSymbols) {
			// Note: This address, unlike the stack frames' return addresses, needs no adaption,
			// because it already points to the exact instruction causing the fault.
			const bool adaptAddr = false;
			get_addr_details(addr, adaptAddr, funcbuf, BUFSIZE, filebuf, BUFSIZE, &linenr);
//		}

		stackframe_t sf1;
		sf1.mAddress = addr;
		sf1.mMethodName = strdup(funcbuf);
		sf1.mFileName = strdup(filebuf);
		sf1.mLineNumber = linenr;
		// This call makes a shallow copy of the second argument, which is exactly
		// what we want, since we've just done deep copies of the strings ourselves.
		// We must be careful to free() all those strings later, though.
		vector_append(&frames, &sf1);

		// Collect full stack trace.
		unsigned long framePtr;
#if defined(__x86_64__)
		framePtr = (unsigned long)mc->gregs[REG_RBP];
#elif defined(__i386__)
		framePtr = (unsigned long)mc->gregs[REG_EBP];
#elif defined(__aarch64__)
		;//framePtr = (unsigned long)mc->arm_fp;
		// Apparently, I must subtract 3 words (12 bytes) from this to work again?
		// --> this seems to be sizeof(struct layout)-4
		assert(sizeof(void*) == 4);
		framePtr -= 3*sizeof(void*);
#else
		#error "Signal frame capturing not supported on this platform."
#endif

		build_stacktrace(framePtr, 0, &frames);
	}

	//st.mFrames = vector_at(frames, 0);
	st.mNumFrames = (unsigned)vector_size(frames);

	// Call user-specified handler on stack trace (if available, else just dump() and abort()).
	if (mSignalHandler != NULL) {
		mSignalHandler(&st);
		free_frames(&frames);
	} else {
		log_err("==== ATTENTION: Received %s at 0x%0*lx in %s at %s:%d\n", strsignal(no), 2*(int)sizeof(void*), addr, funcbuf, filebuf, linenr);
		dump_trace(&st);
		free_frames(&frames);
		abort();
	}
}


/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

void catch_signal(int signo, signal_handler_t func)
{
	if (mSignalHandler == NULL)
		mSignalHandler = func;

	// Register signal handler wrapper.
	struct sigaction act;
	act.sa_handler = 0;          // old, one-argument signal handler
	act.sa_flags = 0;
	// Make the signal handler take three argument, including siginfo_t (see sigaction(2))
	act.sa_flags |= SA_SIGINFO;
	act.sa_sigaction = sig_handler;  // available since Linux 2.1.86
	// Use sensible default restart behavior.
	if (signo == SIGALRM)
		act.sa_flags |= SA_INTERRUPT;   // force SIGALRM to interrupt
	else
		act.sa_flags |= SA_RESTART;     // auto-restart on any other signal

	struct sigaction old_sigaction;
	sigemptyset(&act.sa_mask);              // block no other signals during signal handler run
	if (sigaction(signo, &act, &old_sigaction) < 0) {
		// Either EFAULT or EINVAL; the former should not happen.
//		const char *signame = strerror(errno);
//		logx(mLogger, LOG_FATAL, "Could not set handler for signal %d: %s.\n", signo, signame);
//		sigprocmask(SIG_SETMASK, &old_sigmask, NULL);
//		pthread_sigmask(SIG_SETMASK, &old_sigmask, NULL);
		return;
	}
}

void stacktrace(void)
{
	stacktrace_t st;
	st.mReason = 0;         // is a user-requested stack trace
	vector_t *frames = vector_new(DEFAULT_NUMFRAMES, sizeof(stackframe_t), -1, free_stackframe);

	const unsigned long framePtr = (unsigned long)__builtin_frame_address(0);
	const unsigned skipFrames = 0;
	build_stacktrace(framePtr, skipFrames, &frames);

	//st.mFrames = vector_at(frames, 0);
	st.mNumFrames = (unsigned)vector_size(frames);

	dump_trace(&st);

	free_frames(&frames);
}

void stacktrace_fast(void)
{
	log_err("---- BEGIN FAST STACKTRACE\n");

	struct layout *fp = (struct layout *)__builtin_frame_address(0);
	int i; for (i = 0; fp->next; fp = fp->next, i++) {
#if defined(__x86_64__)
		// Nothing.
#else
		// Currently __x86__ and __arm__
		if (fp->next->next == NULL)
			break;
#endif
		log_err("#%d  0x%0*lx\n", i, 2*(int)sizeof(void*), (unsigned long)(fp->return_address)-1);
	}

	const size_t MAXMSG = 2048;
	char msg[MAXMSG];
	size_t len = xsnprintf(msg, MAXMSG, 0, "for decoding use: 'addr2line -e %s -s -f -C", get_self_filename());
	fp = (struct layout *)__builtin_frame_address(0);
	for (i = 0; fp->next; fp = fp->next, i++) {
#if defined(__x86_64__)
		// Nothing.
#else
		// Currently __x86__ and __arm__
		if (fp->next->next == NULL)
			break;
#endif
		len += xsnprintf(msg, MAXMSG, len, " 0x%0*lx", 2*(int)sizeof(void*), (unsigned long)(fp->return_address)-1);
	}
	xsnprintf(msg, MAXMSG, len, "'\n");

	log_err("%s", msg);
	log_err("---- END FAST STACKTRACE\n");
}
