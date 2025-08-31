/**
 * @file
 * @brief  Implementation of class Stacktrace.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */
//

#if defined(__x86_64__)
	#define __x86_64__
#elif defined(__i386__)
	#define __x86_64__
#elif defined(__aarch64__)
	#define __arm__
#endif


#include <common++/stacktrace.h>

#if !defined _LIBC && !defined __BOUNDED_POINTERS__
#  define __bounded     /* nothing */
#  define __unbounded   /* nothing */
#  define __ptrvalue    /* nothing */
#endif

namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

#if defined(__i386__) || defined(__x86_64__)
struct layout {
	struct layout *__unbounded next;
	void *__unbounded return_address;
};

#elif defined(__arm__)
struct layout {
	struct layout *__unbounded r11;         // r11
	struct layout *__unbounded next;        // r12
	void *__unbounded return_address;       // r14
	void *__unbounded r15;                  // r15 (not used)
};

#else
#error "Unknown stack frame layout."
#endif

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  static member functions                                               *
 *------------------------------------------------------------------------*/

// This function is static because it needs to be called from within the low-level signal handler.
size_t Stacktrace::buildStacktrace(unsigned long framePtr, size_t skipFrames, Stackframe* frames, size_t currFrame)
{
#if 0
	// Experiment with using gcc's __builtin_return_address() builtin.
	// Unfortunately, its argument must be a literao, so we have to unroll this loop.
	// (Should use Boost.Preprocessor to make it less cumbersome.)
	// More seriously, when building from within SignalHandler, the first entry
	// is always a strange one, e.g.:
	//   00007f923f25f05f in _L_unlock_16 within /lib/x86_64-linux-gnu/libpthread-2.13.so
	size_t i;
	for (i = currFrame; i < MAX_FRAMES; ++i) {
		switch (i) {
		case 0:
			if (!__builtin_frame_address(0))
				goto end;
			frames[i].address = reinterpret_cast<unsigned long>(__builtin_return_address(0)) - 1;
			break;
		case 1:
			if (!__builtin_frame_address(1))
				goto end;
			frames[i].address = reinterpret_cast<unsigned long>(__builtin_return_address(1)) - 1;
			break;
		case 2:
			if (!__builtin_frame_address(2))
				goto end;
			frames[i].address = reinterpret_cast<unsigned long>(__builtin_return_address(2)) - 1;
			break;
		case 3:
			if (!__builtin_frame_address(3))
				goto end;
			frames[i].address = reinterpret_cast<unsigned long>(__builtin_return_address(3)) - 1;
			break;
		case 4:
			if (!__builtin_frame_address(4))
				goto end;
			frames[i].address = reinterpret_cast<unsigned long>(__builtin_return_address(4)) - 1;
			break;
		case 5:
			if (!__builtin_frame_address(5))
				goto end;
			frames[i].address = reinterpret_cast<unsigned long>(__builtin_return_address(5)) - 1;
			break;
		case 6:
			if (!__builtin_frame_address(6))
				goto end;
			frames[i].address = reinterpret_cast<unsigned long>(__builtin_return_address(6)) - 1;
			break;
		}
	}

end:
	return i;
#endif

	layout* fp = reinterpret_cast<layout*>(framePtr);
	while (fp->next != 0) {
#if defined(__x86_64__)
		// Nothing.
#else
		if (fp->next->next == 0)
			break;
#endif
		if (skipFrames == 0) {
			if (currFrame < MAX_FRAMES) {
				const unsigned long addr = reinterpret_cast<unsigned long>(fp->return_address);
				if (addr <= 32) {
					// An address this small can never be valid. There's probably some stack corruption
					// going on, so better stop now before trying to access invalid memory.
					// The number chosen, 32, is quite arbitrary, but has been explicitly seen before.
					break;
				}
				// Since 'addr' is the +return address+ (ie. address of code +after+ the call instruction),
				// I'm subtracting 1 to point into the address of the actual call instruction.
				// At least addr2line is then smart enough to calculate the correct line number.
				Stackframe sf = { addr-1 };
				frames[currFrame++] = sf;
			}
		} else {
			// Skip this frame - it shall not appear in the resulting stack trace.
			skipFrames -= 1;
		}

#if defined(__arm__)
		unsigned long fp2 = reinterpret_cast<unsigned long>(fp->r11);
		fp2 -= sizeof(layout)-4;
		fp = reinterpret_cast<layout*>(fp2);
#else
		fp = fp->next;
#endif 
	}
	return currFrame;
}

/*------------------------------------------------------------------------*
 *  class methods                                                         *
 *------------------------------------------------------------------------*/

Stacktrace::Stacktrace(size_t skipFrames)
	: mNumFrames(0)
	, mReason(0)
	, mCode(0)
	, mCurrentAddress(0)
	, mFaultAddress(0)
{
	unsigned long framePtr = reinterpret_cast<unsigned long>(__builtin_frame_address(0));
	size_t num = buildStacktrace(framePtr, skipFrames, &mFrames[0], 0);
	mNumFrames = num;
}


}  // namespace common
}  // namespace cngicuvc
