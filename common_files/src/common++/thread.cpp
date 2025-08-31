/**
 * @file
 * @brief  Implementation of class Thread.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

/*
Fixes:
- rename getCurrentName() into getCurrentSystemName()
- rename getCurrentId() into getCurrentSystemId()
- rename setCurrentName() into setCurrentSystemName()
- rename join(unsigned) to timedJoin(unsigned)?
- in join(), can avoid holding mutex while performing boost::thread::join()?

Win32:
- implement Thread::yield() for WIN32

Features:
- return something from onFinish()?
- remove setCurrentName() - it clashes with Thread::getName()
- get rid of shallQuit() altogether? - can do all I need within onFinish()
- add "bool isActive() const"? - ob die run()-Methode angefangen wurde
- add "void waitForActive()"? - warte, bis die run()-Methode angefangen wurde
- add non-static "id_type getId() const;"
- add "bool join(common::TimeValue timeout);"
- add "bool hasBeenStarted() const;"
- support TLS
- if no PR_GET_NAME defined on Linux, fall back to _WIN32 method
- allow setting of clock type to use instead of implicit CLOCK_REALTIME
- add dumpStack() method

Model:
- for a non-started thread, should join() after finish() return immediately
  or block until start() has been called?
  --> yes, return immediately; should be symmetrical to finished thread
- eg. force creation on heap, forbid destruction by users:
  - declare private dtor + add private method:
    private: void destroy() const { delete this; }
    (see More Effective C++ - Item 27)
  - combine with Private in shared_ptr
- can do fiddling with 'this' pointer to switch over to another (proxy) object
  for subclass?
- kann join() im dtor auch von Subklassen verhindern?
- maybe create&run thread_struct immediately in ctor, and let it block
  before executing run()? -> thus, isRunning() would be more fitting
*/

#include <common++/thread.h>
#include <common++/mutex.h>
#include <common++/scoped_lock.h>
#include <common++/wait_condition.h>
#include <common++/rwassert.h>

//#include <logger/logger.h>
#include <common/xtime.h>
#include <common/xsleep.h>
#include <common/xthread.h>

#include <boost/thread/thread.hpp>
#include <boost/thread/xtime.hpp>
#include <boost/shared_ptr.hpp>
#include <string>
#include <limits>
#include <cstdio>

#if defined(_WIN32)
# include <windows.h>
# include <map>
#else
# include <cstdlib>
# include <cerrno>
# include <unistd.h>
# include <sys/prctl.h>
#endif

using std::string;
using boost::shared_ptr;


namespace cngicuvc
{
namespace common
{


#if defined(_WIN32)
namespace
{
// Some compatibility functions.

	void sleep(unsigned timeout_s)
	{
		::Sleep(timeout_s * 1000);
	}

	void msleep(int timeout_ms)
	{
		::Sleep(timeout_ms);
	}

	void sched_yield()
	{
		::SwitchToThread();
	}

	// Stuff for thread name lookup on Windows.
	// On Linux, it is done by the kernel, via syscall.
	static Mutex g_mutex;

	std::map<Thread::id_type, string> &threadNames()
	{
		static std::map<Thread::id_type, string> names;
		return names;
	}
}
#endif  // _WIN32


class Thread::Private
{
public:
	Private(const char *pname)
		: name(pname == 0 ? "" : pname)
		, tid(0)
		, haveTid(false)
		//, log(logx_get_logger("common++.Thread"))
		, hasBeenStarted(false)
		, isRunning(false)
		, isJoining(false)
		, isJoined(false)
		, shallQuit(false)
		, mutex()
		, condition()
	{
		//logx(log, LOG_DEBUG, "Created Thread::Private instance for '%s'.\n", name.c_str());
	}

	~Private()
	{
		//logx(log, LOG_DEBUG, "Destroyed Thread::Private instance for '%s'.\n", name.c_str());
	}

	shared_ptr<boost::thread> thread;       ///< boost::thread object
	string name;                            ///< thread name as given by Thread ctor
	id_type tid;                            ///< thread id of Thread object thread
	bool haveTid;                           ///< true if @a tid is defined
	//Logger_t *log;                          ///< logger for this class

	bool hasBeenStarted;            ///< thread has been started at least once
	bool isRunning;                 ///< thread is ready to run, even if waiting for a processor
	bool isJoining;                 ///< one join()er is now in the process of calling boost::thread::join()
	bool isJoined;                  ///< thread has been successfully join()ed
	bool shallQuit;                 ///< thread termination has been requested
	Mutex mutex;                    ///< mutex for thread state variables
	WaitCondition condition;        ///< condition variable for signalling successful thread shutdown
};

/**
 * @brief  Function object for boost::thread.
 *
 * This function exists for translating boost::thread's thread execution
 * to libcommon++'s Thread model of using a virtual run() method.
 * Basically, what this class does is just this:
 * @code
 *   void operator()()
 *   {
 *     Thread* object = ...
 *     object->run();
 *   }
 * @endcode
 * Additionally, however, it provides a facility for thread termination with
 * timeout.
 * For this, it triggers a WaitCondition as soon as the thread has finished
 * execution. This WaitCondition is queried in Thread::join(unsigned)
 * and allows it to recognize successful thread termination while waiting for
 * a timeout to occur.
 */
class Thread::thread_struct
{
public:
	thread_struct(Thread *parent)
		: mParent(parent)
		, mImpl(parent->mImpl)
	{
//		logx(mImpl->log, LOG_INFO, "Created thread_struct instance for '%s'.\n", mImpl->name.c_str());
	}

#if 0
	~thread_struct()
	{
		logx(mImpl->log, LOG_INFO, "Destroyed thread_struct instance for '%s'.\n", mImpl->name.c_str());
	}

	thread_struct(const thread_struct& other)
		: mParent(other.mParent)
		, mImpl(other.mImpl)
	{
		logx(mImpl->log, LOG_INFO, "Copy-constructed thread_struct instance for '%s'.\n", mImpl->name.c_str());
	}

	thread_struct& operator=(const thread_struct& other)
	{
		mParent = other.mParent;
		mImpl = other.mImpl;
		logx(mImpl->log, LOG_INFO, "Copied thread_struct instance for '%s'.\n", mImpl->name.c_str());
		return *this;
	}
#endif

	void operator()()
	{
		// The original code had an if-statement checking for isRunning here,
		// but I don't see how this condition should ever be not true.
		rwassert(mImpl->isRunning);

		// Only now can I use getCurrentId() and setCurrentName(), because I'm now running in "this" thread.
		mImpl->tid = getCurrentId();
		// I cannot really tell which id_type may be considered as "invalid", so need this additional flag.
		// This is also used to declare the thread "active". (currently not used, though)
		mImpl->haveTid = true;

		if (!mImpl->name.empty())
			mParent->setCurrentName(mImpl->name.c_str());

		//Logger_t *log = mImpl->log;
		//logx(log, LOG_INFO, "Running '%s' with id %d...\n", mImpl->name.c_str(), mImpl->tid);

		// boost::thread (v1.33.1) silently swallows all unhandled exceptions (after terminating the thread),
		// so I better handle all exceptions myself.
		// This apparently has been changed in boost v1.38.0 (but this is still unverified).
		try {
			mParent->run();
		} catch (...) {
			// Just in case no logging is active yet (or no useful terminate() handler has been
			// installed), print some notice about the exception.
			// Usually, the terminate() handler prints some details about this exception.
			fprintf(stderr, "Uncaught exception in Thread::run() for '%s' with id %d.\n", mImpl->name.c_str(), mImpl->tid);
			//logx(log, LOG_FATAL, "Uncaught exception in Thread::run() for '%s' with id %d.\n", mImpl->name.c_str(), mImpl->tid);
			std::terminate();
		}

		// Notify all other threads that are blocked in join() of thread termination.
		//logx(log, LOG_INFO, "Signalling thread shutdown for '%s' with id %d...\n", mImpl->name.c_str(), mImpl->tid);
		ScopedLock lock(mImpl->mutex);
		mImpl->isRunning = false;
		mImpl->condition.notify_all();
		//logx(log, LOG_DEBUG, "Signalling thread shutdown for '%s' with id %d done.\n", mImpl->name.c_str(), mImpl->tid);
		lock.unlock();
		// NOTE: Must not use mParent after this - it might already be deleted.
		//       Can still use mImpl, though.
	}

private:
	Thread *mParent;                        ///< pointer to this thread's Thread instance
	shared_ptr<Thread::Private> mImpl;      ///< private pointer to Private object
};

/*------------------------------------------------------------------------*
 *  class members                                                         *
 *------------------------------------------------------------------------*/

Thread::Thread(const char *name)
	: mImpl(new Thread::Private(name))
{
	//logx(mImpl->log, LOG_INFO, "Created instance for '%s'.\n", mImpl->name.c_str());
}

// The destructor is declared as 'pure' in order to prevent an instance of Thread
// from being created by itself.
Thread::~Thread()
{
	if (isRunning()) {
		// The thread is still running; this is bad.
		// Being in the Thread base class destructor means that the subclass instance has already
		// been destructed, and the thread may already have accessed (and modified) foreign memory.
		// There's nothing we can do about this here, though, except log a warning about it.
		//
		// Even assuming that the thread in its current state does not access any of its
		// member variables anymore and somehow gets out of its shutdown-preventing condition
		// (for instance, a blocking system call), it will at least need to call Thread::shallQuit()
		// in order to recognize that it needs to terminate.
		// Unfortunately, Thread::shallQuit() accesses at least Thread::mImpl, which will have
		// vanished by the end of this dtor (even though the +contents+ of mImpl have not).
		// Putting mImpl into a shared_ptr<> and giving that to mImpl itself does not help, since
		// the Thread subclass still calls shallQuit() which tries to access Thread::mImpl.
		// It seems we're really screwed here.

		//logx(mImpl->log, LOG_WARN, "Destroying thread object '%s' that is still running!\n", mImpl->name.c_str());
		rwassert(!"Destroying a thread object that is still running!");

		// Bail out.
		fprintf(stderr, "Aborting because of severe threading error.\n");
		fflush(stderr);
		abort();
	} else {
		if (hasFinished()) {
			if (!mImpl->isJoined) {
				//logx(mImpl->log, LOG_WARN, "Destroying non-joined thread object '%s'.\n", mImpl->name.c_str());
				rwassert(!"Destroying non-joined thread object");
			}
		} else {
			;//logx(mImpl->log, LOG_INFO, "Destroying non-started thread object '%s'.\n", mImpl->name.c_str());
		}

		// Since I want a final log message to appear +after+ deleting mImpl, I need to copy
		// all entries from mImpl that are needed for that message.
		const std::string name(mImpl->name);
		//Logger_t *log = mImpl->log;

		// Now can safely delete implementation object.
		// I'm doing it explicitly here, because I'd like to have the final log message (see below)
		// of this object appear after deletion of the mImpl instance.
		// Since the thread has already terminated, thread_struct - the only other holder
		// of a shared_ptr of mImpl - is already destructed, and our own mImpl is now
		// the last remaining shared_ptr to mImpl.
		// NOTE: This is not true if the thread is not join()ed, but that case is handled above.
		rwassert(mImpl.unique());

		mImpl.reset();
		//logx(log, LOG_INFO, "Destroyed instance of '%s'.\n", name.c_str());
	}
}

string Thread::getName() const
{
	return mImpl->name;
}

void Thread::start()
{
	ScopedLock lock(mImpl->mutex);
	if (!mImpl->isRunning) {
		if (mImpl->hasBeenStarted) {
			if (!mImpl->isJoined) {
				;//logx(mImpl->log, LOG_WARN, "Re-starting non-joined thread '%s' from thread with id %d...\n", mImpl->name.c_str(), getCurrentId());
			} else {
				;//logx(mImpl->log, LOG_INFO, "Re-starting thread '%s' from thread with id %d...\n", mImpl->name.c_str(), getCurrentId());
			}
		} else {
			;//logx(mImpl->log, LOG_INFO, "Starting thread '%s' from thread with id %d...\n", mImpl->name.c_str(), getCurrentId());
		}
		mImpl->hasBeenStarted = true;
		mImpl->isRunning = true;
		mImpl->isJoining = false;
		mImpl->isJoined = false;
		mImpl->shallQuit = false;
		mImpl->thread = shared_ptr<boost::thread>(new boost::thread(thread_struct(this)));
	} else {
		;//logx(mImpl->log, LOG_WARN, "Trying to start thread '%s' that is already/still running.\n", mImpl->name.c_str());
	}
}

bool Thread::isRunning() const
{
	ScopedLock lock(mImpl->mutex);
	return mImpl->isRunning;
}

bool Thread::hasFinished() const
{
	ScopedLock lock(mImpl->mutex);
	return (mImpl->hasBeenStarted && !mImpl->isRunning);
}

bool Thread::isJoined() const
{
	ScopedLock lock(mImpl->mutex);
	return mImpl->isJoined;
}

//bool Thread::isActive() const
//{
//	ScopedLock lock(mImpl->mutex);
//	// If mImpl->haveTid is set, the thread has really started.
//	// Even though or own run() method might not have been called yet,
//	// it will be, in a matter of only a few instructions.
//	return (mImpl->haveTid);
//}

void Thread::join()
{
	//logx(mImpl->log, LOG_INFO, "Joining '%s' from thread with id %d...\n", mImpl->name.c_str(), getCurrentId());

	const id_type current_id = getCurrentId();
	ScopedLock lock(mImpl->mutex);

	if (mImpl->haveTid && mImpl->tid == current_id) {
		//logx(mImpl->log, LOG_WARN, "Trying to join '%s' from self (id %d)...\n", mImpl->name.c_str(), current_id);
		rwassert(!"Trying to join thread with itself");
		return;
	}

	bool haveWaited = false;
	while (!mImpl->hasBeenStarted || mImpl->isRunning) {
		//logx(mImpl->log, LOG_INFO, "Thread '%s' still not finished; waiting...\n", mImpl->name.c_str());
		mImpl->condition.wait(lock);
		haveWaited = true;
	}
	// Only one caller of any of my join() methods may call boost::thread::join().
	// NOTE: This check must by in sync with join(unsigned)!
	const bool mustJoin = !mImpl->isJoining;
	mImpl->isJoining = true;
	// Output triggered-message only if was waiting for the termination (so that join()
	// +after+ thread termination won't output it as well).
	//if (haveWaited)
		//logx(mImpl->log, LOG_INFO, "Termination condition for thread '%s' has been triggered; joining...\n", mImpl->name.c_str());

	// Must not call boost::thread::join() more than ONCE - it would hit an assertion!
	if (mustJoin) {
		// Calling boost::thread::join() is safe now; the thread has already
		// terminated, so this will never block.
		mImpl->thread->join();
	}

	mImpl->isJoined = true;
	lock.unlock();
	//if (mustJoin)
		//logx(mImpl->log, LOG_INFO, "Thread '%s' has terminated.\n", mImpl->name.c_str());
	//else
		//logx(mImpl->log, LOG_INFO, "Thread '%s' was already terminated.\n", mImpl->name.c_str());
}

bool Thread::join(const unsigned timeout_ms)
{
	//logx(mImpl->log, LOG_INFO, "Joining '%s' with %ums timeout from thread with id %d...\n", mImpl->name.c_str(), timeout_ms, getCurrentId());

	// To implement a join() with timeout, we have to refrain from calling boost::thread::join()
	// too soon, since that does not allow us to specify a timeout (at least with boost::thread v1.33.1).
	// Instead, we're testing for thread termination ourselves, and only call boost::thread::join()
	// when we have determined that the thread has already terminated.
	// If the thread fails to terminate in time, we're not calling boost::thread::join() at all,
	// thereby allowing the caller to retry this operation without blocking.

	timespec timespec;
	clock_gettime(CLOCK_REALTIME, &timespec);
	// Avoid overflow when converting timeout_ms to 'long' for xtime_timespec_add_ms()
	// by adding in multiple steps. The worst case happens when timeout_ms is the
	// largest possible value for 'unsigned', and sizeof(long)==sizeof(int),
	// in which case:
	//   timeout_ms == 1 + 2 * std::numeric_limits<int>::max()
	// FIXME: if this happens, probably must check for overflow in xtime_timespec_add_ms() also
	const int max_int = std::numeric_limits<int>::max();
	unsigned timeout_ms_copy = timeout_ms;
	while (timeout_ms_copy > static_cast<unsigned>(max_int)) {
		timeout_ms_copy -= max_int;
		xtime_timespec_add_ms(&timespec, max_int);
		// FIXME: check for success of xtime_timespec_add_ms(); it might overflow with EOVERFLOW
	}
	xtime_timespec_add_ms(&timespec, timeout_ms_copy);
	const boost::xtime timeout = { timespec.tv_sec, timespec.tv_nsec };


	const id_type current_id = getCurrentId();
	ScopedLock lock(mImpl->mutex);

	if (mImpl->haveTid && mImpl->tid == current_id) {
		// This won't work, because at the end, pthread_join() would return
		// with EDEADLK, triggering an assertion in boost::thread::join().
		//logx(mImpl->log, LOG_WARN, "Trying to join '%s' from self (id %d)...\n", mImpl->name.c_str(), current_id);
		rwassert(!"Trying to join thread with itself");
		return false;
	}

	bool haveWaited = false;
	bool noTimeout = true;
	while ((!mImpl->hasBeenStarted || mImpl->isRunning) && noTimeout) {
		//logx(mImpl->log, LOG_INFO, "Thread '%s' still not finished; waiting for timeout...\n", mImpl->name.c_str());
		noTimeout = mImpl->condition.timed_wait(lock, timeout);
		haveWaited = true;
	}
	//if (!noTimeout)
		//logx(mImpl->log, LOG_DEBUG, "Timeout occurred while waiting for termination of '%s' for %ums.\n", mImpl->name.c_str(), timeout_ms);
	// Only one caller of any of my join() methods may call boost::thread::join().
	// NOTE: This check must by in sync with join()!
	// Of course, only claim the boost::thread::join() procedure if the waiting
	// was successful (i.e., no timeout occurred).
	const bool mustJoin = !mImpl->isJoining && noTimeout;
	mImpl->isJoining = noTimeout;

	if (noTimeout) {
		// Calling boost::thread's join() is safe now; the thread has already
		// terminated, so it will not block.

		// Output join-message only if was waiting for the termination (so that calling join()
		// +after+ thread termination won't output it as well).
		//if (haveWaited)
			//logx(mImpl->log, LOG_INFO, "Termination condition for '%s' has been triggered; joining...\n", mImpl->name.c_str());
		// Must not call boost::thread::join() more than ONCE - it would hit an assertion!
		if (mustJoin) {
			// Calling boost::thread::join() is safe now; the thread has already
			// terminated, so this will never block.
			mImpl->thread->join();
		}

		mImpl->isJoined = true;
		lock.unlock();
		//if (mustJoin)
			//logx(mImpl->log, LOG_INFO, "Thread '%s' has terminated.\n", mImpl->name.c_str());
		//else
			//logx(mImpl->log, LOG_INFO, "Thread '%s' was already terminated.\n", mImpl->name.c_str());
	} else {
		lock.unlock();
		// Output message only for non-zero timeout, so that join(0) can be used
		// as non-blocking check for termination.
		//if (timeout_ms != 0)
			//logx(mImpl->log, LOG_INFO, "Thread '%s' failed to terminate after %ums.\n", mImpl->name.c_str(), timeout_ms);
	}

	return noTimeout;
}

#if 0
	/*
	 * Thread subclasses may override this method to implement
	 * a signalling mechanism for clean thread shutdown.
	 * The default implementation of class Thread sets a flag
	 * that can be queried from inside the subclass with shallQuit().
	 *
	 * @note Rather than overriding this method, implement onFinish()
	 *       instead! This method will, at some time, become non-virtual.
	 */
#endif
void Thread::finish()
{
	//logx(mImpl->log, LOG_INFO, "Requesting termination of '%s'...\n", mImpl->name.c_str());

	// First set flag that the subclass can query with shallQuit().
	ScopedLock lock(mImpl->mutex);
	mImpl->shallQuit = true;
	lock.unlock();

	// Now notify subclass that termination has been requested.
	//logx(mImpl->log, LOG_INFO, "Notifying implementation of '%s'...\n", mImpl->name.c_str());
	onFinish();
	//logx(mImpl->log, LOG_INFO, "Notifying implementation of '%s' done.\n", mImpl->name.c_str());
}

void Thread::onFinish()
{
	// Nothing to be done here; subclasses may add their own actions
	// by overriding this method.
}

// This method should be pure but isn't, for better debugging possibilities.
// Calling a pure function only gets us the runtime error "pure virtual method called",
// without any hint who did it and when.
void Thread::run()
{
	//logx(mImpl->log, LOG_FATAL, "Undefined virtual Thread::run() called! Aborting.\n");
	rwassert(!"Empty virtual Thread::run() called");
	abort();
}

bool Thread::shallQuit() const
{
	ScopedLock lock(mImpl->mutex);
	return mImpl->shallQuit;
}

int Thread::setCurrentName(const char *name)
{
#if defined(_WIN32)
	ScopedLock lock(g_mutex);
	threadNames()[getCurrentId()] = name;
	return 0;
#else
	// Linux.
#ifdef PR_SET_NAME
	return ::prctl(PR_SET_NAME, reinterpret_cast<unsigned long>(name), 0, 0, 0);
#else
	(void)name;
	return -1;
#endif
#endif
}

string Thread::getCurrentName()
{
#if defined(_WIN32)
	boost::mutex::scoped_lock lock(g_mutex);
	const string n = threadNames()[getCurrentId()];
	return n;
#else
#ifdef PR_GET_NAME
	// Linux (currently?) uses an snprintf(..,16,..) to return the thread name.
	// Tested with Linux 2.6.19.7
	// (in <linux/sched.h>: "#define TASK_COMM_LEN 16")
	char buf[16] = { 0 };
	::prctl(PR_GET_NAME, reinterpret_cast<unsigned long>(buf), 0, 0, 0);
	return string(buf);
#else
	return string();
#endif
#endif
}

Thread::id_type Thread::getCurrentId()
{
#if defined(_WIN32)
	return GetCurrentThreadId();
#else
	//return ::syscall(224);
	return pthread_get_linux_tid_np();
#endif
}

void Thread::sleep(unsigned duration_s)
{
	::sleep(duration_s);
#if 0
	timespec req = { duration_s, 0 };
	timespec rem;
	while (nanosleep(&req, &rem) < 0) {
		if (errno == EINTR) {
			// Restart interrupted system call with remaining time.
			req = rem;
			continue;
		} else {
			// Can only be EINVAL, but should only be possible on first run.
			break;
		}
	}
#endif
}

void Thread::msleep(unsigned duration_ms)
{
	rwassert(sizeof(unsigned) == sizeof(int));
	// Avoid overflow when converting duration_ms to 'int' for libcommon's msleep()
	// by sleeping in multiple steps. The worst case happens when duration_ms
	// is the largest possible value for 'unsigned', in which case:
	//   duration_ms == 1 + 2 * std::numeric_limits<int>::max()
	const int max_int = std::numeric_limits<int>::max();
	// First, sleep excess time that does not fit into 'int'.
	while (duration_ms > static_cast<unsigned>(max_int)) {
		duration_ms -= max_int;
		::msleep(max_int);
	}
	// Now sleep remaining time.
	::msleep(duration_ms);
}

void Thread::yield()
{
	::sched_yield();
}

//bool Thread::operator==(const Thread& other) const
//{
//	return (mImpl->tid == other.mImpl->tid);
//}
//bool Thread::operator!=(const Thread& other) const
//{
//	return !operator==(other);
//}
//Thread &Thread::currentThread()
//{
//}
//virtual void Thread::finalize() = 0;
//static void Thread::dumpStack();
//void Thread::setStackSize();
//int Thread::getPriority();
//void Thread::setPriority();
//int Thread::interrupt();  --> wait for boost.Thread 1.35
//bool Thread::isInterrupted();
//void Thread::detach();


}  // namespace common
}  // namespace cngicuvc

