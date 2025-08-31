/**
 * @file
 * @brief  Interface to class Thread.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_THREAD_H
#define CNGICUVC_COMMON_THREAD_H


#if defined(_WIN32)
typedef unsigned long pid_t;
# define __GNUC_PREREQ(a,b)  0
#else
# include <sys/types.h>
# include <features.h>
#endif

#include <string>
#include <boost/shared_ptr.hpp>


#if __GNUC_PREREQ(3,3)
// Work around compiler problem that leads to superfluous warnings.
# undef _attribute_deprecated_
# define _attribute_deprecated_  /* ignore */
#endif
#if __GNUC_PREREQ(4,0)
# undef _attribute_deprecated_
# define _attribute_deprecated_  __attribute__((__deprecated__))
#else
# ifndef _attribute_deprecated_
#  define _attribute_deprecated_  /* ignore */
# endif
#endif
#define DEPRECATED _attribute_deprecated_

#ifndef _attribute_warn_unused_result_
# if __GNUC_PREREQ(4,0)
#  define _attribute_warn_unused_result_  __attribute__((__warn_unused_result__))
# else
#  define _attribute_warn_unused_result_  /* ignore */
# endif
#endif
#define WARNUNUSEDRESULT _attribute_warn_unused_result_


namespace cngicuvc
{
namespace common
{


/**
 * @brief  Object representation of a thread.
 *
 * To create a new thread, derive from class Thread and override its run() method.
 * To start the new thread, call start(). A new system thread will be created and
 * started.
 *
 * @dot
 * digraph hierarchy {
 *     node [shape=record, fontname=Helvetica, fontsize=10];
 * //  node [shape=record, fontname="AR PL ZenKai Uni", fontsize=10];
 * //  node [shape=record, fontname="Vera Sans YuanTi", fontsize=10];
 * //  edge [ arrowhead="open" ];
 *     edge [ arrowtail="onormal", arrowhead="none" ];
 *
 *     thread [ label="common::Thread" ];
 *     thread -> MyThread;
 * }
 * @enddot
 *
 * To terminate the thread, you should call its finish() method. However, please
 * be aware that thread termination requires cooperation of the Thread subclass;
 * if the subclass's run() method does not heed to the notification brought to
 * it by the call to finish(), the thread will fail to terminate.
 * After calling finish(), the thread may still take some time to end its
 * operations (e.g., wake up from some system call and leave its main loop).
 * Because finish() is expected to return quickly and shall not block for an
 * extended period of time, the thread shutdown is always a two-step procedure.
 *
 * @msc
 * application,Thread,MyThread;
 *
 * application=>Thread [ label = "start()" ];
 * --- [ label = "system thread is being created and started" ];
 * Thread=>application;
 * Thread=>MyThread [ label = "run()", textcolour = "red", linecolour = "red" ];
 * ...;
 * application=>Thread [ label = "finish()" ];
 * Thread=>MyThread [ label = "onFinish()" ];
 * MyThread->MyThread [ label = "wake up..." ];
 * MyThread=>Thread;
 * Thread=>application;
 * application=>Thread [ label = "join()" ];
 * Thread->Thread [ label = "blocking..." ];
 * MyThread=>Thread [ textcolour = "red", linecolour = "red" ];
 * --- [ label = "system thread is being destroyed" ];
 * Thread=>application;
 * @endmsc
 *
 * All Thread objects are created joinable (as apposed to detached). This means
 * that join() must be called on each Thread object created, otherwise the
 * underlying system thread will remain in the system until program termination,
 * drawing resources and counting with regard to the maximum number of threads
 * allowed for the process.
 * Thus, after calling finish(), you should at some point call join() to complete
 * the thread termination.
 *
 * There are two variants of join(): the first one, which does not take any arguments,
 * only returns if it was successful, and blocks indefinitely otherwise.
 * The other one takes a timeout argument and will wait for thread termination
 * for up to the specified amount of milliseconds. If the thread terminated
 * successfully in the meantime, this version of join(unsigned) will return with @c true,
 * otherwise @c false is returned.
 * If this join(unsigned) fails (that is, the specified timeout was exceeded while waiting
 * for thread termination), then the Thread object <b>MUST NOT</b> be deleted,
 * unless it can be proven that the Thread subclass never accesses any of its
 * data members (as well as any method from class Thread, including e.g.
 * Thread::shallQuit()) afterwards, directly or indirectly. This can prove to be quite hard,
 * if not impossible.@n
 * The call to join(unsigned) can be retried, however, until the termination finally
 * succeeds.
 *
 * If join() is called on a Thread that has not been started yet, it may block
 * until the thread has started and finished.
 *
 * If the thread does not terminate by itself (i.e., it only does so as consequence
 * of a call to finish()), then the following assumptions can always be relied upon:
 * @code
 * Thread *thread = new MyThread;
 * assert(thread->isRunning() == false);
 * assert(thread->hasFinished() == false);
 * thread->start();
 * assert(thread->isRunning() == true);
 * assert(thread->hasFinished() == false);
 * thread->finish();
 * bool ok = thread->join(TIMEOUT);
 * if (ok) {
 *   assert(thread->isJoined() == true);
 *   assert(thread->isRunning() == false);
 *   assert(thread->hasFinished() == true);
 * } else {
 *   assert(thread->isJoined() == false);
 * }
 * @endcode
 *
 * Otherwise (e.g., the thread may also terminate by itself, without invocation on
 * finish()), only the following can be taken for granted:
 * @code
 * Thread *thread = new MyThread;
 * assert(thread->isRunning() == false);
 * assert(thread->hasFinished() == false);
 * thread->start();
 * assert(thread->isJoined() == false);
 * thread->finish();
 * thread->join();
 * assert(thread->isJoined() == true);
 * assert(thread->isRunning() == false);
 * assert(thread->hasFinished() == true);
 * @endcode
 * All other assumptions are dependent on the Thread subclass implementation.
 */
class Thread
{
public:
	/** Data type for a thread identifier. */
	typedef pid_t id_type;

public:
	/**
	 * @brief  Destruct this instance.
	 */
	virtual ~Thread() = 0;

	/**
	 * @brief  Return name of thread.
	 *
	 * This method returns the name given to this instance in its constructor.
	 * If no name has been specified in the constructor, an empty string
	 * is returned.
	 *
	 * @return thread name, as given in the constructor
	 */
	std::string getName() const;

	/**
	 * @brief  Start this thread.
	 *
	 * This method creates a new system thread and calls the
	 * Thread object's run() method in it.
	 */
	void start();

	/**
	 * @brief  Return whether this thread is currently running or ready to run.
	 *
	 * A thread is "running" as soon as its start() method has been called.
	 * This state change is done atomically.
	 *
	 * Please note that "running" in this context does not mean
	 * "currently being executed by a processor"; rather, it should be read
	 * as "ready to run, but possibly waiting for a processor".
	 * Also, it does not necessarily mean that the underlying system thread
	 * is already running or even that it has been created yet. In particular,
	 * the subclass's run() method might not have been invoked yet.
	 * But, given time, this will inevitably happen before the thread can
	 * become "not running".
	 *
	 * However, the time window in which a thread is "running" can be
	 * arbitrarily small. If you need to know whether a call to start() really
	 * has been issued, you need to query both isRunning() and hasFinished(),
	 * usually in sequence, such as:
	 * @code
	 * if (thread->isRunning() || thread->hasFinished()) {
	 *   // Thread is either still running, or has finished already.
	 *   // Either way, its start() method had been called at least once.
	 * } else {
	 *   // Thread has not been started yet.
	 * }
	 * @endcode
	 *
	 * @retval true  if the thread is currently "running"
	 * @retval false  otherwise
	 * @see hasFinished()
	 * @see isJoined()
	 */
	bool isRunning() const;

	/**
	 * @brief  Return whether this thread has already run and is now finished.
	 *
	 * This method returns @c true if the thread has already run at least once
	 * and is now finished (that is, not "running" anymore).
	 * It may still have to be join()ed, however. Calling join() on an instance
	 * where hasFinished() returns @c true will never block, regardless of
	 * whether any timeout is given.
	 *
	 * Unless it is restarted by calling start() again, this Thread will
	 * not be running anymore - isRunning() will return @c false until
	 * start() is called again on this instance.
	 *
	 * Please note that re-starting a thread that has finished might not be
	 * supported by the implementing Thread subclass.
	 *
	 * @retval true  if the thread has finished running
	 * @retval false  otherwise
	 * @see isRunning()
	 * @see isJoined()
	 */
	bool hasFinished() const;

	// for API compatibility with old class Thread; for transition period only
	DEPRECATED bool isFinished() const { return hasFinished(); }

	/**
	 * @brief  Return whether this thread has already been joined.
	 *
	 * This method returns @c true if one of the join() methods has been
	 * called successfully on this thread, i.e., join() has returned,
	 * or join(unsigned) has returned with @c true.
	 *
	 * If this method returns @c true, it is safe to delete this object.
	 *
	 * @retval true  if the thread is already joined
	 * @retval false  otherwise
	 */
	bool isJoined() const;

	/**
	 * @brief  Allow the thread to terminate gracefully.
	 *
	 * Calling this method will set the flag that can be queried inside
	 * subclasses via shallQuit().
	 *
	 * Immediately afterwards, onFinish() is being called, which may be
	 * overridden by subclasses in order to implement their own
	 * thread shutdown mechanism.
	 *
	 * This method is not expected to block.
	 * However, since it does not have control over subclasses'
	 * implementation of onFinish(), this cannot be guaranteed.
	 *
	 * Calling this method does not result in any system resources for
	 * this thread being freed; you must call join(unsigned) for that.
	 *
	 * @note Calling finish() from within the destructor is almost
	 * always an error. finish() is expected to call the subclass's
	 * onFinish() in order to allow it to wake up and terminate; but
	 * since the subclass instance has already been destroyed, its
	 * onFinish() method is never called, and Thread::onFinish() is
	 * called instead, which does nothing.
	 *
	 * @see join(unsigned)
	 */
	void finish();

	/**
	 * @brief  Wait for thread to terminate, with timeout.
	 *
	 * Even after the thread has successfully terminated after
	 * calling finish(), there are still system resources in use for it.
	 * To free those, this method must be called at some time after
	 * finish().
	 *
	 * This call will block until this thread's run() method has returned,
	 * or the specified timeout (which is given in milliseconds) passes.
	 * Users should always call finish() before join() to make sure
	 * the thread knows it is to terminate.
	 * Since thread termination may take some time, it can be done in
	 * two steps, e.g.:
	 * @code
	 * mythread->finish();
	 * // ... do other stuff
	 * mythread->join();
	 * @endcode
	 * Calling finish() is not expected to block; however, join() often
	 * does, which is why a timeout can be specified for it.
	 *
	 * Calling join() with a timeout of 0 never blocks and only returns
	 * @c true if the thread could be joined immediately, or has already
	 * been joined. You can call join() on a Thread object as many times
	 * as you want, even if the thread has already terminated.
	 * This can be used to implement a polling mechanism.
	 *
	 * Calling join() on a Thread that returns @c true on hasFinished()
	 * also never blocks, and always succeeds; in this case, the argument
	 * @a timeout_ms is effectively ignored.
	 *
	 * Calling join() on a Thread that has not been started yet will
	 * block until normal thread termination via finish().
	 *
	 * This method returns @c true if the thread has successfully
	 * terminated before the timeout has passed. Otherwise, @c false
	 * is returned, in which case the Thread object <strong>MUST NOT</strong>
	 * be deleted, because the thread is still running and @em will
	 * access uninitialized memory.
	 *
	 * If a thread calls join() on itself (i.e., its own Thread object),
	 * the result is undefined, and a deadlock or worse things may occur.
	 *
	 * @note Calling join() from within the destructor of a (direct or
	 * indirect) Thread subclass can be dangerous, because of uncertainty
	 * what to do when the thread does not finish. join() will then block
	 * forever, whereas join(unsigned), when returning @c false can either
	 * call join(unsigned) again, effectively blocking forever as well,
	 * or continue destructing the object, resulting in memory corruption,
	 * because the thread will continue to access memory that has already
	 * been freed.@n
	 * See also a similar note about calling finish() from within the
	 * destructor.
	 *
	 * @param  timeout_ms  max. time in milliseconds to wait for thread
	 * @retval true  if the thread has terminated in time
	 * @retval false  if the timeout was reached before the thread terminated
	 */
	bool join(unsigned timeout_ms) WARNUNUSEDRESULT;

	/**
	 * @brief  Wait for thread to terminate.
	 *
	 * This method will block until this thread's run() method returns.
	 * Please be aware that this might never happen.
	 *
	 * @see join(unsigned)
	 */
	void join();

public:
	/**
	 * @brief  Get system's thread id for the currently running thread.
	 *
	 * Please note that is method returns the id of the currently running
	 * thread, @em not the id of this instance of Thread.
	 *
	 * @return the system-dependent thread identifier for this thread
	 */
	static id_type getCurrentId();

	/**
	 * @brief  Set name of currently running thread.
	 *
	 * Please note that this method sets the name of the currently running
	 * thread, @em not the name of any instance of class Thread. Also,
	 * setting the name of the currently running thread does not change
	 * that Thread object's name.
	 *
	 * Not all characters may actually be used; the number of characters
	 * used is system-dependent. On Linux 2.6.19.7, for instance, no more
	 * than 15 characters are used; the rest is silently discarded.
	 *
	 * @param  name  the thread name
	 * @retval 0 on success
	 * @retval <0 on error
	 */
	static int setCurrentName(const char *name);

	// for API compatibility with old class Thread; for transition period only
	DEPRECATED static int setName(const char *name) { return setCurrentName(name); }

	/**
	 * @brief  Return name of currently running thread.
	 *
	 * Please note that this method returns the name of the currently
	 * running thread, @em not the name of any instance of class Thread.
	 *
	 * The returned string is empty if no name has been set for the
	 * currently running thread.
	 *
	 * @return name of thread that is invoking this method
	 */
	static std::string getCurrentName();

protected:
	/**
	 * @brief  Create a new instance of this class.
	 * @param  name  name to be set for thread
	 */
	explicit Thread(const char *name = 0);

	/**
	 * @brief  Return whether the thread is to terminate.
	 *
	 * This flag is set to @c true when finish() has been called, and allows
	 * the subclass to recognize that its run() method is to terminate.
	 *
	 * @retval true  if thread is to terminate
	 * @retval false  otherwise
	 */
	bool shallQuit() const;

	// for API compatibility with old class Thread; for transition period only
	DEPRECATED bool shouldQuit() const { return shallQuit(); }

	/**
	 * @brief  Suspend the current thread for specified number of seconds.
	 * @param  timeout_s  number of seconds to sleep
	 */
	static void sleep(unsigned timeout_s);

	/**
	 * @brief  Suspend the current thread for specified number of milliseconds.
	 * @param  timeout_ms  number of milliseconds to sleep
	 */
	static void msleep(unsigned timeout_ms);

	/**
	 * @brief  Let the current thread give up the rest of its time slice.
	 */
	static void yield();

private:
	/**
	 * @brief  This method is to fulfil the thread's purpose.
	 */
	virtual void run();

	/**
	 * @brief  Notify subclass that thread shutdown has been initiated.
	 *
	 * Thread subclasses may override this method to perform special
	 * actions for waking up their thread.
	 * It is called after the finish() method has set the flag that
	 * can be queried from inside the subclass with shallQuit().
	 *
	 * The default implementation of class Thread for this method
	 * does nothing.
	 */
	virtual void onFinish();

	/* Disable copy constructor. */
	Thread(const Thread& other);

	/* Disable assignment operator. */
	Thread& operator=(const Thread& other);

private:
	class thread_struct;                    ///< internal helper type
	class Private;                          ///< data type for private data
	boost::shared_ptr<Private> mImpl;       ///< encapsulation of internal state
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_THREAD_H
