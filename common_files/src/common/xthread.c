/**
 * @file
 * @brief  Extensions to the pthread library.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common/xthread.h>
#include <common/xtime.h>

#include <stdlib.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <errno.h>
#include <syslog.h>
#include <time.h>
#include <sys/time.h>
#include <pthread.h>
#include <unistd.h>
#include <linux/unistd.h>
#include <sys/prctl.h>


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

/**
 * PR_SET_NAME sets the process name for the current process to arg2 of prctl().
 * If PR_SET_NAME is not implemented (kernel before 2.6.9), prctl() returns -1.
 * On the shell the processes can be identified by this name with
 *	'ps -eLo uid,pid,comm,cmd' or 'ps -axo uid,pid,comm,cmd'
 * or (on 2.4 systems):
 *      'ps -emo uid,pid,comm,cmd'
 * or
 *	cat /proc/<tgid>[/task/<pid>]/stat[us]
 */
#ifndef PR_SET_NAME
# define PR_SET_NAME 15
#endif

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/


/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/


/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

#if 0
int pthread_mutex_timedlock_np(pthread_mutex_t *mutex, const struct timespec *timeout)
{
	struct timespec timenow;

	while (pthread_mutex_trylock(mutex) == EBUSY) {
		clock_gettime(CLOCK_REALTIME, &timenow);
		if (xtime_timespec_cmp(&timenow, timeout) >= 0) {
			errno = ETIMEDOUT;
			return -1;
		}
		sched_yield();
	}
	return 0;
}
#endif

int pthread_rdwr_init_np(pthread_rdwr_t *rdwrp, pthread_rdwrattr_t *attrp)
{
	(void)attrp;

	rdwrp->readers_reading = 0;
	rdwrp->writer_writing = 0;
	pthread_mutex_init(&(rdwrp->mutex), NULL);
	pthread_cond_init(&(rdwrp->lock_free), NULL);
	return 0;
}

int pthread_rdwr_rlock_np(pthread_rdwr_t *rdwrp) {
	pthread_mutex_lock(&(rdwrp->mutex));
	while (rdwrp->writer_writing) {
		pthread_cond_wait(&(rdwrp->lock_free), &(rdwrp->mutex));
	}
	rdwrp->readers_reading += 1;
	pthread_mutex_unlock(&(rdwrp->mutex));
	return 0;
}

int pthread_rdwr_wlock_np(pthread_rdwr_t *rdwrp) {
	pthread_mutex_lock(&(rdwrp->mutex));
	while (rdwrp->writer_writing || rdwrp->readers_reading) {
		pthread_cond_wait(&(rdwrp->lock_free), &(rdwrp->mutex));
	}
	rdwrp->writer_writing += 1;
	pthread_mutex_unlock(&(rdwrp->mutex));
	return 0;
}

int pthread_rdwr_runlock_np(pthread_rdwr_t *rdwrp) {
	pthread_mutex_lock(&(rdwrp->mutex));
	if (rdwrp->readers_reading == 0) {
		pthread_mutex_unlock(&(rdwrp->mutex));
		return -1;
	}
	rdwrp->readers_reading -= 1;
	if (rdwrp->readers_reading == 0)
		pthread_cond_broadcast(&(rdwrp->lock_free));
	pthread_mutex_unlock(&(rdwrp->mutex));
	return 0;
}

int pthread_rdwr_wunlock_np(pthread_rdwr_t *rdwrp) {
	pthread_mutex_lock(&(rdwrp->mutex));
	if (rdwrp->writer_writing == 0) {
		pthread_mutex_unlock(&(rdwrp->mutex));
		return -1;
	}
	rdwrp->writer_writing = 0;   // only one writer possible at any time
	pthread_cond_broadcast(&(rdwrp->lock_free));
	pthread_mutex_unlock(&(rdwrp->mutex));
	return 0;
}

// Old version, remains in library (but not in header file) for a transition period.
// Use pthread_get_linux_tid_np() instead.
pid_t pthread_get_linux_tid(void)
{
	return pthread_get_linux_tid_np();
}

pid_t pthread_get_linux_tid_np(void)
{
#ifdef __NR_gettid
	return (pid_t)syscall(__NR_gettid);
#else
#warning "No system call defined for getting thread id"
	return 0;
#endif
}

// Old version, remains in library (but not in header file) for a transition period.
// Use pthread_set_process_name_np() instead.
int pthread_set_process_name(const char *name)
{
	return pthread_set_process_name_np(name);
}

int pthread_set_process_name_np(const char *name)
{
	// prctl() is called with a first argument describing what to do
	// these arguments are defined in prctl.h, one of them is PR_SET_NAME (since kernel 2.6.9)
	return prctl(PR_SET_NAME, (unsigned long)name, 0, 0, 0);
}

/**
 * @brief  Dummy thread for testing thread implementation.
 */
static void* pid_thread_func(void* p)
{
	*((pid_t*)p) = getpid();
	return 0;
}

pthread_thread_impl_np_t pthread_get_thread_implementation_np(void)
{
	// The thread-implementation is fixed throughout the runtime of the kernel,
	// so the result is cacheable.
	static pthread_thread_impl_np_t cached = PTHREAD_IMPL_UNKNOWN;

	if (cached == PTHREAD_IMPL_UNKNOWN) {
		pid_t thread_pid;
		pthread_t thread;
		pthread_create(&thread, 0, pid_thread_func, &thread_pid);
		pthread_join(thread, 0);

		// NPTL systems will have the same PID in every thread of a process,
		// while in LinuxThread systems, every thread has its own PID.
		if (thread_pid == getpid())
			cached = PTHREAD_IMPL_NPTL;
		else
			cached = PTHREAD_IMPL_LINUXTHREAD;
	}
	return cached;
}
