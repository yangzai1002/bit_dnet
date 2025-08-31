/**
 * @file
 * @brief  Interface to xthread module.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

/**
 * @defgroup  xthread  Extensions to the pthread library
 *
 * @section rwmutex_sec Read-write mutexes
 *
 * This mutex is optimized for many readers and few writers. It allows an
 * arbitrary amount of concurrent readers, as long as there is no writer active.
 * As soon as a writer gets the mutex, all readers must wait for it to finish.
 */

#ifndef XTHREAD_H
#define XTHREAD_H


#include <pthread.h>
#include <unistd.h>
#include <sys/types.h>


#if defined(__cplusplus)
extern "C" {
#endif


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/**
 * @brief A read/write mutex.
 */
typedef struct {
	int readers_reading;            ///< number of readers currently holding the mutex
	int writer_writing;             ///< number of writers currently holding the mutex
	pthread_mutex_t mutex;          ///< a mutex for access to this structure
	pthread_cond_t lock_free;       ///< condition variable for access to this structure
} pthread_rdwr_t;


/** Attribute type for pthread_rdwr_t */
typedef void *pthread_rdwrattr_t;


/** Default value for pthread_rdwrattr_t */
#define pthread_rdwrattr_default  NULL


/**
 * @brief Type of thread implementation.
 */
typedef enum {
	PTHREAD_IMPL_UNKNOWN,           ///< unknown implementation
	PTHREAD_IMPL_LINUXTHREAD,       ///< LinuxThread implementation (kernel prior 2.4)
	PTHREAD_IMPL_NPTL               ///< Native POSIX Thread Library (kernel 2.6)
} pthread_thread_impl_np_t;


/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief   Initialize read/write mutex.
 * @param   rdwrp  pointer to read/write mutex
 * @param   attrp  pointer to read/write mutex attributes
 * @return  0 on success, or -1 on error
 * @note    \a attrp argument is currently not implemented; use NULL for now
 */
int pthread_rdwr_init_np(pthread_rdwr_t *rdwrp, pthread_rdwrattr_t *attrp);

/**
 * @brief   Lock as reader.
 * @param   rdwrp  pointer to read/write mutex
 * @return  0
 */
int pthread_rdwr_rlock_np(pthread_rdwr_t *rdwrp);

/**
 * @brief   Lock as writer.
 * @param   rdwrp  pointer to read/write mutex
 * @return  0
 */
int pthread_rdwr_wlock_np(pthread_rdwr_t *rdwrp);

/**
 * @brief   Unlock as reader.
 * @param   rdwrp  pointer to read/write mutex
 * @return  0 on success, or -1 on error
 */
int pthread_rdwr_runlock_np(pthread_rdwr_t *rdwrp);

/**
 * @brief   Unlock as writer.
 * @param   rdwrp  pointer to read/write mutex
 * @return  0 on success, or -1 on error
 */
int pthread_rdwr_wunlock_np(pthread_rdwr_t *rdwrp);

/**
 * @brief   Get linux thread ID of current thread.
 * @return  linux thread ID
 */
pid_t pthread_get_linux_tid_np(void);

/**
 * @brief   Set new process name for current thread.
 *
 * To see this process name, use eg.
 *   ps -eLo comm,cmd
 * Here, 'cmd' denotes the process/thread name that
 * can be changed with this function.
 *
 * @param   name  new process name for current thread
 * @return  0 on success, or -1 on error
 */
int pthread_set_process_name_np(const char *name);

/**
 * @brief  Get the type of thread implementation.
 *
 * Calling this function creates a new thread that is
 * immediately destroyed afterwards.
 *
 * @return one of enum pthread_thread_impl_np_t
 */
pthread_thread_impl_np_t pthread_get_thread_implementation_np(void);


#if defined(__cplusplus)
}
#endif


#endif  // XTHREAD_H
