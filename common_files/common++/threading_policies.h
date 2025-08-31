/**
 * @file
 * @brief  Implementation of threading policies.
 *
 * ThreadingPolicy:
 *   Defines how locking is done in the Host. A policy class has to
 *   define a public Lock structure that has a public void lock() and void unlock() method.
 *   Lock is created locked and stays that way until unlock is called or it is destructed.
 *   Calling lock() locks an unlocked Lock.
 *   The policy class is a template that takes the class that uses the threading policy (the host)
 *   as template argument (this is necessary so there can be class level mutexes - each host
 *   class has its own instantiation of the threading class and so static variables are
 *   separated on the class level).
 *   This has been inspired by Andrei Alexandrescu (Modern C++ Design, Loki).
 *
 * An example how to use this policy is given in the LogTimer class.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_THREADING_POLICY_H
#define CNGICUVC_COMMON_THREADING_POLICY_H


#include <common++/mutex.h>
#include <common++/scoped_lock.h>


namespace cngicuvc
{
namespace common
{


/**
 * @page ThreadingPolicy Threading policy
 *
 * @section threadingPolicy_sec1 Introduction
 *
 * This policy regulates how accesses to class data are protected in the host.
 * It is intended for protection of the whole class/object as opposed to per member
 * variable protection.@n
 * It provides a class Lock analogous in use to a common::ScopedLock.
 *
 * This has been inspired by Andrei Alexandrescu (<em>Modern C++ Design</em>, Addison-Wesley, 2001).
 *
 * @section Definition
 *
 * A ThreadingPolicy policy class has to define a public Lock structure that has public
 * <tt>void lock()</tt> and <tt>void unlock()</tt> methods.
 * Lock is created locked and stays that way until <tt>unlock()</tt> is called,
 * or it is destructed. Calling <tt>lock()</tt> locks an unlocked Lock.
 * The effect of calling <tt>lock()</tt> on an already locked Lock (or vice versa)
 * is the same as for class common::ScopedLock.
 *
 * The policy class is a class template that takes the class that uses the
 * threading policy (the "host") as template argument (this is necessary so there
 * can be class level mutexes - each host class has its own instantiation of the
 * threading class, and so static variables are separated on the class level).
 *
 * @section Usage
 *
 * To use any of these policy classes, simply instantiate a scoped Lock object from
 * the chosen policy class for the given instance:
 * @code
 * template <template <typename> class threadingPolicyT>
 * class Foo
 * {
 *   Foo& operator=(const Foo& other)
 *   {
 *     typename threadingPolicyT<Foo>::Lock thislock(this);
 *     // ... access data from 'this' safely
 *     thislock.unlock();
 *
 *     typename threadingPolicyT<Foo>::Lock otherlock(other);
 *     // ... access data from 'other' safely
 *   }
 * };
 * @endcode
 * Care must be taken to allow usage of both the policy ObjectLevelLockable and
 * ClassLevelLockable, which have different opportunities for deadlock.
 *
 * A real-world example how to use this policy is given in the LogTimer class.
 *
 * @section Implementations
 *
 * There are three implementations given:
 * - SingleThreaded - does no locking at all
 * - ObjectLevelLockable - uses a mutex per object
 * - ClassLevelLockable - uses a mutex per class
 */


/**
 * @brief  Implements a policy class for the @ref ThreadingPolicy for single threaded programs.
 *
 * All lock operations resolve to no-ops.
 */
template <typename hostT>
struct SingleThreaded
{
	/** @brief  The type for which this policy applies. */
	typedef hostT data_type;

	/**
	 * @brief  This Lock class does nothing.
	 */
	struct Lock
	{
		explicit Lock(const SingleThreaded&)
		{ }

		explicit Lock(const SingleThreaded*)
		{ }

		~Lock()
		{ }

		void lock()
		{ }

		void unlock()
		{ }

	private:
		Lock();
		Lock(const Lock&);
		Lock& operator=(const Lock&);
	};
};

/**
 * @brief  Implements a locking policy class for the @ref ThreadingPolicy that locks on object level.
 *
 * Each instance of the @a Host class holds its own mutex.
 *
 * For thrown errors see description of common::ScopedLock (i.e. boost::ScopedLock).
 */
template <typename hostT>
struct ObjectLevelLockable
{
	/** @brief  The type for which this policy applies. */
	typedef hostT data_type;

	/**
	 * @brief  This Lock class uses a member Mutex for locking.
	 */
	struct Lock
	{
		explicit Lock(const ObjectLevelLockable& host)
			: mLock(host.mMutex)
		{ }

		explicit Lock(const ObjectLevelLockable* host)
			: mLock(host->mMutex)
		{ }

		~Lock()
		{ }

		void lock()
		{
			mLock.lock();
		}

		void unlock()
		{
			mLock.unlock();
		}

	private:
		Lock();
		Lock(const Lock&);
		Lock& operator=(const Lock&);
		ScopedLock mLock;
	};

private:
	friend struct Lock;
	mutable Mutex mMutex;
};

/**
 * @brief  Implements a locking policy class for the @ref ThreadingPolicy that locks on class level.
 *
 * Only one mutex exists that is shared by all instances of the @a Host class.
 *
 * For thrown errors see description of common::ScopedLock (i.e. boost::ScopedLock).
 */
template <typename hostT>
struct ClassLevelLockable
{
	/** @brief  The type for which this policy applies. */
	typedef hostT data_type;

	/**
	 * @brief  This Lock class uses a static member Mutex for locking.
	 */
	struct Lock
	{
		explicit Lock(const ClassLevelLockable&)
			: mLock(smMutex)
		{ }

		explicit Lock(const ClassLevelLockable*)
			: mLock(smMutex)
		{ }

		~Lock()
		{ }

		void lock()
		{
			mLock.lock();
		}

		void unlock()
		{
			mLock.unlock();
		}

	private:
		Lock();
		Lock(const Lock&);
		Lock& operator=(const Lock&);
		ScopedLock mLock;
	};

private:
	friend struct Lock;
	static Mutex smMutex;
};

// Define the class level mutex.
template <typename hostT>
Mutex ClassLevelLockable<hostT>::smMutex;


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_THREADING_POLICY_H
