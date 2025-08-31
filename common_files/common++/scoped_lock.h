/**
 * @file
 * @brief  Interface to class ScopedLock.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_SCOPED_LOCK_H
#define CNGICUVC_COMMON_SCOPED_LOCK_H


#ifdef UNDER_CE
#define BOOST_USE_WINDOWS_H
#endif

#include <boost/thread/mutex.hpp>


namespace cngicuvc
{
namespace common
{


/**
 * @brief  A scoped mutex.
 */
typedef boost::mutex::scoped_lock ScopedLock;


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_SCOPED_LOCK_H
