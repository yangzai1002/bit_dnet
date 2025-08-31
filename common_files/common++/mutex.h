/**
 * @file
 * @brief  Definition of class Mutex.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_MUTEX_H
#define CNGICUVC_COMMON_MUTEX_H


#ifdef UNDER_CE
#define BOOST_USE_WINDOWS_H
#endif

#include <boost/thread/mutex.hpp>


namespace cngicuvc
{
namespace common
{


/*
 * brief  A mutex data type, synonymous with boost::mutex.
 */
typedef boost::mutex Mutex;


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_MUTEX_H
