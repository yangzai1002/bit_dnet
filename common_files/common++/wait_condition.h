/**
 * @file
 * @brief  Interface to class WaitCondition.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_WAIT_CONDITION_H
#define CNGICUVC_COMMON_WAIT_CONDITION_H


#ifdef UNDER_CE
#define BOOST_USE_WINDOWS_H
#endif

#include <boost/thread/condition.hpp>
namespace boost { struct xtime; }


namespace cngicuvc
{
namespace common
{


/**
 * @brief  A data type for a POSIX wait condition.
 */
typedef boost::condition WaitCondition;


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_WAIT_CONDITION_H
