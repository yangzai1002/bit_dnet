/**
 * @file
 * @brief  Interface to class YaitAnnotationTimeStamp.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_YAIT_ANNOTATION_TIMESTAMP_H
#define CNGICUVC_COMMON_YAIT_ANNOTATION_TIMESTAMP_H


#include <common++/yait_annotation.h>

#include <common/timestamp.h>

#include <memory>


namespace cngicuvc
{
namespace common
{


/**
 * @brief  Annotate an image with a timestamp.
 *
 * The YaitAnnotationTimeStamp describes the acquisition time of the image.
 */
class YaitAnnotationTimeStamp : public YaitAnnotation
{
public:
	YaitAnnotationTimeStamp()
		: mTimeStamp(0)
	{ }

	YaitAnnotationTimeStamp(timestamp_t t)
		: mTimeStamp(t)
	{ }

	std::auto_ptr<YaitAnnotation> clone() const
	{
		return std::auto_ptr<YaitAnnotation>(new YaitAnnotationTimeStamp(mTimeStamp));
	}

	eType getType() const
	{
		return YaitAnnotation::TIMESTAMP;
	}

	timestamp_t mTimeStamp;
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_YAIT_ANNOTATION_TIMESTAMP_H
