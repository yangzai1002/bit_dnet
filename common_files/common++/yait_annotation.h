/**
 * @file
 * @brief  Interface to class YaitAnnotation.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_YAIT_ANNOTATION_H
#define CNGICUVC_COMMON_YAIT_ANNOTATION_H


#include <list>
#include <memory>


namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/**
 * @brief Abstract base class for image annotations.
 *
 * Every Yait image contains a list of annotations.
 * This class acts as base for all annotations. Annotations have a unique
 * type identifier for easier identification of the correct class if given
 * a base pointer.
 */
class YaitAnnotation
{
public:
	enum eType { CAMERA_CHANNEL, TIMESTAMP, POSE, FILENAME };

public:
	/**
	 * @brief  Destruct this instance.
	 */
	virtual ~YaitAnnotation()
	{ }

	/**
	 * @brief  Clone this instance.
	 * @return a new instance
	 */
	virtual std::auto_ptr<YaitAnnotation> clone() const = 0;

	/**
	 * @brief  Return type of annotation.
	 * @return annotation type
	 */
	virtual eType getType() const = 0;

	/**
	 * @brief  Function object that tests for annotation type.
	 */
	struct isAnnotationOfType
	{
		typedef const common::YaitAnnotation* first_argument_type;
		typedef common::YaitAnnotation::eType second_argument_type;
		typedef bool result_type;
		bool operator()(const YaitAnnotation* ann, YaitAnnotation::eType inType) const
		{
			return (ann->getType() == inType);
		}
	};
};
typedef std::list<YaitAnnotation*> YaitAnnotations;


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_YAIT_ANNOTATION_H
