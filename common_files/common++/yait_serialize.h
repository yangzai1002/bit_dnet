/**
 * @file
 * @brief  Implementation of Yait image serialization.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_YAIT_SERIALIZE_H
#define CNGICUVC_COMMON_YAIT_SERIALIZE_H


#include <common++/yait.h>

#include <boost/archive/text_oarchive.hpp>
#include <boost/archive/text_iarchive.hpp>
#include <boost/serialization/version.hpp>
#include <boost/serialization/split_free.hpp>
#include <cassert>


namespace boost
{
namespace serialization
{


/**
 * @brief  Serialize a Yait image into an archive using boost::serialize.
 *
 * This template function is called by Archive to serialize objects of type Yait.
 * See http://www.boost.org/doc/libs/1_35_0/libs/serialization/doc/serialization.html
 * for details.
 *
 * Currently, serializing an image is always done in version 1.
 * See BOOST_CLASS_VERSION(cngicuvc::common::Yait) macro to check which version will be
 * stored in the archive.
 *
 * @param  ar  the target archive
 * @param  img  the image to serialize
 * @param  version  archive version
*/
template <typename Archive, typename DataType>
void save(Archive& ar, const cngicuvc::common::YaitBase<DataType>& img, uint version)
{
	(void)version;  // possibly unused
	assert(version == 1);   // currently only version 1 supported

	size_t width = img.getWidth();
	size_t height = img.getHeight();
	size_t channels = img.getChannels();
	size_t widthStep = img.getWidthStep();

	ar << width;
	ar << height;
	ar << channels;
	ar << widthStep;

	const DataType* data = img.getConstData();
	size_t step = img.getStep();
	for (size_t i = 0; i < step * height; ++i) {
		ar << data[i];
	}

	// Note: annotations are currently not serializable, and therefore
	//       won't be serialized with Yaits
}

/**
 * @brief  Deserialize a Yait image from an archive using boost::serialize.
 *
 * This template function is used by Archive to deserialize objects of type Yait.
 * See http://www.boost.org/doc/libs/1_35_0/libs/serialization/doc/serialization.html
 * for details.
 *
 * Currently, deserializing an image is limited to version 1.
 * See BOOST_CLASS_VERSION(cngicuvc::common::Yait) macro to check which version will be
 * stored in the archive.
 *
 * @param  ar  the source archive
 * @param  img  the image to deserialize
 * @param  version  archive version
 */
template <typename Archive, typename DataType>
void load(Archive& ar, cngicuvc::common::YaitBase<DataType>& img, uint version)
{
	(void)version;  // possibly unused
	assert(version == 1);

	size_t width;
	size_t height;
	size_t channels;
	size_t widthStep;

	ar >> width;
	ar >> height;
	ar >> channels;
	ar >> widthStep;

	img.setSize(width, height, channels, widthStep);
	size_t step = img.getStep();

	DataType* data = img.getData();
	for (size_t i=0; i < step * height; ++i) {
		ar >> data[i];
	}

	// Note: annotations are currently not serializable, and therefore
	//       won't be deserialized with Yaits
	img.clearAnnotations();
}

/** Force usage of load()/save() pair instead of single serialize(). */
template <typename Archive, typename DataType>
inline void serialize(Archive& ar, cngicuvc::common::YaitBase<DataType>& img, uint version)
{
	split_free(ar, img, version);
}

/** Archive version number. */
template <typename DataType>
struct version<cngicuvc::common::YaitBase<DataType> >
{
	BOOST_STATIC_CONSTANT(unsigned int, value = 1);
};

}  // namespace serialization
}  // namespace boost

BOOST_SERIALIZATION_SPLIT_FREE(cngicuvc::common::Yait)
BOOST_SERIALIZATION_SPLIT_FREE(cngicuvc::common::YaitFloat)
BOOST_SERIALIZATION_SPLIT_FREE(cngicuvc::common::YaitDouble)
BOOST_CLASS_VERSION(cngicuvc::common::Yait, 1)
BOOST_CLASS_VERSION(cngicuvc::common::YaitFloat, 1)
BOOST_CLASS_VERSION(cngicuvc::common::YaitDouble, 1)


#endif  // CNGICUVC_COMMON_YAIT_SERIALIZE_H
