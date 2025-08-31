/**
 * @file
 * @brief  Interface to class JpegImage.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_JPEG_IMAGE_H
#define CNGICUVC_COMMON_JPEG_IMAGE_H


//#include <logger/logger.h>

#include <vector>
#include <stdexcept>
#include <cstdio>
#include <cstring>


namespace cngicuvc
{
namespace common
{


/**
 * @brief  Representation of a JPEG marker.
 */
class JpegMarker
{
public:
	/**
	 * @brief  Valid marker types.
	 *
	 * These are defined exactly like those specified by the JPEG/JFIF standard.
	 * APP0 and APP14 are not supported as general-purpose marker types,
	 * since they are generated automatically, according to certain internal
	 * decisions of the JPEG compressor.
	 */
	enum Type {
		 COM    = 0xfe  ///< comment
//		,APP0   = 0xe0  ///< APP0 (JFIF)
		,APP1   = 0xe1  ///< APP1 (EXIF)
//		,APP8   = 0xe8  ///< APP8 (reserved for SPIFF)
//		,APP14  = 0xee  ///< APP14 (Adobe)
//		,JFXX   ///< JFIF 1.02 extension marker
	};

	static const unsigned MAX_MARKER_SIZE = 65533;  // according to libjpeg

public:
	JpegMarker(Type type, const unsigned char* data, unsigned size)
		: mType(type), mSize(size)
	{
		if (size > MAX_MARKER_SIZE)
			throw std::length_error("JpegMarker::JpegMarker");
		unsigned char* newData = new unsigned char[size];
		memcpy(newData, data, size);
		mData = newData;
	}

	JpegMarker(const JpegMarker& other)
		: mType(other.mType), mSize(other.mSize)
	{
		unsigned char* newData = new unsigned char[other.mSize];
		memcpy(newData, other.mData, other.mSize);
		mData = newData;
	}

	JpegMarker& operator=(const JpegMarker& other)
	{
		if (this == &other)
			return *this;

		delete[] mData;
		unsigned char* newData = new unsigned char[other.mSize];
		memcpy(newData, other.mData, other.mSize);
		mData = newData;
		mSize = other.mSize;
		mType = other.mType;
		return *this;
	}

	~JpegMarker()
	{
		delete[] mData;
	}

	Type getType() const
	{
		return mType;
	}

	unsigned getSize() const
	{
		return mSize;
	}

	const unsigned char* getData() const
	{
		return mData;
	}

private:
	Type mType;                     ///< type, as in enum Type
	const unsigned char* mData;     ///< raw data of marker
	unsigned mSize;                 ///< size of marker data
};


/**
 * @brief  Representation of a JPEG image.
 *
 * This class is for internal use of class Yait only.
 */
class JpegImage
{
	// class Yait needs direct access to the data.
	friend class Yait;
public:
	/**
	 * @brief  Possible return codes from the methods of this class.
	 */
	enum eReturnValue {
		 INTERNAL_ERROR     = -1        ///< internal/unspecified error
		,FILE_INACCESSIBLE  = -2        ///< failed to open file
//		,BAD_STREAM         = -3        ///< stream is not operational
		,NO_DATA            = -4        ///< no data to save
//		,FILE_TOO_SMALL     = -5        ///< file to small to contain a valid JPEG image
//		,INVALID_HEADER     = -6        ///< invalid JPEG header
		,UNSUPPORTED_FORMAT = -7        ///< subformat not supported
		,CODEC_ERROR        = -8        ///< error from JPEG codec
		,CODEC_WARNINGS     = -9        ///< JPEG codec reported warnings
	};

public:
	/**
	 * @brief  Create a new instance of this class.
	 */
	JpegImage();

	/**
	 * @brief  Destroy this instance.
	 */
	~JpegImage();

	// Getters.

	/**
	 * @brief  Return image width.
	 * @return image width in pixels
	 */
	unsigned getWidth() const;

	/**
	 * @brief  Return image height.
	 * @return image height in pixels
	 */
	unsigned getHeight() const;

	/**
	 * @brief  Return number of color channels.
	 *
	 * This an currently only be 1 or 3. If no image has been
	 * loaded, 0 is returned.
	 *
	 * @return number of color channels in image
	 */
	unsigned getNumChannels() const;

	/**
	 * @brief  Return width of one image scanline.
	 *
	 * This is usually the same as <tt>getWidth() * getNumChannels()</tt>,
	 * unless special circumstances apply.
	 *
	 * @return width step in pixels
	 */
	unsigned getWidthStep() const;

	/**
	 * @brief  Return whether a JPEG marker segment of specified type exists.
	 * @param  type  marker type, one of JpegMarker::Type
	 * @return true if marker is available, false otherwise
	 */
	bool hasMarker(JpegMarker::Type type) const;

	/**
	 * @brief  Return specified JPEG marker segment.
	 *
	 * This method returns the contents of the specified
	 * JPEG marker segment.
	 * If the specified type is not available, a
	 * std::invalid_argument exception is thrown. To avoid this,
	 * call hasMarker() before.
	 *
	 * @param  type  marker type, one of JpegMarker::Type
	 * @return JPEG marker segment
	 */
	JpegMarker getMarker(JpegMarker::Type type) const;

	// Modifiers.

//	void setExtractMarker(JpegMarker::Type);     // extract specified markers on load()
//	void unsetExtractMarker(JpegMarker::Type);

	/**
	 * @brief  Add JPEG marker data.
	 * @param  marker  JPEG marker segment
	 */
	void addMarker(const JpegMarker& marker);

//	void removeMarker(JpegMarker::Type);
//	void clearAllMarkers();

	/**
	 * @brief  Set internal image data from external source.
	 *
	 * This methods allows an external caller to set the "guts"
	 * of this instance from an external source.
	 * The raw image data pointed to by @a data has to be 1 byte
	 * per color, and in BGR format for RGB images (ie, when
	 * @a channels equals 3).
	 *
	 * This method does @em not transfer ownership of the data
	 * pointed to by @a data to this instance.
	 *
	 * @param  data  pointer to raw image data
	 * @param  width  image width in pixels
	 * @param  height  image height in pixels
	 * @param  channels  number of color channels
	 * @param  widthStep  width of one image scanline
	 * @return 0 for success, <0 on error
	 */
	int insinuateData(unsigned char* data, unsigned width, unsigned height, unsigned channels, unsigned widthStep);

	// Load & save.

	/**
	 * @brief  Save JPEG image to specified file.
	 * @param  filename  filename of target file
	 * @param  quality  JPEG quality value
	 * @return 0 for success, <0 on error (see eReturnValue)
	 */
	int save(const char* filename, int quality = 100) const;

	/**
	 * @brief  Save JPEG image to specified FILE pointer.
	 * @param  out  FILE target
	 * @param  quality  JPEG quality value
	 * @return 0 for success, <0 on error (see eReturnValue)
	 */
	int save(FILE* out, int quality = 100) const;

	/**
	 * @brief  Load JPEG image from specified file.
	 * @param  filename  filename of source file
	 * @return 0 for success, <0 on error (see eReturnValue)
	 */
	int load(const char* filename);

private:
	JpegImage(const JpegImage&);  // not implemented
	JpegImage& operator=(const JpegImage&);  // not implemented

private:
	//Logger_t* mLog;
	bool mDataOwned;
	unsigned char* mData;
	unsigned mWidth;
	unsigned mHeight;
	unsigned mChannels;
	unsigned mWidthStep;
	std::vector<JpegMarker> mMarkers;
	JpegMarker* mApp1Marker;
	JpegMarker* mComMarker;
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_JPEG_IMAGE_H
