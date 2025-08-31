/**
 * @file
 * @brief  Interface to class PngImage.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_PNG_IMAGE_H
#define CNGICUVC_COMMON_PNG_IMAGE_H


//#include <logger/logger.h>

#include <iosfwd>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>


namespace cngicuvc
{
namespace common
{


/**
 * @brief  Representation of a PNG chunk.
 */
class PngChunk
{
public:
	/**
	 * @brief  Valid marker types.
	 */
	enum Type {
		 EXIF   = 1     ///< EXIF_Profile (defined by ExifTool)
	};

public:
	PngChunk(Type type, const unsigned char* data, unsigned size)
		: mType(type), mSize(size)
	{
		unsigned char* newData = new unsigned char[size];
		memcpy(newData, data, size);
		mData = newData;
	}

	PngChunk(const PngChunk& other)
		: mType(other.mType), mSize(other.mSize)
	{
		unsigned char* newData = new unsigned char[other.mSize];
		memcpy(newData, other.mData, other.mSize);
		mData = newData;
	}

	PngChunk& operator=(const PngChunk& other)
	{
		if (this == &other)
			return *this;

		unsigned char* newData = new unsigned char[other.mSize];
		memcpy(newData, other.mData, other.mSize);
		delete[] mData;
		mData = newData;
		mSize = other.mSize;
		mType = other.mType;
		return *this;
	}

	~PngChunk()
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
 * @brief  Representation of a PNG (Portable Network Graphics) image.
 *
 * This class is for internal use of class Yait only.
 */
class PngImage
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
		,FILE_TOO_SMALL     = -5        ///< file to small to contain a valid PNG image
		,INVALID_HEADER     = -6        ///< invalid PNG header
		,UNSUPPORTED_FORMAT = -7        ///< subformat not supported
		,CODEC_ERROR        = -8        ///< error from PNG codec
//		,CODEC_WARNINGS     = -9        ///< PNG codec reported warnings
	};

public:
	/**
	 * @brief  Initialize external dependencies.
	 *
	 * This basically means accessing the shared object libpng.
	 * It must be done before calling any other method of this class.
	 *
	 * @return 0 on success, or <0 on error
	 */
	static int initialize();

public:
	PngImage();
	~PngImage();

	// Getters.

	unsigned getWidth() const;
	unsigned getHeight() const;
	unsigned getNumChannels() const;
	unsigned getWidthStep() const;

	/**
	 * @brief  Return whether a PNG chunk of specified type exists.
	 *
	 * NOTE: Currently, chunks are only written to file, not read from it.
	 *
	 * @param  type  chunk type, one of PngChunk::Type
	 * @return true if chunk is available, false otherwise
	 */
	bool hasChunk(PngChunk::Type type) const;

	/**
	 * @brief  Return specified PNG chunk.
	 *
	 * This method returns the contents of the specified
	 * PNG chunk.
	 * If the specified type is not available, a
	 * std::invalid_argument exception is thrown. To avoid this,
	 * call hasChunk() before.
	 *
	 * @param  type  chunk type, one of PngChunk::Type
	 * @return PNG chunk data
	 */
	PngChunk getChunk(PngChunk::Type type) const;

	// Modifiers.

	/**
	 * @brief  Add PNG chunk data.
	 * @param  chunk  PNG chunk data
	 */
	void addChunk(const PngChunk& chunk);

	// NOTE: this does NOT transfer ownership of 'data' to this object
	// RGB data has to be in BGR format, 8 pits per color
	int insinuateData(unsigned char* data, unsigned width, unsigned height, unsigned channels, unsigned widthStep);

	// Load & save.

	int save(const char* filename) const;
	int save(FILE* out) const;

	// not all PNG chunks are preserved, including alpha channel, palette, interlaced, 16bpp.
	int load(const char* filename);

private:
	PngImage(const PngImage&);
	PngImage& operator=(const PngImage&);

private:
	//Logger_t* mLog;
	bool mDataOwned;
	unsigned char* mData;
	unsigned mWidth;
	unsigned mHeight;
	unsigned mChannels;
	unsigned mWidthStep;

	PngChunk* mExifChunk;
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_PNG_IMAGE_H
