/**
 * @file
 * @brief  Interface to class PnmImage.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_PNM_IMAGE_H
#define CNGICUVC_COMMON_PNM_IMAGE_H


//#include <logger/logger.h>

#include <iosfwd>
#include <cstdio>
#include <string>
#include <vector>


namespace cngicuvc
{
namespace common
{


/**
 * @brief  Representation of a PNM image.
 *
 * This class is for internal use of class Yait only.
 */
class PnmImage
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
		,BAD_STREAM         = -3        ///< stream is not operational
		,NO_DATA            = -4        ///< no data to save
		,FILE_TOO_SMALL     = -5        ///< file to small to contain a valid PNM image
		,INVALID_HEADER     = -6        ///< invalid PNM header
		,UNSUPPORTED_FORMAT = -7        ///< subformat not supported
//		,CODEC_ERROR        = -8        ///< error from PNM codec
//		,CODEC_WARNINGS     = -9        ///< PNM codec reported warnings
	};

public:
	/**
	 * @brief  Create a new instance of this class.
	 */
	PnmImage();

	/**
	 * @brief  Destroy this instance.
	 *
	 * The image data in @a mData is only free()d if it is @em owned
	 * by this instance.
	 */
	~PnmImage();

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
	 * This can currently only be 1 or 3. If no image has been
	 * loaded, 0 is returned.
	 *
	 * @return number of color channels
	 */
	unsigned getNumChannels() const;

	/**
	 * @brief  Return width of one image scanline.
	 *
	 * This is usually the same as <tt>getWidth() * getNumChannels()</tt>,
	 * unless special circumstances apply.
	 *
	 * return width step in pixels
	 */
	unsigned getWidthStep() const;

	/**
	 * @brief  Return number of comments available in this image.
	 *
	 * A PNM image can contain an arbitrary number of comments.
	 * Each of these comments is a text line (in unspecified encoding;
	 * usually ASCII is assumed) that is stored in the header of
	 * the PNM file.
	 *
	 * @return number of comment lines
	 */
	unsigned getNumComments() const;

	/**
	 * @brief  Return specified comment text.
	 *
	 * While a comment text in the PNM file is started with a '#'
	 * character, this is stripped when returned with this method.
	 * Otherwise, the returned string is copied verbatim (in the
	 * system's default encoding) from the PNM header.
	 *
	 * @param  num  index
	 * @return comment text line
	 */
	std::string getComment(unsigned num) const;

	// Modifiers.

	/**
	 * @brief  Add a text line to the comments list.
	 *
	 * This text line will then be stored into the PNM header
	 * when calling save().
	 *
	 * @param  text  text line
	 */
	void addCommentText(const std::string& text);

	/**
	 * @brief  Clear all currently accumulated comments.
	 */
	void clearCommentTexts();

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
	 * @brief  Save PNM image to specified file.
	 * @param  filename  filename of target file
	 * @return 0 for success, <0 on error (see eReturnValue)
	 */
	int save(const char* filename) const;

	/**
	 * @brief  Save PNM image to specified stream.
	 * @param  stream  target stream
	 * @return 0 for success, <0 on error (see eReturnValue)
	 */
	int save(std::ostream& stream) const;

	/**
	 * @brief  Save PNM image to specified FILE pointer.
	 * @param  out  FILE target
	 * @return 0 for success, <0 on error (see eReturnValue)
	 */
	int save(FILE* out) const;

	/**
	 * @brief  Load PNM image from specified file.
	 * @param  filename  filename of source file
	 * @return 0 for success, <0 on error (see eReturnValue)
	 */
	int load(const char* filename);

private:
	PnmImage(const PnmImage&);  // not implemented
	PnmImage& operator=(const PnmImage&);  // not implemented

private:
	//Logger_t* mLog;
	bool mDataOwned;
	unsigned char* mData;
	unsigned mWidth;
	unsigned mHeight;
	unsigned mChannels;
	unsigned mWidthStep;
	std::vector<std::string> mCommentTexts;
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_PNM_IMAGE_H
