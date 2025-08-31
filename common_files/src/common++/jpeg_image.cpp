/**
 * @file
 * @brief  Implementation of class JpegImage.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

// TODO:
// - "Premature end of JPEG file" error with bigDolphins.JPG

#include <common++/jpeg_image.h>

#include <cstdlib>      // needed for including <jpeglib.h>
#include <cstdio>       // needed for including <jpeglib.h>
#include <jpeglib.h>
#include <csetjmp>
#include <cassert>


namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

/*
 * NOTE: the field 'struct jpeg_error_mgr pub' must be the entry of this struct,
 *       so that its address is the same as that of the whole struct.
 *       This property is needed inside the error handler functions.
 */
struct my_error_mgr
{
	struct jpeg_error_mgr pub;      // standard JPEG error manager

	// Additional data following.
	jmp_buf setjmp_buffer;          // for recovering from JPEG errors
};

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

static void my_error_exit(j_common_ptr cinfo)
{
	// cinfo->err really points to a my_error_mgr struct, so coerce pointer.
	my_error_mgr* myerr = reinterpret_cast<my_error_mgr*>(cinfo->err);

	// Always display the message.
	// We could postpone this until after returning, if we chose.
	(*cinfo->err->output_message)(cinfo);

	// Return control to the setjmp point.
	longjmp(myerr->setjmp_buffer, 1);
}

static void my_error_output(j_common_ptr cinfo)
{
	char buffer[JMSG_LENGTH_MAX];

	// Create the message.
	(*cinfo->err->format_message)(cinfo, buffer);

	// Output message.
	//Logger_t* l = logx_get_logger("common++.JpegImage.Jpeg");
	//logx(l, LOG_ERROR, "%s\n", buffer);
}

// Swap color channels from raw pixel data.
// This is needed for converting from RGB to BGR.
static void swapChannels(unsigned char* data, unsigned width, unsigned height, unsigned channels, unsigned widthStep, unsigned int c1, unsigned int c2)
{
	if (c1 >= channels || c2 >= channels)
		return;

	unsigned char* row = data;
	for (unsigned y = 0; y < height; ++y) {
		unsigned char* dat = row;
		for (unsigned x = 0; x < width; ++x) {
			unsigned char tmpD = dat[c1];
			dat[c1] = dat[c2];
			dat[c2] = tmpD;
			dat += channels;
		}
		row += widthStep/sizeof(unsigned char);
	}
}

/*------------------------------------------------------------------------*
 *  class methods                                                         *
 *------------------------------------------------------------------------*/

JpegImage::JpegImage()
	//: mLog(logx_get_logger("common++.JpegImage"))
	: mDataOwned(true)
	, mData(0)
	, mWidth(0)
	, mHeight(0)
	, mChannels(0)
	, mWidthStep(0)
	, mMarkers()
	, mApp1Marker(0)
	, mComMarker(0)
{
}

JpegImage::~JpegImage()
{
	delete mComMarker;
	delete mApp1Marker;
	if (mDataOwned)
		delete[] mData;
}

unsigned JpegImage::getWidth() const
{
	return mWidth;
}

unsigned JpegImage::getHeight() const
{
	return mHeight;
}

unsigned JpegImage::getNumChannels() const
{
	return mChannels;
}

unsigned JpegImage::getWidthStep() const
{
	return mWidthStep;
}

int JpegImage::insinuateData(unsigned char* data, unsigned width, unsigned height, unsigned channels, unsigned widthStep)
{
	if (mDataOwned)
		delete[] mData;

	mDataOwned = false;
	mData = data;
	mWidth = width;
	mHeight = height;
	mChannels = channels;
	mWidthStep = widthStep;
	return 0;
}

int JpegImage::save(const char* filename, int quality) const
{
	if (mData == 0) {
		//logx(mLog, LOG_ERROR, "No data to save.\n");
		return NO_DATA;
	}

	FILE *dataFile = fopen(filename, "wb");
	if (dataFile == NULL) {
		//logx(mLog, LOG_ERROR, "Failed to open file '%s' for writing.\n", filename);
		return FILE_INACCESSIBLE;
	}

	const int ret = save(dataFile, quality);

	fclose(dataFile);

	return ret;
}

// Currently not supported.
// int JpegImage::save(ostream& stream, int quality) const
// {
// }

int JpegImage::save(FILE* dataFile, int quality) const
{
	if (mData == 0) {
		//logx(mLog, LOG_ERROR, "No data to save.\n");
		return NO_DATA;
	}

	// Must setup error handler first, in case the initialization fails.
	struct jpeg_compress_struct cjpeg;
	// I'm using custom error handlers:
	// - for error_exit() because the default one calls exit() upon any error
	// - for output_message() because I want to print with my log system
	struct my_error_mgr jerr;
	cjpeg.err = jpeg_std_error(&jerr.pub);
//	jerr.pub.trace_level = 3;
	jerr.pub.error_exit = my_error_exit;
	jerr.pub.output_message = my_error_output;
//	jerr.pub.emit_message =  // decide whether to emit a trace or warning message
//	jerr.pub.format_message =  // format a message string for the most recent JPEG error or message
	// Establish the setjmp return context for my_error_exit to use.
	if (setjmp(jerr.setjmp_buffer)) {
		// If we get here, the JPEG code has signaled an error.
		// We need to clean up the JPEG object and return.
		//logx(mLog, LOG_INFO, "Cleaning up after JPEG encoding error.\n");
		jpeg_destroy_compress(&cjpeg);
		return CODEC_ERROR;
	}


	// Initialize JPEG compression object.
	jpeg_create_compress(&cjpeg);
	// Set destination stream.
	jpeg_stdio_dest(&cjpeg, dataFile);


	// Set parameters for compression.
	cjpeg.image_width = mWidth;
//	cjpeg.image_width = 1 << 30;   // induce some error
	cjpeg.image_height = mHeight;
	cjpeg.input_components = mChannels;
	if (mChannels == 1) {
		// Source image is in gray color space.
		cjpeg.in_color_space = JCS_GRAYSCALE;
	} else {
		// Source image is in RGB color space.
		cjpeg.in_color_space = JCS_RGB;
	}
	// Let the library set default compression parameters.
	// These depend on 'in_color_space', so must have that set by now.
	// This also sets write_JFIF_header if YCbCr or grayscale has been
	// selected as (output) color space.
	jpeg_set_defaults(&cjpeg);

	// Overwrite some of the defaults.
	// An EXIF file is not a JFIF, so if an APP1 marker is present,
	// we disable JFIF header generation.
	if (mApp1Marker != 0) {
		cjpeg.write_JFIF_header = false;
	} else {
		//cjpeg.write_JFIF_header = TRUE;       // is already default
		//cjpeg.JFIF_major_version =...
		//cjpeg.JFIF_minor_version = 2;
	}
	cjpeg.dct_method = JDCT_FASTEST;                // don't care so much about quality
	jpeg_set_quality(&cjpeg, quality, true);        // (third parameter restricts to baseline-JPEG)


	// Start compressor.
	jpeg_start_compress(&cjpeg, true);              // (second parameter ensures complete datastream)


	//
	// Add markers.
	// (jpeg_write_marker() must be called after jpeg_start_compress() and before
	//  first call to jpeg_write_scanlines() or jpeg_write_raw_data())
	// The order shall be:
	// 1. APP0 (if JFIF, non-EXIF)
	// 2. APP14 (if RGB output, non-JFIF)
	// 3. APP1 (if EXIF)
	// ...the rest, in unspecified order
	// The size of a marker segment shall not exceed 64 KiB (according to the JPEG standard).

	// Add APP1 (EXIF) marker.
	if (mApp1Marker != 0) {
		jpeg_write_marker(&cjpeg, JPEG_APP0+1, mApp1Marker->getData(), mApp1Marker->getSize());
	}

	// Add remaining markers here, according to addMarker() calls.
	for (std::vector<JpegMarker>::const_iterator it = mMarkers.begin(); it != mMarkers.end(); ++it) {
		const JpegMarker& marker = *it;
		// Basically, we allow arbitrary marker types, just like libjpeg,
		// albeit using non-standard ones is discouraged.
		const int type = static_cast<int>(marker.getType());
		jpeg_write_marker(&cjpeg, type, marker.getData(), marker.getSize());
	}

	// Add JPEG COMMENT (must be after EXIF's APP1 header)
	if (mComMarker != 0) {
		jpeg_write_marker(&cjpeg, JPEG_COM, mComMarker->getData(), mComMarker->getSize());
	}


	//
	// Compress and add image data.
	//
	unsigned char *line = static_cast<unsigned char*>(alloca(mWidth * mChannels));
	JSAMPROW row_ptr[1];
	row_ptr[0] = static_cast<JSAMPLE*>(line);
	const unsigned line_width = mWidth * mChannels;
	const unsigned char* d = mData;
	unsigned step = mWidthStep / sizeof(unsigned char);
	for (unsigned y = 0; y < mHeight; ++y) {
		if (mChannels == 1) {
			row_ptr[0] = (JSAMPLE *)d;
		} else {
			// Yait keeps the data in BGR format; must reverse it to RGB here
			for (unsigned x = 0; x < line_width; x += mChannels) {
				line[x]   = d[x+2];
				line[x+1] = d[x+1];
				line[x+2] = d[x];
			}
		}
		jpeg_write_scanlines(&cjpeg, row_ptr, 1);
		d += step;
	}

	// TODO: Would like to fetch EXIF header again to write compression ratio.
	//       (doesn't work yet - where do I get the raw data ptr?)
	//GV_AddExifData(jpeg_raw_data, raw_size);

	jpeg_finish_compress(&cjpeg);
	jpeg_destroy_compress(&cjpeg);

	if (jerr.pub.num_warnings != 0) {
		//logx(mLog, LOG_WARN, "Got %ld JPEG warnings during compression.\n", jerr.pub.num_warnings);
	}

	return 0;
}

int JpegImage::load(const char* filename)
{
//	logx(mLog, LOG_INFO, "Opening file '%s' for reading...\n", filename);

	FILE* dataFile = fopen(filename, "rb");
	if (dataFile == NULL) {
		//logx(mLog, LOG_ERROR, "Failed to open file '%s' for reading.\n", filename);
		return FILE_INACCESSIBLE;
	}

	// Must setup error handler first, in case the initialization fails.
	struct jpeg_decompress_struct cinfo;
	// I'm using custom error handlers:
	// - for error_exit() because the default one calls exit() upon any error
	// - for output_message() because I want to print with my log system
	struct my_error_mgr jerr;
	cinfo.err = jpeg_std_error(&jerr.pub);
//	jerr.pub.trace_level = 3;
	jerr.pub.error_exit = my_error_exit;
	jerr.pub.output_message = my_error_output;
//	jerr.pub.emit_message =  // decide whether to emit a trace or warning message
//	jerr.pub.format_message =  // format a message string for the most recent JPEG error or message
	// Establish the setjmp return context for my_error_exit to use.
	if (setjmp(jerr.setjmp_buffer)) {
		// If we get here, the JPEG code has signaled an error.
		// We need to clean up the JPEG object and return.
		//logx(mLog, LOG_INFO, "Cleaning up after JPEG decoding error.\n");
		jpeg_destroy_decompress(&cinfo);
		fclose(dataFile);
		return CODEC_ERROR;
	}


	// Initialize JPEG decompressor.
	jpeg_create_decompress(&cinfo);
	// Set source stream.
	jpeg_stdio_src(&cinfo, dataFile);


	// Let JPEG decompressor store APP1 segment (which contains EXIF data).
	const unsigned int maxMarkerLength = 65535;
	jpeg_save_markers(&cinfo, JPEG_APP0+1, maxMarkerLength);

	// Store comment marker as well.
	jpeg_save_markers(&cinfo, JPEG_COM, maxMarkerLength);


	jpeg_read_header(&cinfo, true);


	// Now that the header has been parsed, can access the stored markers.
	jpeg_saved_marker_ptr marker = cinfo.marker_list;
	while (marker != 0) {
		const JpegMarker::Type type = (JpegMarker::Type)marker->marker;
		switch (type) {
		case JpegMarker::COM:
			mComMarker = new JpegMarker(type, marker->data, marker->data_length);
			break;
		case JpegMarker::APP1:
			mApp1Marker = new JpegMarker(type, marker->data, marker->data_length);
			break;
		default: {
			JpegMarker m(type, marker->data, marker->data_length);
			mMarkers.push_back(m);
			} break;
		}

		marker = marker->next;
	}


	// Start decompressor.
	(void)jpeg_start_decompress(&cinfo);


	unsigned channels;      // physical row width in output buffer
	if (cinfo.output_components == 3 || cinfo.output_components == 4) {
		channels = 3;
	} else if (cinfo.output_components == 1) {
		channels = 1;
	} else {
		//logx(mLog, LOG_ERROR, "Unsupported color depth in file '%s'.\n", filename);
		//jpeg_abort();   // if I want to reuse the decompression object
		jpeg_destroy_decompress(&cinfo);
		fclose(dataFile);
		return UNSUPPORTED_FORMAT;
	}
	const unsigned width = cinfo.output_width;
	const unsigned height = cinfo.output_height;

//	logx(mLog, LOG_INFO, "w,h,c = %u,%u,%u\n", width, height, cinfo.output_components);

	unsigned char* newData = new unsigned char[width * height * channels];
	mWidth = width;
	mHeight = height;
	mChannels = channels;
	mWidthStep = width * mChannels;
	if (mDataOwned && mData)
		delete[] mData;
	mData = newData;
	mDataOwned = true;

	unsigned char* data = mData;
	const unsigned row_stride = cinfo.output_width * cinfo.output_components;
	assert(row_stride == mChannels * mWidth);
//	JSAMPARRAY buffer = (*cinfo.mem->alloc_sarray)(reinterpret_cast<j_common_ptr>(&cinfo), JPOOL_IMAGE, row_stride, 1);
	while (cinfo.output_scanline < cinfo.output_height) {
//		// Original, with copies:
//		(void)jpeg_read_scanlines(&cinfo, buffer, 1);
//		memcpy(data, buffer[0], row_stride);
//		data += row_stride;

		// Zero-copy reading of scanlines.
		JSAMPROW linep = data;
		jpeg_read_scanlines(&cinfo, &linep, 1);
		data += row_stride;

		// Transformation of JPEG's RGB to our BGR is done further below.
	}

	jpeg_finish_decompress(&cinfo);
	jpeg_destroy_decompress(&cinfo);

	fclose(dataFile);

	if (jerr.pub.num_warnings != 0) {
		// Can this really happen - most warnings reported this way would lead to CODEC_ERROR above, no?
		//logx(mLog, LOG_WARN, "Got %ld JPEG warnings upon decompressing '%s'.\n", jerr.pub.num_warnings, filename);
		return CODEC_WARNINGS;
	}
	if (mChannels == 3) {
		// The JPEG contained its image data in RGB format, but we need BGR for Yait compatibility.
		swapChannels(mData, mWidth, mHeight, mChannels, mWidthStep, 0, 2);  // RGB to BGR
	}

	return 0;
}

void JpegImage::addMarker(const JpegMarker& marker)
{
	//logx(mLog, LOG_INFO, "Adding %u bytes JPEG marker type %02x.\n", marker.getSize(), marker.getType());
	switch (marker.getType()) {
	case JpegMarker::COM: {
		JpegMarker* m = new JpegMarker(marker);
		delete mComMarker;
		mComMarker = m;
		} break;
	case JpegMarker::APP1: {
		JpegMarker* m = new JpegMarker(marker);
		delete mApp1Marker;
		mApp1Marker = m;
		} break;
//	case JpegMarker::APP0:
//		logx(mLog, LOG_WARN, "Cannot add APP0 marker - it is generated automatically.\n");
//		break;
//	case JpegMarker::APP14:
//		logx(mLog, LOG_WARN, "Cannot add APP14 marker - it is generated automatically.\n");
//		break;
	default:
		mMarkers.push_back(marker);
		break;
	}
}

bool JpegImage::hasMarker(JpegMarker::Type type) const
{
	switch (type) {
	case JpegMarker::COM:
		return (mComMarker != 0);
	case JpegMarker::APP1:
		return (mApp1Marker != 0);
	default:
		assert(!"not yet supported");
		break;
	}
	return false;
}

JpegMarker JpegImage::getMarker(JpegMarker::Type type) const
{
	switch (type) {
	case JpegMarker::COM:
		return JpegMarker(*mComMarker);
	case JpegMarker::APP1:
		return JpegMarker(*mApp1Marker);
	default:
		assert(!"not yet supported");
		break;
	}
	throw std::invalid_argument("JpegImage::getMarker");
}


}  // namespace common
}  // namespace cngicuvc
