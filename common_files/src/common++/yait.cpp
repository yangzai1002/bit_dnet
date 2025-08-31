/**
 * @file
 * @brief  Implementation of classes Yait, YaitFloat, and YaitDouble.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common++/yait.h>
#include <common++/yait_annotation_time_stamp.h>
#include <common++/jpeg_image.h>
#include <common++/pnm_image.h>
#include <common++/png_image.h>
//#include "exif_writer.h"
//#include "exif_reader.h"
#include <common++/stl_helper.h>
#include <common++/dso.h>
//#include "stream_fileno.h"              // for dirty fileno() hack
#include <common++/safe_cast.h>

#include <memory>
#include <functional>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <boost/algorithm/string/trim.hpp>
#include <ext/stdio_filebuf.h>          // for __gnu_cxx::stdio_filebuf
#include <string>
#include <cstdio>
#include <cstdlib>
#include <setjmp.h>
extern "C" {
#include <jpeglib.h>
}

#ifdef _MSC_VER
#define snprintf _snprintf
#endif

using namespace std;


namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 * local definitions                                                      *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 * static data members                                                    *
 *------------------------------------------------------------------------*/

template <typename DataType>
bool YaitBase<DataType>::mSaveAnnotations = false;

template <typename DataType>
bool YaitBase<DataType>::mSaveInitialized = false;

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*/
/* class YaitBase                                                         */
/*------------------------------------------------------------------------*/

template <typename DataType>
YaitBase<DataType>::YaitBase()
	: mWidth(0)
	, mHeight(0)
	, mChannels(0)
	, mWidthStep(0)
	, mData(0)
{
}

template <typename DataType>
YaitBase<DataType>::YaitBase(size_t width, size_t height, size_t channels, size_t widthStep)
	: mWidth(0)
	, mHeight(0)
	, mChannels(0)
	, mWidthStep(0)
	, mData(0)
{
	setSize(width, height, channels, widthStep);
}

template <typename DataType>
YaitBase<DataType>::~YaitBase()
{
	clearAll();
}

template <typename DataType>
DataType *YaitBase<DataType>::getData()
{
	return mData;
}

template <typename DataType>
const DataType *YaitBase<DataType>::getConstData() const
{
	return const_cast<const DataType*>(mData);
}

template <typename DataType>
size_t YaitBase<DataType>::getWidth() const
{
	return mWidth;
}

template <typename DataType>
size_t YaitBase<DataType>::getHeight() const
{
	return mHeight;
}

template <typename DataType>
size_t YaitBase<DataType>::getChannels() const
{
	return mChannels;
}

template <typename DataType>
size_t YaitBase<DataType>::getWidthStep() const
{
	return mWidthStep;
}

template <typename DataType>
size_t YaitBase<DataType>::getStep() const
{
	return mWidthStep/sizeof(DataType);
}

template <typename DataType>
YaitAnnotations &YaitBase<DataType>::getAnnotations()
{
	return mAnnotations;
}

template <typename DataType>
const YaitAnnotations &YaitBase<DataType>::getAnnotations() const
{
	return mAnnotations;
}

template <typename DataType>
std::auto_ptr<YaitAnnotations> YaitBase<DataType>::getAnnotationsOfType(YaitAnnotation::eType type) const
{
	std::auto_ptr<YaitAnnotations> ret(new YaitAnnotations);
	remove_copy_if(mAnnotations.begin(), mAnnotations.end(), back_inserter(*ret),
	               not1(bind2nd(YaitAnnotation::isAnnotationOfType(), type)));
	return ret;
}

template <typename DataType>
YaitAnnotation *YaitBase<DataType>::getFirstAnnotationOfType(YaitAnnotation::eType type)
{
	YaitAnnotations::iterator pos = find_if(mAnnotations.begin(), mAnnotations.end(), bind2nd(YaitAnnotation::isAnnotationOfType(), type));
	if (pos == mAnnotations.end())
		return NULL;
	return *pos;
}

template <typename DataType>
const YaitAnnotation *YaitBase<DataType>::getFirstAnnotationOfType(YaitAnnotation::eType type) const
{
	YaitAnnotations::const_iterator pos = find_if(mAnnotations.begin(), mAnnotations.end(), bind2nd(YaitAnnotation::isAnnotationOfType(), type));
	if (pos == mAnnotations.end())
		return NULL;
	return *pos;
}

template <typename DataType>
bool YaitBase<DataType>::setSize(size_t width, size_t height, size_t channels, size_t widthStep)
{
	clearData();

	if (widthStep < width*sizeof(DataType)*channels)
		widthStep = width*sizeof(DataType)*channels;

	if (widthStep*height > 0) {
		try {
			mData = new DataType[widthStep/sizeof(DataType)*height];
		} catch (bad_alloc) {
			mData = 0;
			return false;
		}
		mWidth = width;
		mHeight = height;
		mChannels = channels;
		mWidthStep = widthStep;
	}
	return true;
}

template <typename DataType>
void YaitBase<DataType>::setData(DataType *data, size_t width, size_t height, size_t channels, size_t widthStep)
{
	delete[] mData;
	mData = data;
	mWidth = width;
	mHeight = height;
	mChannels = channels;
	mWidthStep = widthStep;
}

template <typename DataType>
bool YaitBase<DataType>::copyData(const DataType *data,
	                               size_t width, size_t height,
	                               size_t channels, size_t widthStep)
{
	if (widthStep < width*sizeof(DataType)*channels)
		widthStep = width*sizeof(DataType)*channels;

	if (!setSize(width, height, channels, widthStep))
		return false;
	memcpy(mData, data, widthStep*height);
	return true;
}

template <typename DataType>
DataType *YaitBase<DataType>::releaseData()
{
	DataType *ret = mData;
	mData = 0;
	clearData();
	return ret;
}

template <typename DataType>
void YaitBase<DataType>::clearData()
{
	delete[] mData;
	mData = 0;
	mWidth = 0;
	mHeight = 0;
	mChannels = 0;
	mWidthStep = 0;
}

template <typename DataType>
void YaitBase<DataType>::clearAnnotations()
{
	for_each(mAnnotations.begin(), mAnnotations.end(), Deleter<YaitAnnotation>());
	mAnnotations.clear();
}

template <typename DataType>
void YaitBase<DataType>::clearAll()
{
	clearData();
	clearAnnotations();
}

template <typename DataType>
void YaitBase<DataType>::setSaveAnnotations(bool yesNo)
{
	// THIS IS STILL UNFINISHED - DO NOT USE.
	if (!mSaveInitialized) {
		mSaveInitialized = true;
	}
	mSaveAnnotations = yesNo;
}

// changes data ordering in each pixel by swapping two channels. Does nothing if c1 or c2 out of range.
template <typename DataType>
void YaitBase<DataType>::swapChannels(unsigned int c1, unsigned int c2)
{
	if (c1>=mChannels || c2>=mChannels)
		return;

	DataType *row = mData;
	DataType *dat;
	DataType tmpD;
	for (size_t y = 0; y < mHeight; ++y) {
		dat = row;
		for (size_t x = 0; x < mWidth; ++x, dat += mChannels) {
			tmpD = dat[c1];
			dat[c1] = dat[c2];
			dat[c2] = tmpD;
		}
		row += mWidthStep/sizeof(DataType);
	}
}

template <typename DataType>
const char *YaitBase<DataType>::getErrorString(YaitErrorReturn ret)
{
	switch(ret) {
	case YAIT_OK:                   return "YAIT_OK";
	case YAIT_FILE_BAD_ERROR:       return "YAIT_FILE_BAD_ERROR";
	case YAIT_FILE_TOO_SMALL_ERROR: return "YAIT_FILE_TOO_SMALL_ERROR";
	case YAIT_UNSUPPORTED_ERROR:    return "YAIT_UNSUPPORTED_ERROR";
	case YAIT_ALLOCATION_ERROR:     return "YAIT_ALLOCATION_ERROR";
	case YAIT_UNKNOWN_HEADER_ERROR: return "YAIT_UNKNOWN_HEADER_ERROR";
	case YAIT_JPEG_ERROR:           return "YAIT_JPEG_ERROR";
	case YAIT_CONVERSION_ERROR:     return "YAIT_CONVERSION_ERROR";
	default:
		break;
	}
	return "";
}

template <typename DataType>
YaitBase<DataType>::iterator<DataType> YaitBase<DataType>::begin()
{
	return iterator<>(*this);
}

template <typename DataType>
YaitBase<DataType>::iterator<> YaitBase<DataType>::begin(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight)
{
	return iterator<>(*this, bbX, bbY, bbWidth, bbHeight);
}

template <typename DataType>
YaitBase<DataType>::iterator<> YaitBase<DataType>::end()
{
	return iterator<>(*this).end();
}

template <typename DataType>
YaitBase<DataType>::iterator<> YaitBase<DataType>::end(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight)
{
	return iterator<>(*this, bbX, bbY, bbWidth, bbHeight).end();
}

template <typename DataType>
YaitBase<DataType>::const_iterator<DataType> YaitBase<DataType>::begin() const
{
	return const_iterator<>(*this);
}

template <typename DataType>
YaitBase<DataType>::const_iterator<> YaitBase<DataType>::begin(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight) const
{
	return const_iterator<>(*this, bbX, bbY, bbWidth, bbHeight);
}

template <typename DataType>
YaitBase<DataType>::const_iterator<> YaitBase<DataType>::end() const
{
	return const_iterator<>(*this).end();
}

template <typename DataType>
YaitBase<DataType>::const_iterator<> YaitBase<DataType>::end(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight) const
{
	return const_iterator<>(*this, bbX, bbY, bbWidth, bbHeight).end();
}

/*------------------------------------------------------------------------*/
/* class Yait                                                             */
/*------------------------------------------------------------------------*/

//make sure the base class is fully instantianted
template class YaitBase<unsigned char>;


Yait &Yait::operator=(const Yait &toCopy)
{
	if (&toCopy == this)
		return *this;

	if (setSize(toCopy)) {
		memcpy(mData, toCopy.mData, mWidthStep*mHeight);
	}

	clearAnnotations();
	for (YaitAnnotations::const_iterator it = toCopy.mAnnotations.begin(); it != toCopy.mAnnotations.end(); ++it) {
		mAnnotations.push_back((*it)->clone().release());
	}

	return *this;
}

#if 0
static bool extractRWHeader(const string &comment, string *resultHeader)
{
	const string headerHeader("cngicuvc Header [");
	string::size_type headerPos = comment.find(headerHeader);
	if (headerPos == string::npos)
		return false;

	headerPos += headerHeader.size();
	string::size_type bracketPos = headerPos-1;
	do {
		bracketPos = comment.find(']', bracketPos+1);
	} while (bracketPos != string::npos && comment[bracketPos-1] == '\\');

	if (bracketPos != string::npos) {
		*resultHeader = comment.substr(headerPos, bracketPos-headerPos);
		return true;
	}

	return false;
}

static bool extractKeyValuePair(string::size_type startPos, const string &header, string *key, string *value, string::size_type *nextPos)
{
	string::size_type eqPos = header.find('=',startPos);
	if (eqPos == string::npos)
		return false;

	// Possibly found a key = value pair.
	*key = header.substr(startPos, eqPos-startPos);
	boost::algorithm::trim_right(*key);
	boost::algorithm::trim_left(*key);
	string::size_type valEndPos = eqPos;
	do {
		valEndPos = header.find(';',valEndPos+1);
	} while(valEndPos != string::npos && header[valEndPos-1] == '\\');
	*nextPos = valEndPos;
	if (valEndPos != string::npos) {
		*value = header.substr(eqPos+1, valEndPos-(eqPos+1));
		++(*nextPos);
	} else
		*value = header.substr(eqPos+1);
	boost::algorithm::trim_left(*value);       // right-hand side already trimmed

	return true;
}
#endif

/*
 * Only images of depth 1 or 3 are supported. No annotations are read, yet. All annotations are cleared.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn Yait::load(const char *filename)
{
	ifstream file(filename, ifstream::in | ifstream::binary);
	if (!file || file.bad()) {
		return YAIT_FILE_BAD_ERROR;
	}

	// Read header.
	char str_buffer[2];
	file.read(&str_buffer[0], 2);
	const std::streamsize numRead = file.gcount();
	if (numRead < 2)
		return YAIT_FILE_TOO_SMALL_ERROR;
	file.close();

	clearAll();

	if (str_buffer[0] == 'P') {
		// ----------- assuming pnm header

		PnmImage pnm;
		const int ret = pnm.load(filename);
		if (ret != 0) {
			return YAIT_CONVERSION_ERROR;
		}

		// Steal data from PnmImage instance. Fortunately, it has the same type (unsigned char*),
		// and the same layout (BGR), so no copying is needed.
		setData(pnm.mData, pnm.getWidth(), pnm.getHeight(), pnm.getNumChannels(), pnm.getWidthStep());
		// Since I've also "stolen" its data buffer, make sure that PnmImage does not want to free it.
		pnm.mDataOwned = false;

		// Now analyze PNM comments and see if there are any cngicuvc annotations present.
		for (unsigned int i = 0; i < pnm.getNumComments(); ++i) {
			string line = pnm.getComment(i);
			boost::algorithm::trim(line);
			if (line.length() == 0)
				continue;
			//fprintf(stderr, "%d: %s\n", i, line.c_str());

			const string::size_type eqPos = line.find('=');
			if (eqPos != string::npos) {
				// Possibly found a key = value pair.
				string key = line.substr(0, eqPos);
				boost::algorithm::trim_right(key);      // left-hand side already trimmed
				string val = line.substr(eqPos+1);
				boost::algorithm::trim_left(val);       // right-hand side already trimmed
				//fprintf(stderr, "key = '%s', value = '%s'\n", key.c_str(), val.c_str());

				// Now look for known keys.
				if (key == "timestamp.timestamp") {
					if (!val.empty()) {
						//fprintf(stderr, "non-empty timestamp\n");
						char *endptr;
						const timestamp_t timestamp = strtoll(val.c_str(), &endptr, 0);
						if (endptr != val.c_str())
							mAnnotations.push_back(new YaitAnnotationTimeStamp(timestamp));
					}
				}
			}
		}

	} else if (str_buffer[0] == (char)0xff && str_buffer[1] == (char)0xd8) {
		// -----------  assuming jpeg header

		JpegImage jpg;
		const int ret = jpg.load(filename);
		if (ret != 0) {
			return YAIT_CONVERSION_ERROR;
		}

		// Steal data from JpegImage instance. Fortunately, it has the same type (unsigned char*),
		// and the same layout (BGR), so no copying is needed.
		setData(jpg.mData, jpg.getWidth(), jpg.getHeight(), jpg.getNumChannels(), jpg.getWidthStep());
		// Since I've also "stolen" its data buffer, make sure that JpegImage does not want to free it.
		jpg.mDataOwned = false;

#if 0
// This is deactivated until we can use exif maker notes
		// Now analyze comments and see if there are any cngicuvc annotations present.
		if (jpg.hasMarker(JpegMarker::COM)) {
			JpegMarker jpgComment = jpg.getMarker(JpegMarker::COM);
			string comment((const char *)jpgComment.getData(), jpgComment.getSize());
			string header;
			if (extractRWHeader(comment, &header)) {
				string::size_type pos = 0;
				string key;
				string val;
				while (pos != string::npos) {
					if (extractKeyValuePair(pos, header, &key, &val, &pos)) {
						//fprintf(stderr, "key = '%s', value = '%s'\n", key.c_str(), val.c_str());
						// Now look for known keys.
						if (key == "timestamp.timestamp") {
							if (!val.empty()) {
							//fprintf(stderr, "non-empty timestamp\n");
								char *endptr;
								const timestamp_t timestamp = strtoll(val.c_str(), &endptr, 0);
								if (endptr != val.c_str())
									mAnnotations.push_back(new YaitAnnotationTimeStamp(timestamp));
							}
						}
					}
				}
			}
		}
#endif

#if 0
		// Now convert JPEG meta data (if available) to YaitAnnotations.
		if (jpg.hasMarker(JpegMarker::APP1)) {
			JpegMarker exif = jpg.getMarker(JpegMarker::APP1);

			ExifReader reader;
			//reader.parse(exif.getData(), exif.getSize());
			reader.parseFromFile(filename);

			// Convert EXIF data to YaitAnnotations.
			printf("Maker from JPG-EXIF: %s\n", reader.getCameraMake().c_str());
			const timestamp_t ts = reader.getTimestamp();
			if (ts != 0) {
				// A timestamp of 0 is supposed to be invalid/undefined.
				printf("Timestamp from JPG-EXIF: %lld\n", ts);
				mAnnotations.push_back(new YaitAnnotationTimeStamp(ts));
			}
		}
#endif
	} else if (str_buffer[0] == (char)0x89 && str_buffer[1] == 'P') {
		// -----------  assuming png header

		PngImage png;
		const int ret = png.load(filename);
		if (ret != 0) {
			return YAIT_CONVERSION_ERROR;
		}

		// Steal data from PngImage instance. Fortunately, it has the same type (unsigned char*),
		// and the same layout (BGR), so no copying is needed.
		setData(png.mData, png.getWidth(), png.getHeight(), png.getNumChannels(), png.getWidthStep());
		// Since I've also "stolen" its data buffer, make sure that PngImage does not want to free it.
		png.mDataOwned = false;

#if 0
		// Now convert PNG meta data (if available) to YaitAnnotations.
		if (png.hasChunk(PngChunk::EXIF)) {
			PngChunk exif = png.getChunk(PngChunk::EXIF);

			ExifReader reader;
			//reader.parse(exif.getData(), exif.getSize());
			reader.parseFromFile(filename);

			// Convert EXIF data to YaitAnnotations.
			printf("Maker from PNG-EXIF: %s\n", reader.getCameraMake().c_str());
			const timestamp_t ts = reader.getTimestamp();
			if (ts != 0) {
				// A timestamp of 0 is supposed to be invalid/undefined.
				printf("Timestamp from PNG-EXIF: %lld\n", ts);
				mAnnotations.push_back(new YaitAnnotationTimeStamp(ts));
			}
		}
#endif
	} else {
		return YAIT_UNSUPPORTED_ERROR;
	}

	return YAIT_OK;
}

YaitErrorReturn Yait::saveAsPnm(ostream &stream) const
{
	PnmImage pnm;
	pnm.insinuateData(mData, safe_static_cast<unsigned int, size_t>(mWidth),
	                         safe_static_cast<unsigned int, size_t>(mHeight),
							       safe_static_cast<unsigned int, size_t>(mChannels),
							       safe_static_cast<unsigned int, size_t>(mWidthStep));

	// Add meta data.

	const YaitAnnotationTimeStamp *timestampAnn = static_cast<const YaitAnnotationTimeStamp*>(getFirstAnnotationOfType(YaitAnnotation::TIMESTAMP));
	if (timestampAnn) {
		ostringstream str;
		str << "timestamp.timestamp = " << timestampAnn->mTimeStamp;
		pnm.addCommentText(str.str());
	}

	const int ret = pnm.save(stream);
	if (ret != 0)
		return YAIT_CONVERSION_ERROR;
	return YAIT_OK;
}

#if 0
// Not supported, because it would leak memory.
YaitErrorReturn Yait::save(ostream &stream, YaitSaveAsType saveAs, int quality) const
{
	if (mChannels != 1 && mChannels != 3)
		return YAIT_UNSUPPORTED_ERROR; // unsupported depth

	switch (saveAs) {
	case YAIT_SAVE_AS_PNM:
		return saveAsPnm(stream);

	case YAIT_SAVE_AS_JPG: {
		if (!stream || stream.bad()) {
			return YAIT_FILE_BAD_ERROR;
		}

		// This method uses a +very+ dirty hack in order to obtain the file descriptor from 'stream'.
		// Uses fileno() template from "stream_fileno.h"
		int fd = fileno(stream);
		FILE *fp = fdopen(fd, "wb");
		// FIXME: this leaks memory; the fdopen() allocates memory with malloc(),
		//        which is never freed - and cannot, since fclose() on it would also
		//        close the underlying file descriptor as well as the stream

		YaitErrorReturn ret = save(fp, YAIT_SAVE_AS_JPG, quality);

		return ret;
		}
	}

	return YAIT_UNSUPPORTED_ERROR;  // unsupported format
}
#endif

/*
 * Only images of depth 1 or 3 are supported. On PNM, only some annotations are saved, yet. No EXIF is written, yet.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unsupported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimensions set to 0)
 */
YaitErrorReturn Yait::save(const char *filename, YaitSaveAsType saveAs, int quality) const
{
	if (mChannels != 1 && mChannels != 3)
		return YAIT_UNSUPPORTED_ERROR; // unsupported depth

	switch (saveAs) {
	case YAIT_SAVE_AS_PNM: {
		// Delegate to stream-based method.
		ofstream stream(filename, std::ios::out | std::ios::binary | std::ios::trunc);
		return saveAsPnm(stream);

		}
		break;

	case YAIT_SAVE_AS_JPG: {
		// Delegate to FILE*-based method.
		FILE* fp = fopen(filename, "wb");
		if (fp == NULL)
			return YAIT_FILE_BAD_ERROR;

		const YaitErrorReturn ret = save(fp, saveAs, quality);

		fclose(fp);

		if (ret != YAIT_OK)
			return ret;

		}
		break;

	case YAIT_SAVE_AS_PNG: {
		// Delegate to FILE*-based method.
		FILE* fp = fopen(filename, "wb");
		if (fp == NULL)
			return YAIT_FILE_BAD_ERROR;

		const YaitErrorReturn ret = save(fp, saveAs, quality);

		fclose(fp);

		if (ret != YAIT_OK)
			return ret;
		}
		break;
	}

	return YAIT_OK;
}

/*
 * Only images of depth 1 or 3 are supported. On PNM, only some annotations are saved, yet. No EXIF is written, yet.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unsupported depth or not yet implemented
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn Yait::save(FILE *dataFile, YaitSaveAsType saveAs, int quality) const
{
	// why check channels only now? shouldn't it be done when creating the image, not saving it?
	// No, it shouldn't. There is a broad variety of possible images depending on the intended use.
	// E.g. there could be gray or color images with alpha channel (depth 2 or 4) or even ones
	// with a lot more information per pixel like different classifications etc.
	// Visualizing these images is highly dependent on the information represented and should not
	// be done generically - especially bearing in mind that most file image formats cannot cope
	// with arbitrary dimensions.
	// Saving only 1 and 3 channel images is a good compromise. It should be acceptable for users
	// to convert the information they want to visualize to these standard formats but we do not
	// want to constrain the dimensions one can use for image analysis.
	if (mChannels != 1 && mChannels != 3)
		return YAIT_UNSUPPORTED_ERROR; // unsupported depth

	switch (saveAs) {
	case YAIT_SAVE_AS_PNM: {
		// Delegate to stream-based method.
		const std::ios_base::openmode omode = std::ios_base::out | std::ios_base::binary | std::ios::trunc;
		__gnu_cxx::stdio_filebuf<char>* streambuf = new __gnu_cxx::stdio_filebuf<char>(dataFile, omode);
		iostream *stream = new iostream(streambuf);
		const YaitErrorReturn ret = saveAsPnm(*stream);
		delete stream;
		delete streambuf;
		if (ret != YAIT_OK)
			return ret;

		}
		break;

	case YAIT_SAVE_AS_JPG: {
		JpegImage jpg;
		jpg.insinuateData(mData, safe_static_cast<unsigned int, size_t>(mWidth),
	                            safe_static_cast<unsigned int, size_t>(mHeight),
							          safe_static_cast<unsigned int, size_t>(mChannels),
							          safe_static_cast<unsigned int, size_t>(mWidthStep));

#if 0
		//
		// Add meta data.
		//

		// Convert YaitAnnotations to EXIF using an ExifWriter instance.
		ExifWriter writer;
		// Must set 'Make' entry to exactly "cngicuvc", so that
		// the MakerNote gets recognized by ExifReader.
		writer.setCameraMake("cngicuvc");
//		writer.setCameraModel("MOSRO");
//		writer.setSoftware("2.48xxx");
		//time_t tim = time(0);
		//boost::posix_time::ptime time = boost::posix_time::from_time_t(tim);
		//writer.setDateTimeOriginal(time);
		timeval tv;
		gettimeofday(&tv, 0);
		writer.setDateTimeOriginal(tv);
		auto_ptr<YaitAnnotations> anns(getAnnotationsOfType(YaitAnnotation::TIMESTAMP));
		if (!anns->empty())
			writer.setTimestamp(static_cast<YaitAnnotationTimeStamp*>(anns->front())->mTimeStamp);
//		writer.setJpegQuality(quality);
//		writer.setCameraType();
//		writer.setCameraNorm();
//		writer.setDetectionSoftware();
		writer.freeze();

		JpegMarker m(JpegMarker::APP1, writer.getRawData(), writer.getRawDataSize());
		jpg.addMarker(m);

//		const char comment[] = "Dies ist ein Kommentar";
//		JpegMarker m2(JpegMarker::COM, (const unsigned char*)comment, sizeof(comment));
//		jpg.addMarker(m2);

//		const char custom[] = "Custom marker";
//		JpegMarker m3((JpegMarker::Type)0xe5, (const unsigned char*)custom, sizeof(custom));
//		jpg.addMarker(m3);
#endif

#if 0
// This is deactivated until we can use exif maker notes
		// Build cngicuvc Header for comment
		ostringstream str;
		str << "cngicuvc Header [";
		const YaitAnnotationTimeStamp *timestampAnn = static_cast<const YaitAnnotationTimeStamp*>(getFirstAnnotationOfType(YaitAnnotation::TIMESTAMP));
		if (timestampAnn) {
			str << "timestamp.timestamp = " << timestampAnn->mTimeStamp;
		}
		str << "]";

		JpegMarker m2(JpegMarker::COM, (const unsigned char *)str.str().c_str(), str.str().size());
		jpg.addMarker(m2);
#endif

		const int ret = jpg.save(dataFile, quality);
		if (ret != 0)
			return YAIT_JPEG_ERROR;

		}
		break;

	case YAIT_SAVE_AS_PNG: {
		PngImage png;
		png.insinuateData(mData, safe_static_cast<unsigned int, size_t>(mWidth),
	                            safe_static_cast<unsigned int, size_t>(mHeight),
							          safe_static_cast<unsigned int, size_t>(mChannels),
							          safe_static_cast<unsigned int, size_t>(mWidthStep));

#if 0
		//
		// Add meta data.
		//

		// Convert YaitAnnotations to EXIF using an ExifWriter instance.
		ExifWriter exifWriter;
		// Must set 'Make' entry to exactly "cngicuvc", so that
		// the MakerNote gets recognized by ExifReader.
		exifWriter.setCameraMake("cngicuvc");
		//exifWriter.setCameraModel("MOSRO");
		//exifWriter.setSoftware("2.48xxx");
		timeval tv;
		gettimeofday(&tv, 0);
		exifWriter.setDateTimeOriginal(tv);

		auto_ptr<YaitAnnotations> anns(getAnnotationsOfType(YaitAnnotation::TIMESTAMP));
		if (!anns->empty())
			exifWriter.setTimestamp(static_cast<YaitAnnotationTimeStamp*>(anns->front())->mTimeStamp);
		exifWriter.freeze();

		PngChunk m(PngChunk::EXIF, exifWriter.getRawData(), exifWriter.getRawDataSize());
		png.addChunk(m);
#endif

		const int ret = png.save(dataFile);
		if (ret != 0)
			return YAIT_CONVERSION_ERROR;

		}
		break;
	}

	return YAIT_OK;
}

/*------------------------------------------------------------------------*/
/* class YaitUInt32                                                       */
/*------------------------------------------------------------------------*/

//make sure the base class is fully instantianted
template class YaitBase<uint32_t>;


YaitUInt32 &YaitUInt32::operator=(const YaitUInt32 &toCopy)
{
	if (&toCopy == this)
		return *this;

	if (setSize(toCopy)) {
		memcpy(mData, toCopy.mData, mWidthStep*mHeight);
	}

	clearAnnotations();
	for (YaitAnnotations::const_iterator it = toCopy.mAnnotations.begin(); it != toCopy.mAnnotations.end(); ++it){
		mAnnotations.push_back((*it)->clone().release());
	}

	return *this;
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are read, yet. All annotations are cleared.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitUInt32::load(const char *filename)
{
	clearAll();
	Yait img;
	YaitErrorReturn ret = img.load(filename);
	if (ret != 0)
		return ret;
	if (!convertYait(*this, img))
		return YAIT_CONVERSION_ERROR;
	return YAIT_OK;
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are saved, yet. No EXIF is written, yet.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitUInt32::save(const char *filename, YaitSaveAsType saveAs, int quality) const
{
	Yait img;
	if (!convertYait(img, *this))
		return YAIT_CONVERSION_ERROR;
	return img.save(filename, saveAs, quality);
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are saved, yet. No EXIF is written, yet.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitUInt32::save(FILE *dataFile, YaitSaveAsType saveAs, int quality) const
{
	Yait img;
	if (!convertYait(img, *this))
		return YAIT_CONVERSION_ERROR;
	return img.save(dataFile, saveAs, quality);
}

/*------------------------------------------------------------------------*/
/* class YaitFloat                                                        */
/*------------------------------------------------------------------------*/

//make sure the base class is fully instantianted
template class YaitBase<float>;


YaitFloat &YaitFloat::operator=(const YaitFloat &toCopy)
{
	if (&toCopy == this)
		return *this;

	if (setSize(toCopy)) {
		memcpy(mData, toCopy.mData, mWidthStep*mHeight);
	}

	clearAnnotations();
	for (YaitAnnotations::const_iterator it = toCopy.mAnnotations.begin(); it != toCopy.mAnnotations.end(); ++it){
		mAnnotations.push_back((*it)->clone().release());
	}

	return *this;
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are read, yet. All annotations are cleared.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitFloat::load(const char *filename)
{
	clearAll();
	Yait img;
	YaitErrorReturn ret = img.load(filename);
	if (ret != 0)
		return ret;
	if (!convertYait(*this, img))
		return YAIT_CONVERSION_ERROR;
	return YAIT_OK;
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are saved, yet. No EXIF is written, yet.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitFloat::save(const char *filename, YaitSaveAsType saveAs, int quality) const
{
	Yait img;
	if (!convertYait(img, *this))
		return YAIT_CONVERSION_ERROR;
	return img.save(filename, saveAs, quality);
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are saved, yet. No EXIF is written, yet.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitFloat::save(FILE *dataFile, YaitSaveAsType saveAs, int quality) const
{
	Yait img;
	if (!convertYait(img, *this))
		return YAIT_CONVERSION_ERROR;
	return img.save(dataFile, saveAs, quality);
}

/*------------------------------------------------------------------------*/
/* class YaitDouble                                                       */
/*------------------------------------------------------------------------*/

//make sure the base class is fully instantianted
template class YaitBase<double>;


YaitDouble &YaitDouble::operator=(const YaitDouble &toCopy)
{
	if (&toCopy == this)
		return *this;

	if (setSize(toCopy)) {
		memcpy(mData, toCopy.mData, mWidthStep*mHeight);
	}

	clearAnnotations();
	for (YaitAnnotations::const_iterator it = toCopy.mAnnotations.begin(); it != toCopy.mAnnotations.end(); ++it){
		mAnnotations.push_back((*it)->clone().release());
	}

	return *this;
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are read, yet. All annotations are cleared.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitDouble::load(const char *filename)
{
	clearAll();
	Yait img;
	YaitErrorReturn ret = img.load(filename);
	if (ret != 0)
		return ret;
	if (!convertYait(*this, img))
		return YAIT_CONVERSION_ERROR;
	return YAIT_OK;
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are saved, yet. No EXIF is written, yet.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitDouble::save(const char *filename, YaitSaveAsType saveAs, int quality) const
{
	Yait img;
	if (!convertYait(img, *this))
		return YAIT_CONVERSION_ERROR;
	return img.save(filename, saveAs, quality);
}

/*
 * Only images of depth 1 or 3 are supported. No annotations are saved, yet. No EXIF is written, yet.
 * @return error codes: YAIT_FILE_BAD_ERROR       = file bad
 *                      YAIT_FILE_TOO_SMALL_ERROR = file too small
 *                      YAIT_UNSUPPORTED_ERROR    = unspported depth
 *                      YAIT_ALLOCATION_ERROR     = allocation of data failed
 *                      YAIT_UNKNOWN_HEADER_ERROR = unknown header
 *                      YAIT_JPEG_ERROR           = jpeg error
 *                      YAIT_CONVERSION_ERROR     = could not convert image
 *   on error the state of the image is cleared (all data released (incl. annotations), all dimenstions set to 0)
 */
YaitErrorReturn YaitDouble::save(FILE *dataFile, YaitSaveAsType saveAs, int quality) const
{
	Yait img;
	if (!convertYait(img, *this))
		return YAIT_CONVERSION_ERROR;
	return img.save(dataFile, saveAs, quality);
}


}  // namespace common
}  // namespace cngicuvc
