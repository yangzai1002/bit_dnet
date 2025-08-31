/**
 * @file
 * @brief  Implementation of class PnmImage.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common++/pnm_image.h>

#include <common/timestamp.h>

#include <iostream>
#include <string>
#include <sstream>
#include <fstream>
#include <boost/algorithm/string/erase.hpp>
#include <boost/algorithm/string/trim.hpp>
#include <cassert>
#include <ext/stdio_filebuf.h>          // for __gnu_cxx::stdio_filebuf

using std::ostream;
using std::string;
using std::ostringstream;


namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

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

PnmImage::PnmImage()
	//: mLog(logx_get_logger("common++.PnmImage"))
	: mDataOwned(true)
	, mData(0)
	, mWidth(0)
	, mHeight(0)
	, mChannels(0)
	, mWidthStep(0)
{
//	logx(mLog, LOG_INFO, "Created instance.\n");
}

PnmImage::~PnmImage()
{
	if (mDataOwned)
		delete[] mData;
//	logx(mLog, LOG_INFO, "Destroyed instance.\n");
}

void PnmImage::addCommentText(const string& text)
{
	mCommentTexts.push_back(text);
}

void PnmImage::clearCommentTexts()
{
	mCommentTexts.clear();
}

unsigned PnmImage::getWidth() const
{
	return mWidth;
}

unsigned PnmImage::getHeight() const
{
	return mHeight;
}

unsigned PnmImage::getNumChannels() const
{
	return mChannels;
}

unsigned PnmImage::getWidthStep() const
{
	return mWidthStep;
}

unsigned PnmImage::getNumComments() const
{
	return static_cast<unsigned>(mCommentTexts.size());
}

string PnmImage::getComment(unsigned num) const
{
	return mCommentTexts.at(num);
}

int PnmImage::insinuateData(unsigned char* data, unsigned width, unsigned height, unsigned channels, unsigned widthStep)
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

int PnmImage::save(const char* filename) const
{
	std::ofstream stream(filename, std::ios::out | std::ios::binary | std::ios::trunc);
	return save(stream);
}

int PnmImage::save(FILE* out) const
{
	const std::ios_base::openmode omode = std::ios_base::out | std::ios_base::binary | std::ios::trunc;
	__gnu_cxx::stdio_filebuf<char>* streambuf = new __gnu_cxx::stdio_filebuf<char>(out, omode);
	std::iostream *stream = new std::iostream(streambuf);

	int ret = save(*stream);

	delete stream;
	delete streambuf;

	return ret;
}

int PnmImage::save(ostream& stream) const
{
	if (!stream || stream.bad()) {
		//logx(mLog, LOG_ERROR, "Stream was bad upon saving file.\n");
		return BAD_STREAM;
	}
	if (mData == 0) {
		//logx(mLog, LOG_ERROR, "No data to save.\n");
		return NO_DATA;
	}

	if (mChannels == 1)
		stream << "P5\n";
	else
		stream << "P6\n";

	for (std::vector<string>::const_iterator it = mCommentTexts.begin(); it != mCommentTexts.end(); ++it) {
		stream << '#' << *it << '\n';
	}

	stream << mWidth << " " << mHeight << "\n255\n";

	if (mData) {
		const char* d = reinterpret_cast<const char*>(mData);
		if (mChannels == 1) {
			for (unsigned h = 0; h < mHeight; ++h) {
				stream.write(d, mWidth * mChannels);
				d += mWidthStep / sizeof(unsigned char);
			}
		} else {
			assert(mChannels == 3);
			const unsigned unused = static_cast<unsigned>(mWidthStep / sizeof(unsigned char) - mWidth*mChannels);
			char* line = static_cast<char*>(alloca(mWidth * mChannels));
			for (unsigned h = 0; h < mHeight; ++h) {
				char* l = line;
				for (unsigned w = 0; w < mWidth; ++w) {
					l[0] = d[2];
					l[1] = d[1];
					l[2] = d[0];
					l += mChannels;
					d += mChannels;
				}
				d += unused;
				stream.write(line, mWidth * mChannels);
			}
		}
		// The GIMP PNM exporter appends a newline after the file.
	}
	if (!stream.good()) {
		//logx(mLog, LOG_ERROR, "Stream got bad upon saving file.\n");
		return BAD_STREAM;
	}

	return 0;
}

int PnmImage::load(const char* filename)
{
	std::ifstream file(filename);
	if (!file.is_open()) {
		//logx(mLog, LOG_ERROR, "Failed to open file '%s' for reading.\n", filename);
		return FILE_INACCESSIBLE;
	}

	string str_buffer;
	getline(file, str_buffer);
	if (str_buffer.size() < 2) {
		//logx(mLog, LOG_ERROR, "File '%s' too small to contain a PNM image.\n", filename);
		return FILE_TOO_SMALL;
	}

	if (str_buffer.at(0) != 'P') {
		//logx(mLog, LOG_ERROR, "File '%s' does not contain a valid PNM header.\n", filename);
		return INVALID_HEADER;
	}

	const char binaryGrey = '5';
	const char binaryRgb = '6';
	const char type = str_buffer.at(1);
	unsigned channels;
	if (type == binaryGrey) {
		channels = 1;
	} else if (type == binaryRgb) {
		channels = 3;
	} else {
		//logx(mLog, LOG_ERROR, "Unsupported PNM format in file '%s'.\n", filename);
		return UNSUPPORTED_FORMAT;
	}

	// Read comments
	std::vector<string> comments;
	// The PNM comment section may contain arbitrary data.
	// We're storing them verbatim, except for the leading '#', which is dropped.
	// NOTE: This implies that all whitespace must be preserved.
	getline(file, str_buffer);
	while (str_buffer.at(0) == '#') {
		//str_buffer.erase(0, 1);                       // remove leading '#'
		boost::algorithm::erase_head(str_buffer, 1);    // remove leading '#'
		comments.push_back(str_buffer);
		getline(file, str_buffer);
	}

	// Note on parsing: each header entry is separated by a whitespace character,
	// which may be one of space, TAB, CR, LF.
	// std::getline() drops any EOL character after removing it from the stream, however.
	const char whitespace[] = " \t\r\n";

	if (str_buffer.size() == 0) {
		//logx(mLog, LOG_ERROR, "Missing header data in file '%s'.\n", filename);
		return FILE_TOO_SMALL;
	}

	// Although PNM does not allow excess whitespace at EOL,
	// some files out there have it...
	boost::algorithm::trim(str_buffer);

	// Read width.
	const unsigned width = atoi(str_buffer.c_str());

	// Find and read height.
	string::size_type pos = str_buffer.find_first_of(whitespace, 0);
	if (pos == string::npos) {
		getline(file, str_buffer);
		boost::algorithm::trim(str_buffer);
		pos = 0;
	}
	const unsigned height = atoi(str_buffer.substr(pos).c_str());

	// Find and read max color level, then discard it.
	pos = str_buffer.find_first_of(whitespace, pos+1);
	if (pos == string::npos) {
		getline(file, str_buffer);
		boost::algorithm::trim(str_buffer);
//		pos = 0;   // max. color level not needed
	}
//	const unsigned maxColor = atoi(str_buffer.substr(pos).c_str());   // max. color level not needed

	unsigned char* newData = new unsigned char[width * height * channels];
	mCommentTexts.swap(comments);
	mWidth = width;
	mHeight = height;
	mChannels = channels;
	mWidthStep = width * channels;
	if (mDataOwned && mData)
		delete[] mData;
	mData = newData;
	mDataOwned = true;

	// Get raw image data.
	// Transformation of RGB to our BGR is done further below.
	char* data = reinterpret_cast<char*>(mData);
	file.read(data, mHeight * mWidth * mChannels);
	if (!file.good()) {
		//logx(mLog, LOG_ERROR, "Stream got bad upon saving file '%s'.\n", filename);
		return FILE_TOO_SMALL;
	}
	if (mChannels == 3) {
		// The PNM contained its image data in RGB format, but we need BGR for Yait compatibility.
		swapChannels(mData, mWidth, mHeight, mChannels, mWidthStep, 0, 2);  // RGB to BGR
	}

	return 0;
}


}  // namespace common
}  // namespace cngicuvc
