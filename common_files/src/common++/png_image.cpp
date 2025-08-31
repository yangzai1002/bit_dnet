/**
 * @file
 * @brief  Implementation of class PngImage.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common++/png_image.h>
#include <common++/dso.h>

#include <common/timestamp.h>
#include <common/xstring.h>

#include <png.h>
#include <iostream>
#include <string>
#include <cassert>
#include <cstdlib>
#include <stdexcept>
//#include <sstream>
//#include <fstream>
//#include <ext/stdio_filebuf.h>          // for __gnu_cxx::stdio_filebuf

using std::ostream;
using std::string;
//using std::ostringstream;


namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

#if (PNG_LIBPNG_VER >= 10500)
static jmp_buf* (*png_set_longjmp_fn_)(png_structp, png_longjmp_ptr, size_t);
typedef jmp_buf*(*set_longjmp_fn)(png_structp, png_longjmp_ptr, size_t);

#define png_jmpbuf_(png_ptr) \
	(*png_set_longjmp_fn_((png_ptr), longjmp, sizeof(jmp_buf)))

#else

#define png_jmpbuf_(png_ptr) \
	(png_ptr->jmpbuf)
#endif

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

static const char g_libPngName[] = "libpng.so";         ///< name of shared libpng
static common::Dso* g_dsoLoader;                        ///< DSO loader object
static bool g_libPngInitialized;                        ///< true if shared lib has been loaded

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

// Warning callback for libpng.
static void my_warning_fn(png_structp png_ptr, png_const_charp message)
{
	(void)png_ptr;
// 	const char* name = "UNKNOWN (ERROR!)";
// 	if (png_ptr != NULL && png_ptr->error_ptr != NULL)
// 		name = (const char*)png_ptr->error_ptr;
// 	fprintf(stderr, "%s: libpng warning: %s\n", name, message);

	//Logger_t* l = logx_get_logger("common++.PngImage.Png");
	//logx(l, LOG_ERROR, "%s\n", message);
}

// Error callback for libpng.
static void my_error_fn(png_structp png_ptr, png_const_charp message)
{
	// Always display the message.
	my_warning_fn(png_ptr, message);

	// Return control to the setjmp point.
	longjmp(png_jmpbuf_(png_ptr), 1);
}

// Encode binary data into ASCII hex codes, with up to 72 characters per line of output.
// Eg, 0x01 0x02  ->  "0102"
static int hex_encode(char* dst, unsigned dstSize, const unsigned char* src, unsigned size)
{
	const unsigned maxSrcLength = 72 / 2;   // 1 byte gets converted into 2 chars
	size_t len = 0;
	for (unsigned i = 0; i < size; i += maxSrcLength) {
		unsigned n = size - i;
		if (n > maxSrcLength)
			n = maxSrcLength;
		for (unsigned j = 0; j < n; ++j)
			len += xsnprintf(dst, dstSize, len, "%02x", src[i+j]);
		len += xsnprintf(dst, dstSize, len, "\n");
	}
	return static_cast<int>(len);
}

// ------------------------------------------------------------------------

/**
 * @brief  Load symbol with specified name from DSO, and cast to proper type.
 */
template <typename T>
static T loadSymbol(const char* sym, bool& err)
{
	// Direct casting from void* (as retrieved from dlsym()) to a function pointer
	// is not allowed in standard C++, so we're using the union-cast idiom.
	union bar {
		void* sym;
		T func;
	} baz;

	g_dsoLoader->resetError();
	baz.sym = g_dsoLoader->getSymbol(sym);

	const string error = g_dsoLoader->getError();
	if (!error.empty()) {
		fprintf(stderr, "Could not obtain function %s from %s: %s\n", sym, g_libPngName, error.c_str());
		assert(!"Error loading symbol.");
		err = true;
	} else {
		// Do not touch err.
	}
	return baz.func;
}

/*
 * Symbols to fetch from libpng.so
 */
static png_uint_32 (*png_access_version_number_)();
static png_structp (*png_create_write_struct_)(png_const_charp, png_voidp, png_error_ptr, png_error_ptr);
static png_infop (*png_create_info_struct_)(png_structp);
static void (*png_destroy_write_struct_)(png_structpp, png_infopp);
static void (*png_init_io_)(png_structp, png_FILE_p);
static void (*png_set_IHDR_)(png_structp, png_infop, png_uint_32, png_uint_32, int, int, int, int, int);
static void (*png_set_pHYs_)(png_structp, png_infop, png_uint_32, png_uint_32, int);
static void (*png_set_tIME_)(png_structp, png_infop, png_timep);
static void (*png_convert_from_time_t_)(png_timep, time_t);
static png_charp (*png_convert_to_rfc1123_)(png_structp, png_timep);
static void (*png_set_text_)(png_structp, png_infop, png_textp, int);
static unsigned (*png_get_text_)(png_structp, png_infop, png_textp*, int*);
static png_voidp (*png_malloc_)(png_structp, png_uint_32);
static void (*png_set_rows_)(png_structp, png_infop, png_bytepp);
static void (*png_write_info_before_PLTE_)(png_structp, png_infop);
static void (*png_write_info_)(png_structp, png_infop);
static void (*png_set_bgr_)(png_structp);
static void (*png_write_image_)(png_structp, png_bytepp);
static void (*png_write_end_)(png_structp, png_infop);

static int (*png_sig_cmp_)(png_bytep, png_size_t, png_size_t);
static png_structp (*png_create_read_struct_)(png_const_charp, png_voidp, png_error_ptr, png_error_ptr);
static void (*png_set_sig_bytes_)(png_structp, int);
static void (*png_destroy_read_struct_)(png_structpp, png_infopp, png_infopp);
static void (*png_read_info_)(png_structp, png_infop);
static png_uint_32 (*png_get_IHDR_)(png_structp, png_infop, png_uint_32*, png_uint_32*, int*, int*, int*, int*, int*);
static void (*png_set_palette_to_rgb_)(png_structp);
static void (*png_set_gray_1_2_4_to_8_)(png_structp);
static void (*png_set_strip_16_)(png_structp);
static void (*png_set_packing_)(png_structp);
static png_uint_32 (*png_get_bKGD_)(png_structp, png_infop, png_color_16p*);
static void (*png_set_background_)(png_structp, png_color_16p, int, int, double);
static void (*png_read_update_info_)(png_structp, png_infop);
static void (*png_read_image_)(png_structp, png_bytepp);
static void (*png_read_end_)(png_structp, png_infop);

// Now define shortcut type names for all png functions, for easier reference during DSO access.
typedef png_uint_32(*pngu32void)();
typedef png_structp(*pngs_ccharp_voidp_errorp_errorp)(png_const_charp, png_voidp, png_error_ptr, png_error_ptr);
typedef png_infop(*pngs_pngi)(png_structp);
typedef void(*void_pngsp_pngip)(png_structpp, png_infopp);
typedef void(*void_pngs_filep)(png_structp, png_FILE_p);
typedef void(*setihdr)(png_structp, png_infop, png_uint_32, png_uint_32, int, int, int, int, int);
typedef void(*setphys)(png_structp, png_infop, png_uint_32, png_uint_32, int);
typedef void(*settime)(png_structp, png_infop, png_timep);
typedef void(*convtimet)(png_timep, time_t);
typedef png_charp(*convrfc1123)(png_structp, png_timep);
typedef void(*settext)(png_structp, png_infop, png_textp, int);
typedef unsigned(*gettext)(png_structp, png_infop, png_textp*, int*);
typedef png_voidp(*pngmalloc)(png_structp, png_uint_32);
typedef void(*setrows)(png_structp, png_infop, png_bytepp);
typedef void(*void_pngs_pngi)(png_structp, png_infop);
typedef void(*void_pngs)(png_structp);
typedef void(*writeimage)(png_structp, png_bytepp);
typedef int(*sigcmp)(png_bytep, png_size_t, png_size_t);
typedef png_structp(*createread)(png_const_charp, png_voidp, png_error_ptr, png_error_ptr);
typedef void(*setsigbytes)(png_structp, int);
typedef void(*destroyread)(png_structpp, png_infopp, png_infopp);
typedef png_uint_32(*getihdr)(png_structp, png_infop, png_uint_32*, png_uint_32*, int*, int*, int*, int*, int*);
typedef png_uint_32(*getbkgd)(png_structp, png_infop, png_color_16p*);
typedef void(*setbackgdn)(png_structp, png_color_16p, int, int, double);
typedef void(*readimage)(png_structp, png_bytepp);

static int load_library()
{
	g_dsoLoader = new common::Dso;
	const int ret = g_dsoLoader->open(g_libPngName);
	if (ret < 0) {
		fprintf(stderr, "Failed to open %s: %s\n", g_libPngName, g_dsoLoader->getError().c_str());
		return -1;
	}

	// Load all needed symbols from shared library.
	bool isErroneous = false;
	png_access_version_number_ = loadSymbol<pngu32void>("png_access_version_number", isErroneous);
	png_create_write_struct_ = loadSymbol<pngs_ccharp_voidp_errorp_errorp>("png_create_write_struct", isErroneous);
	png_create_info_struct_ = loadSymbol<pngs_pngi>("png_create_info_struct", isErroneous);
	png_destroy_write_struct_ = loadSymbol<void_pngsp_pngip>("png_destroy_write_struct", isErroneous);
	png_init_io_ = loadSymbol<void_pngs_filep>("png_init_io", isErroneous);
	png_set_IHDR_ = loadSymbol<setihdr>("png_set_IHDR", isErroneous);
	png_set_pHYs_ = loadSymbol<setphys>("png_set_pHYs", isErroneous);
	png_set_tIME_ = loadSymbol<settime>("png_set_tIME", isErroneous);
	png_convert_from_time_t_ = loadSymbol<convtimet>("png_convert_from_time_t", isErroneous);
	png_convert_to_rfc1123_ = loadSymbol<convrfc1123>("png_convert_to_rfc1123", isErroneous);
	png_set_text_ = loadSymbol<settext>("png_set_text", isErroneous);
	png_get_text_ = loadSymbol<gettext>("png_get_text", isErroneous);
	png_malloc_ = loadSymbol<pngmalloc>("png_malloc", isErroneous);
	png_set_rows_ = loadSymbol<setrows>("png_set_rows", isErroneous);
	png_write_info_before_PLTE_ = loadSymbol<void_pngs_pngi>("png_write_info_before_PLTE", isErroneous);
	png_write_info_ = loadSymbol<void_pngs_pngi>("png_write_info", isErroneous);
	png_set_bgr_ = loadSymbol<void_pngs>("png_set_bgr", isErroneous);
	png_write_image_ = loadSymbol<writeimage>("png_write_image", isErroneous);
	png_write_end_ = loadSymbol<void_pngs_pngi>("png_write_end", isErroneous);
	png_sig_cmp_ = loadSymbol<sigcmp>("png_sig_cmp", isErroneous);
	png_create_read_struct_ = loadSymbol<createread>("png_create_read_struct", isErroneous);
	png_set_sig_bytes_ = loadSymbol<setsigbytes>("png_set_sig_bytes", isErroneous);
	png_destroy_read_struct_ = loadSymbol<destroyread>("png_destroy_read_struct", isErroneous);
	png_read_info_ = loadSymbol<void_pngs_pngi>("png_read_info", isErroneous);
	png_get_IHDR_ = loadSymbol<getihdr>("png_get_IHDR", isErroneous);
	png_set_palette_to_rgb_ = loadSymbol<void_pngs>("png_set_palette_to_rgb", isErroneous);
	png_set_gray_1_2_4_to_8_ = loadSymbol<void_pngs>("png_set_gray_1_2_4_to_8", isErroneous);
	png_set_strip_16_ = loadSymbol<void_pngs>("png_set_strip_16", isErroneous);
	png_set_packing_ = loadSymbol<void_pngs>("png_set_packing", isErroneous);
	png_get_bKGD_ = loadSymbol<getbkgd>("png_get_bKGD", isErroneous);
	png_set_background_ = loadSymbol<setbackgdn>("png_set_background", isErroneous);
	png_read_update_info_ = loadSymbol<void_pngs_pngi>("png_read_update_info", isErroneous);
	png_read_image_ = loadSymbol<readimage>("png_read_image", isErroneous);
	png_read_end_ = loadSymbol<void_pngs_pngi>("png_read_end", isErroneous);
#if (PNG_LIBPNG_VER >= 10500)
	png_set_longjmp_fn_ = loadSymbol<set_longjmp_fn>("png_set_longjmp_fn", isErroneous);
#endif

	if (isErroneous) {
//		log_err("One or more required symbols could not be read from %s.\n", g_libPngName);
		return -1;
	}
	g_libPngInitialized = true;

	return 0;
}

//static void free_library()
//{
//	delete g_dsoLoader;
//	g_dsoLoader = 0;
//}

/*------------------------------------------------------------------------*
 *  class methods                                                         *
 *------------------------------------------------------------------------*/

int PngImage::initialize()
{
	return load_library();
}

//int PngImage::shutdown()
//{
//	free_library();
//}

PngImage::PngImage()
	//: mLog(logx_get_logger("common++.PngImage"))
	: mDataOwned(true)
	, mData(0)
	, mWidth(0)
	, mHeight(0)
	, mChannels(0)
	, mWidthStep(0)
	, mExifChunk(0)
{
//	logx(mLog, LOG_INFO, "Created instance.\n");
}

PngImage::~PngImage()
{
	delete mExifChunk;
	if (mDataOwned)
		delete[] mData;
//	logx(mLog, LOG_INFO, "Destroyed instance.\n");
}

unsigned PngImage::getWidth() const
{
	return mWidth;
}

unsigned PngImage::getHeight() const
{
	return mHeight;
}

unsigned PngImage::getNumChannels() const
{
	return mChannels;
}

unsigned PngImage::getWidthStep() const
{
	return mWidthStep;
}

int PngImage::insinuateData(unsigned char* data, unsigned width, unsigned height, unsigned channels, unsigned widthStep)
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

int PngImage::save(const char* filename) const
{
	if (mData == 0) {
		//logx(mLog, LOG_ERROR, "No data to save.\n");
		return NO_DATA;
	}

	FILE* out = fopen(filename, "wb");
	if (out == NULL)
		return FILE_INACCESSIBLE;

	const int ret = save(out);

	fclose(out);

	return ret;
}

int PngImage::save(FILE* out) const
{
	if (mData == 0) {
		//logx(mLog, LOG_ERROR, "No data to save.\n");
		return NO_DATA;
	}

// 	const png_uint_32 libpng_vn = png_access_version_number();
// 	const png_uint_32 major = libpng_vn / 10000;
// 	const png_uint_32 minor = (libpng_vn - (major * 10000u)) / 100;
// 	const png_uint_32 release = libpng_vn % 100;
// 	logx(mLog, LOG_INFO, "Using libpng %lu.%lu.%lu\n", major, minor, release);

	png_structp png_ptr = png_create_write_struct_(PNG_LIBPNG_VER_STRING, NULL, &my_error_fn, &my_warning_fn);
	if (png_ptr == 0)
		return INTERNAL_ERROR;

	png_infop info_ptr = png_create_info_struct_(png_ptr);
	if (info_ptr == 0) {
		png_destroy_write_struct_(&png_ptr, (png_infopp)NULL);
		return INTERNAL_ERROR;
	}

	if (setjmp(png_jmpbuf_(png_ptr))) {
		// If we get here, the PNG code has signaled an error.
		// We need to clean up the PNG object and return.
		//logx(mLog, LOG_INFO, "Cleaning up after PNG encoding error.\n");

		png_destroy_write_struct_(&png_ptr, &info_ptr);
		return CODEC_ERROR;
	}

	png_init_io_(png_ptr, out);

	//png_set_write_status_fn(png_ptr, write_row_callback);

	//png_set_compression_level(png_ptr, Z_BEST_COMPRESSION);

	const png_uint_32 width = mWidth;
	const png_uint_32 height = mHeight;
	const int bit_depth = 8;   // bits per color
	const int color_type = (mChannels == 1) ? PNG_COLOR_TYPE_GRAY : PNG_COLOR_TYPE_RGB;
	const int interlace_type = PNG_INTERLACE_NONE;
	const int compression_type = PNG_COMPRESSION_TYPE_DEFAULT;
	const int filter_method = PNG_FILTER_TYPE_DEFAULT;
	png_set_IHDR_(png_ptr, info_ptr, width, height, bit_depth, color_type, interlace_type, compression_type, filter_method);

//	// I don't think I really need this...
//	png_color_16 backcol;
//	backcol.red = 0;
//	backcol.green = 0;
//	backcol.blue = 0;
//	png_set_bKGD(png_ptr, info_ptr, &backcol);

	//png_set_gAMA(png_ptr, info_ptr, png->filegamma);  // eg. 0.7

	const int dpi = 100;
	const double inch_per_meter = 1.0 / 0.0254;
	const int ppm = static_cast<int>(dpi * inch_per_meter);
	png_set_pHYs_(png_ptr, info_ptr, ppm, ppm, PNG_RESOLUTION_METER);

	// Set time-of-last-modification.
	png_time pngtime;
	png_convert_from_time_t_(&pngtime, ::time(0));
	png_set_tIME_(png_ptr, info_ptr, &pngtime);
	// The time of creation is written after the image data, in a tEXt chunk.

// 	// FIXME: doesn't seem to work? - doesn't appear in the PNG file
// 	const unsigned numUnknowns = 1;
// 	png_unknown_chunk_t unknowns[numUnknowns];
// 	memset(&unknowns[0], 0, sizeof(unknowns));
// 	snprintf(reinterpret_cast<char*>(unknowns[0].name), 5, "sTMP");
// 	timestamp_t creationTime = xtime_microseconds();
// 	unknowns[0].data = reinterpret_cast<png_bytep>(&creationTime);
// 	unknowns[0].size = sizeof(timestamp_t);
// 	unknowns[0].location = PNG_HAVE_IHDR;
// 	png_set_unknown_chunk_location(png_ptr, info_ptr, 0, 0x04);
// 	png_set_unknown_chunks(png_ptr, info_ptr, &unknowns[0], numUnknowns);
// 	unknowns[0].location = 0x04;

	png_voidp* row_pointers = static_cast<png_voidp*>(png_malloc_(png_ptr, height*sizeof(png_bytep)));
	for (unsigned h = 0; h < height; ++h)
		row_pointers[h] = &mData[h*mWidthStep/sizeof(unsigned char)];
	png_set_rows_(png_ptr, info_ptr, reinterpret_cast<png_byte**>(row_pointers));

#if 0
	//
	// Use the high-level interface for writing all at once.
	//

	// FIXME: with this interface, how can I specify PNG_FILLER_AFTER?
	const int png_transforms = PNG_TRANSFORM_BGR | PNG_TRANSFORM_STRIP_FILLER;
	png_write_png(png_ptr, info_ptr, png_transforms, NULL);
#else
	//
	// Use low-level interface; must do some stuff myself.
	//

	// In case a PLTE chunk is written later, must write this before that.
	png_write_info_before_PLTE_(png_ptr, info_ptr);
// 	// In case unknown chunks are to be written before PLTE, must write them now.
// 	png_set_unknown_chunks(png_ptr, info_ptr, &unknowns[0], numUnknowns);
	// Write remaining info chunks.
	png_write_info_(png_ptr, info_ptr);

// 	// Source image data has dummy zero-byte ("filler") after BGR.
// 	png_set_filler(png_ptr, 0, PNG_FILLER_AFTER);
	// Source image data is BGR.
	png_set_bgr_(png_ptr);
// 	png_set_packing(png_ptr);       // pack pixels into bits, for <8bpp

	// Write all rows at once.
	png_write_image_(png_ptr, (png_bytepp)row_pointers);

	// Write any potentially large meta data now (so that it appears after the image data).
	// Only text chunks and the time chunk may be written here; everything else has to
	// be written before the image data.
	const unsigned maxNumTexts = 10;
	png_text_struct text[maxNumTexts];
	memset(&text, 0, sizeof(text));
	unsigned num = 0;
	// Always write creation time.
	text[num].compression = PNG_TEXT_COMPRESSION_NONE;
	text[num].key = const_cast<char*>("Creation Time");
	text[num++].text = png_convert_to_rfc1123_(png_ptr, &pngtime);
// 	text[num].compression = PNG_TEXT_COMPRESSION_NONE;
// 	text[num].key = const_cast<char*>("Make");
// 	text[num++].text = const_cast<char*>("cngicuvc");
// 	text[num].compression = PNG_TEXT_COMPRESSION_NONE;
// 	text[num].key = const_cast<char*>("Software");
// 	text[num++].text = const_cast<char*>("MOSRO v0.99");
// 	text[num].compression = PNG_TEXT_COMPRESSION_NONE;
// 	text[num].key = const_cast<char*>("Source");
// 	text[num++].text = const_cast<char*>("CCD camera");
	if (mExifChunk != 0) {
		// --> just don't fill this until png_write_end()
		//logx(mLog, LOG_INFO, "Writing EXIF chunk...\n");
		//text[num].compression = PNG_TEXT_COMPRESSION_NONE;
		text[num].compression = PNG_TEXT_COMPRESSION_zTXt;
		text[num].key = const_cast<char*>("Raw profile type exif");
		char* tmp = new char[16384];
		// FIXME: don't leak memory!

		// A PNG text chunk (tEXt as well as zTXt) must only contain ISO 8859-1 characters
		// without any control characters.
		// ExifTool (which I want this implementation to be compatible with) encodes
		// binary data in 'hex encoded' format and prepends it with some small header
		// that contains the original (decoded) size.
		int off = snprintf(tmp, 16384, "\ngeneric profile\n%8u\n", mExifChunk->getSize());
		off += hex_encode(tmp+off, 16384-off, mExifChunk->getData(), mExifChunk->getSize());
		text[num++].text = tmp;
		//logx_util_dump(mLog, LOG_INFO, (unsigned char*)text[num-1].text, off, 16);
	}
	assert(num <= maxNumTexts);
	//logx(mLog, LOG_INFO, "Writing %u text chunks...\n", num);
	png_set_text_(png_ptr, info_ptr, &text[0], num);

	// Finish writing.
	png_write_end_(png_ptr, info_ptr);
#endif

	// Free all memory.
	png_destroy_write_struct_(&png_ptr, &info_ptr);

	free(row_pointers);

	return 0;
}

#if 0
int PngImage::save(ostream& stream) const
{
	if (!stream || stream.bad()) {
		logx(mLog, LOG_ERROR, "Stream was bad upon saving file.\n");
		return BAD_STREAM;
	}
	if (mData == 0) {
		logx(mLog, LOG_ERROR, "No data to save.\n");
		return NO_DATA;
	}

//	png_set_write_fn(png_structp write_ptr, voidp write_io_ptr, png_rw_ptr write_data_fn, png_flush_ptr output_flush_fn);

	return INTERNAL_ERROR;
}
#endif

int PngImage::load(const char* filename)
{
	FILE* fp = fopen(filename, "rb");
	if (fp == NULL) {
		//logx(mLog, LOG_ERROR, "Failed to open file '%s' for reading.\n", filename);
		return FILE_INACCESSIBLE;
	}

	// Let libpng check the file header.
	const size_t headerSize = 8;
	char header[headerSize];
	if (fread(header, 1, headerSize, fp) != headerSize) {
		//logx(mLog, LOG_ERROR, "File '%s' is too small for a valid PNG header.\n", filename);
		fclose(fp);
		return FILE_TOO_SMALL;
	}
	const int isPng = !png_sig_cmp_((png_byte*)header, 0, headerSize);
	if (!isPng) {
		//logx(mLog, LOG_ERROR, "File '%s' has no valid PNG header.\n", filename);
		fclose(fp);
		return INVALID_HEADER;
	}

	// Create PNG reader struct.
	png_structp png_ptr = png_create_read_struct_(PNG_LIBPNG_VER_STRING, NULL, &my_error_fn, &my_warning_fn);
	if (png_ptr == NULL) {
		//logx(mLog, LOG_ERROR, "Failed to create read struct.\n");
		fclose(fp);
		return INTERNAL_ERROR;
	}

	// Tell libpng we have already handled the first <headerSize> bytes of input.
	png_set_sig_bytes_(png_ptr, headerSize);

	png_infop info_ptr = png_create_info_struct_(png_ptr);
	if (info_ptr == NULL) {
		//logx(mLog, LOG_ERROR, "Failed to create info struct.\n");
		png_destroy_read_struct_(&png_ptr, NULL, NULL);
		fclose(fp);
		return INTERNAL_ERROR;
	}

	// Need this for accessing header data from +after+ image data.
	png_infop end_info_ptr = png_create_info_struct_(png_ptr);
	if (end_info_ptr == NULL) {
		//logx(mLog, LOG_ERROR, "Failed to create end info struct.\n");
		png_destroy_read_struct_(&png_ptr, &info_ptr, NULL);
		fclose(fp);
		return INTERNAL_ERROR;
	}

	// Setup error handling.
	if (setjmp(png_jmpbuf_(png_ptr))) {
		//logx(mLog, LOG_INFO, "Cleaning up after PNG codec error.\n");
		png_destroy_read_struct_(&png_ptr, &info_ptr, &end_info_ptr);
		fclose(fp);
		return CODEC_ERROR;
	}

	png_init_io_(png_ptr, fp);


	// Read header, palette as well as pHYs and gAMA-chunks, etc.
	png_read_info_(png_ptr, info_ptr);

	// check and process the chunks that have just been read from the file
	png_uint_32 width;
	png_uint_32 height;
	int bit_depth;
	int color_type;
	int interlace_type;
	int compression_type, filter_type;
	if (!png_get_IHDR_(png_ptr, info_ptr, &width, &height, &bit_depth, &color_type, &interlace_type, &compression_type, &filter_type)) {
		//logx(mLog, LOG_ERROR, "Failed to get IHDR.\n");
		png_destroy_read_struct_(&png_ptr, &info_ptr, &end_info_ptr);
		fclose(fp);
		return CODEC_ERROR;
	}

//	// Must figure out how to handle gamma correction exactly before activating this code...
//	double gamma, screen_gamma;
//	if (/* We have a user-defined screen gamma value */) {
//		screen_gamma = user_defined_screen_gamma;
//	} else if ((gamma_str = getenv("SCREEN_GAMMA")) != NULL) {
//		// One way that applications can share the same screen gamma value.
//		screen_gamma = (double)atof(gamma_str);
//	} else {
//		// We don't have another value.
//		screen_gamma = 2.2;          // a good guess for a PC monitor in a bright office or a dim room
//		screen_gamma = 2.0;          // a good guess for a PC monitor in a dark room
//		screen_gamma = 1.7 or 1.0;   // a good guess for Mac systems
//	}
//	if (png_get_gAMA(png_ptr, info_ptr, &gamma))
//		png_set_gamma(png_ptr, screen_gamma, gamma);
//	else
//		png_set_gamma(png_ptr, screen_gamma, 0.45455);

//	// The pHYs chunk is not supported by Yait anyway.
//	png_uint_32 res_x;
//	png_uint_32 res_y;
//	int unit_type;
//	if (!png_get_pHYs(png_ptr, info_ptr, &res_x, &res_y, &unit_type)) {
//		// Default to 100 ppi (pixels per inch).
//		res_x = static_cast<png_uint_32>(100 * 1.0 / 0.0254);
//		res_y = res_x;
//		unit_type = PNG_RESOLUTION_METER;
//	}
//	logx(mLog, LOG_INFO, "Physical resolution is %lux%lu.\n", res_x, res_y);

//	// This chunk doesn't seem to pose a problem during loading, even if I don't quite understand
//	// what it does...
//	png_color_8p sig_bit;
//	if (png_get_sBIT(png_ptr, info_ptr, &sig_bit)) {
//		logx(mLog, LOG_ERROR, "Unsupported chunk sBIT encountered. Bailing out.\n");
//		png_destroy_read_struct(&png_ptr, &info_ptr, NULL);
//		fclose(fp);
//		return UNSUPPORTED_FORMAT;
//	}

	// Define input transformations to apply.
	// Please note that the order of these transformations can be significant.

	// Change paletted images to RGB.
	if (color_type == PNG_COLOR_TYPE_PALETTE)
		png_set_palette_to_rgb_(png_ptr);
	// Transform grayscale images of less than 8 to 8 bits.
	if (color_type == PNG_COLOR_TYPE_GRAY && bit_depth < 8)
		png_set_gray_1_2_4_to_8_(png_ptr);
//	// Add a full alpha channel if there is transparency information in a tRNS chunk
//	// (ie, simplified transparency).
//	if (png_get_valid(png_ptr, info_ptr, PNG_INFO_tRNS))
//		png_set_tRNS_to_alpha(png_ptr);
	// Strip 16 bits per channel to 8 bits per channel.
	if (bit_depth == 16) {
		//logx(mLog, LOG_WARN, "Stripping down colors from 16 bits to 8 bits.\n");
		png_set_strip_16_(png_ptr);
	}
//	// Strip all alpha information; don't combine it with background;
//	// this only works with RGB images, not paletted ones(?).
//	// Rather don't use this, blend into background instead (see below).
//	if (color_type & PNG_COLOR_MASK_ALPHA) {
//		logx(mLog, LOG_WARN, "Stripping alpha channel.\n");
//		png_set_strip_alpha(png_ptr);
//	}
	// Let packed pixels expand into 1 byte each.
	if (bit_depth < 8)
		png_set_packing_(png_ptr);
//	// Expand RGB into xRGB|RGBx.
//	if (color_type == PNG_COLOR_TYPE_RGB)
//		png_set_filler(png_ptr, filler, PNG_FILLER_BEFORE);   // or PNG_FILLER_AFTER
	// Combine alpha channel (if present) with image.
	png_color_16 my_background;
	my_background.red = 0;
	my_background.green = 0;
	my_background.blue = 0;
	png_color_16p image_background;
	if (png_get_bKGD_(png_ptr, info_ptr, &image_background))
		png_set_background_(png_ptr, image_background, PNG_BACKGROUND_GAMMA_FILE, 1, 1.0);
	else
		png_set_background_(png_ptr, &my_background, PNG_BACKGROUND_GAMMA_SCREEN, 0, 1.0);
	// Transform source RGB data on-the-fly to BGR.
	png_set_bgr_(png_ptr);


	// Update info_ptr, according to defined transformations.
	png_read_update_info_(png_ptr, info_ptr);

	// Read start-of-file text chunk(s).
	png_text_struct *text_ptr;
	unsigned numComments = png_get_text_(png_ptr, info_ptr, &text_ptr, NULL);
	(void)numComments;
	//logx(mLog, LOG_INFO, "Have %d text chunks at start\n", numComments);
	//for (unsigned i = 0; i < numComments; ++i) {
	//	logx(mLog, LOG_INFO, "Have comment #%d: %s=%s\n", i, text_ptr[i].key, text_ptr[i].text);
	//}

	unsigned channels;
	if (color_type == PNG_COLOR_TYPE_GRAY || color_type == PNG_COLOR_TYPE_GA)
		channels = 1;
	else
		channels = 3;
	unsigned char* newData = new unsigned char[width * height * channels];
	mWidth = static_cast<unsigned>(width);
	mHeight = static_cast<unsigned>(height);
	mChannels = channels;
	mWidthStep = static_cast<unsigned>(width * channels);
	if (mDataOwned && mData)
		delete[] mData;
	mData = newData;
	mDataOwned = true;

	png_bytep* row_ptrs = reinterpret_cast<png_bytep*>(png_malloc_(png_ptr, height * sizeof(png_bytep)));
	for (png_uint_32 i = 0; i < height; ++i)
		row_ptrs[i] = &mData[i*width*mChannels];

	// Read all rows at once.
	png_read_image_(png_ptr, row_ptrs);
	// Finish reading.
	png_read_end_(png_ptr, end_info_ptr);

	// Read end-of-file text chunk(s).
	numComments = png_get_text_(png_ptr, end_info_ptr, &text_ptr, NULL);
	//logx(mLog, LOG_INFO, "Have %d text chunks at end.\n", numComments);
	//for (unsigned i = 0; i < numComments; ++i) {
	//	logx(mLog, LOG_INFO, "Have comment #%d: %s=%s\n", i, text_ptr[i].key, text_ptr[i].text);
	//}

	// Free all memory.
	png_destroy_read_struct_(&png_ptr, &info_ptr, &end_info_ptr);

	free(row_ptrs);

	fclose(fp);

	return 0;
}

void PngImage::addChunk(const PngChunk& chunk)
{
	//logx(mLog, LOG_INFO, "Adding %u bytes PNG chunk type %02x.\n", chunk.getSize(), chunk.getType());
	switch (chunk.getType()) {
	case PngChunk::EXIF: {
		PngChunk* c = new PngChunk(chunk);
		delete mExifChunk;
		mExifChunk = c;
		} break;
	default:
		// Not supported; just drop it.
		break;
	}
}

bool PngImage::hasChunk(PngChunk::Type type) const
{
	switch (type) {
	case PngChunk::EXIF:
		return (mExifChunk != 0);
	default:
		assert(!"not yet supported");
		break;
	}
	return false;
}

PngChunk PngImage::getChunk(PngChunk::Type type) const
{
	switch (type) {
	case PngChunk::EXIF:
		return PngChunk(*mExifChunk);
	default:
		assert(!"not yet supported");
		break;
	}
	throw std::invalid_argument("PngImage::getChunk");
}


}  // namespace common
}  // namespace cngicuvc

