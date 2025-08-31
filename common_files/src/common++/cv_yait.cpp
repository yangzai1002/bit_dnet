/**
 * @file
 * @brief Helper class to connect Yait to opencv.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common++/cv_yait.h>
#include <common++/safe_cast.h>


namespace cngicuvc
{
namespace common
{


CvMat *CvYait::getCvMatHeader(Yait const &img)
{
	if (img.mData == 0)
		return NULL;
	CvMat *resMat = cvCreateMatHeader(safe_static_cast<unsigned int, size_t>(img.mHeight),
	                                  safe_static_cast<unsigned int, size_t>(img.mWidth),
												 CV_MAKETYPE(CV_8U, (safe_static_cast<unsigned int, size_t>(img.mChannels))));
	cvSetData(resMat, img.mData, safe_static_cast<unsigned int, size_t>(img.mWidthStep));
	return resMat;
}
CvMat *CvYait::getCvMatHeader(YaitFloat const &img)
{
	if (img.mData == 0)
		return NULL;
	CvMat *resMat = cvCreateMatHeader(safe_static_cast<unsigned int, size_t>(img.mHeight),
	                                  safe_static_cast<unsigned int, size_t>(img.mWidth),
												 CV_MAKETYPE(CV_32F, (safe_static_cast<unsigned int, size_t>(img.mChannels))));
	cvSetData(resMat, img.mData, safe_static_cast<unsigned int, size_t>(img.mWidthStep));
	return resMat;
}
CvMat *CvYait::getCvMatHeader(YaitDouble const &img)
{
	if (img.mData == 0)
		return NULL;
	CvMat *resMat = cvCreateMatHeader(safe_static_cast<unsigned int, size_t>(img.mHeight),
	                                  safe_static_cast<unsigned int, size_t>(img.mWidth),
												 CV_MAKETYPE(CV_64F, (safe_static_cast<unsigned int, size_t>(img.mChannels))));
	cvSetData(resMat, img.mData, safe_static_cast<unsigned int, size_t>(img.mWidthStep));
	return resMat;
}

IplImage *CvYait::getIplImageHeader(Yait const &img)
{
	if (img.mData == 0)
		return NULL;
	IplImage *resImg = cvCreateImageHeader(cvSize(safe_static_cast<unsigned int, size_t>(img.mWidth),
	                                              safe_static_cast<unsigned int, size_t>(img.mHeight)),
	                                       IPL_DEPTH_8U, safe_static_cast<unsigned int, size_t>(img.mChannels));
	cvSetData(resImg, img.mData, safe_static_cast<unsigned int, size_t>(img.mWidthStep));
	return resImg;
}
IplImage *CvYait::getIplImageHeader(YaitFloat const &img)
{
	if (img.mData == 0)
		return NULL;
	IplImage *resImg = cvCreateImageHeader(cvSize(safe_static_cast<unsigned int, size_t>(img.mWidth),
	                                              safe_static_cast<unsigned int, size_t>(img.mHeight)),
	                                       IPL_DEPTH_32F, safe_static_cast<unsigned int, size_t>(img.mChannels));
	cvSetData(resImg, img.mData, safe_static_cast<unsigned int, size_t>(img.mWidthStep));
	return resImg;
}
IplImage *CvYait::getIplImageHeader(YaitDouble const &img)
{
	if (img.mData == 0)
		return NULL;
	IplImage *resImg = cvCreateImageHeader(cvSize(safe_static_cast<unsigned int, size_t>(img.mWidth),
	                                              safe_static_cast<unsigned int, size_t>(img.mHeight)),
	                                       IPL_DEPTH_64F, safe_static_cast<unsigned int, size_t>(img.mChannels));
	cvSetData(resImg, img.mData, safe_static_cast<unsigned int, size_t>(img.mWidthStep));
	return resImg;
}

int CvYait::takeData(Yait &img, IplImage *inImage)
{
	img.clearData();
	if (!inImage || !(inImage->depth==IPL_DEPTH_8U || inImage->depth==(int)IPL_DEPTH_8S)) {
		return -1; // no image or wrong depth
	}
	img.mWidth = inImage->width;
	img.mHeight = inImage->height;
	img.mChannels = inImage->nChannels;
	img.mWidthStep = inImage->widthStep;
	img.mData = reinterpret_cast<unsigned char*>(inImage->imageData);
	return 0;
}
int CvYait::takeData(YaitFloat &img, IplImage *inImage)
{
	img.clearData();
	if (!inImage || inImage->depth != IPL_DEPTH_32F) {
		return -1; // no image or wrong depth
	}
	img.mWidth = inImage->width;
	img.mHeight = inImage->height;
	img.mChannels = inImage->nChannels;
	img.mWidthStep = inImage->widthStep;
	img.mData = reinterpret_cast<float*>(inImage->imageData);
	return 0;
}
int CvYait::takeData(YaitDouble &img, IplImage *inImage)
{
	img.clearData();
	if (!inImage || inImage->depth != IPL_DEPTH_64F) {
		return -1; // no image or wrong depth
	}
	img.mWidth = inImage->width;
	img.mHeight = inImage->height;
	img.mChannels = inImage->nChannels;
	img.mWidthStep = inImage->widthStep;
	img.mData = reinterpret_cast<double*>(inImage->imageData);
	return 0;
}

int CvYait::takeData(Yait &img, CvMat *inMat)
{
	img.clearData();
	if (!inMat || CV_MAT_DEPTH(inMat->type) > 1 /* not 8bit type */) {
		return -1; // no image or wrong depth
	}
	img.mWidth = inMat->cols;
	img.mHeight = inMat->rows;
	img.mChannels = CV_MAT_CN(inMat->type);
	img.mData = inMat->data.ptr;
	img.mWidthStep = inMat->step;
	return 0;
}
int CvYait::takeData(YaitFloat &img, CvMat *inMat)
{
	img.clearData();
	if (!inMat || CV_MAT_DEPTH(inMat->type) != 5 /* not 32bit float type */) {
		return -1; // no image or wrong depth
	}
	img.mWidth = inMat->cols;
	img.mHeight = inMat->rows;
	img.mChannels = CV_MAT_CN(inMat->type);
	img.mData = inMat->data.fl;
	img.mWidthStep = inMat->step;
	return 0;
}
int CvYait::takeData(YaitDouble &img, CvMat *inMat)
{
	img.clearData();
	if (!inMat || CV_MAT_DEPTH(inMat->type) != 6 /* not 64bit type */) {
		return -1; // no image or wrong depth
	}
	img.mWidth = inMat->cols;
	img.mHeight = inMat->rows;
	img.mChannels = CV_MAT_CN(inMat->type);
	img.mData = inMat->data.db;
	img.mWidthStep = inMat->step;
	return 0;
}


}  // namespace common
}  // namespace cngicuvc
