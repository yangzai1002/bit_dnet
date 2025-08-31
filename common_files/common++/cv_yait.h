/**
 * @file
 * @brief  Helper class to connect Yait to OpenCV.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_CV_YAIT_H
#define CNGICUVC_COMMON_CV_YAIT_H


#include <common++/yait.h>

#include <opencv/cv.h>


namespace cngicuvc
{
namespace common
{


/**
 * @brief   Helper class to connect Yait to OpenCV.
 *
 * The Yait <-> opencv interface is defined here, so Yait itself
 * can remain independent of the opencv libraries.
 *
 * WARNING: Yait and opencv use incompatible ways to allocate memory for the image.
 * This places restrictions on the destruction / release of the image data:
 * Memory allocated as Yait image has to be freed through a Yait image.
 * The same holds true for opencv images.
 * You can convert as much as you like as long as the memory is always freed by the
 * same system (Yait or opencv) that allocated it!
 */
class CvYait
{
public:
	/**
	 * Create an OpenCV matrix interface to the image data of a Yait image.
	 * Use cvReleaseMatHeader to free the header. (DO NOT CALL cvReleaseMat!
	 * See warning in the cv_yait class description!)
	 * The header is only valid as long as the image exists (shares the data).
	 */
	static CvMat *getCvMatHeader(Yait const &img);
	static CvMat *getCvMatHeader(YaitFloat const &img);
	static CvMat *getCvMatHeader(YaitDouble const &img);

	/**
	 * Create an OpenCV image interface to the image data of a Yait image.
	 * Use cvReleaseImageHeader to free the header.
	 * TAKE HEED of the warning in the cv_yait class description about who has to free what memory!
	 * The header is only valid as long as the image exists (shares the data).
	 */
	static IplImage *getIplImageHeader(Yait const &img);
	static IplImage *getIplImageHeader(YaitFloat const &img);
	static IplImage *getIplImageHeader(YaitDouble const &img);

	/**
	 * Set dimension from the IplImage and TAKE OVER the memory of the data.
	 * Be sure only to call cvReleaseHeader on the IplImage.
	 * (you can get back the control of the data by calling releaseData() in the image)
	 * TAKE HEED of the warning in the cv_yait class description about who has to free what memory!
	 *
	 * @return 0=ok -1=error
	 * On error the data is released and all dimensions are set to 0
	 * does not change the annotations.
	 */
	static int takeData(Yait &img, IplImage *inImage);
	static int takeData(YaitFloat &img, IplImage *inImage);
	static int takeData(YaitDouble &img, IplImage *inImage);

	/**
	 * Set dimension from the IplImage and TAKE OVER the memory of the data.
	 * Be sure only to call cvReleaseMatHeader on the CvMat.
	 * (you can get back the control of the data by calling releaseData() in the image)
	 * TAKE HEED of the warning in the cv_yait class description about who has to free what memory!
	 *
	 * @return 0=ok -1=error
	 * On error the data is released and all dimensions are set to 0
	 * does not change the annotations.
	 */
	static int takeData(Yait &img, CvMat *inMat);
	static int takeData(YaitFloat &img, CvMat *inMat);
	static int takeData(YaitDouble &img, CvMat *inMat);
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_CV_YAIT_H
