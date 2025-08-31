/**
 * @file
 * @brief  Interface to class HsvColorSpace.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_HSV_COLOR_SPACE_H
#define CNGICUVC_COMMON_HSV_COLOR_SPACE_H


namespace cngicuvc
{
namespace common
{


/**
 * @brief  This class provides methods for transforming colors from and into the HSV color space.
 *
 * Currently, the only supported source and target color space is an unspecified RGB one.
 *
 * When transforming colors that are not available in the target gamut, a @em perceptual
 * rendering intent is assumed. This means that the entire source gamut is compressed,
 * at the expense of color accuracy for in-gamut colors.
 * Other rendering intents (e.g., colorimetric or saturation-preserving) are not supported.
 */
class HsvColorSpace
{
public:
	/**
	 * @brief  Convert specified RGB color into HSV.
	 *
	 * The valid input value range is [0..255] for each of R,G,B.
	 * The target value range is [0..360) for @a h, [0..1] for @a s, and [0..1] for @a v.
	 *
	 * For all grey colors, a @a h value of 0.0 is assumed.
	 *
	 * @param  r  the red component
	 * @param  g  the green component
	 * @param  b  the blue component
	 * @param[out]  h  hue
	 * @param[out]  s  saturation
	 * @param[out]  v  value
	 */
	void fromRgb(int r, int g, int b, double* h, double* s, double* v) const;

	/**
	 * @brief  Convert specified HSV color into RGB.
	 *
	 * The valid input value range is [0..360) for @a h, [0..1] for @a s, and [0..1] for @a v.
	 * The target value range is [0..255] for each of R,G,B.
	 *
	 * Since the target variables are integers, this conversion is not revertible.
	 *
	 * @param  h  the hue component
	 * @param  s  the saturation component
	 * @param  v  the value component
	 * @param[out]  r  red
	 * @param[out]  g  green
	 * @param[out]  b  blue
	 */
	void toRgb(double h, double s, double v, int* r, int* g, int* b) const;
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_HSV_COLOR_SPACE_H
