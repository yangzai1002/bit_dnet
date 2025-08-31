/**
 * @file
 * @brief  Implementation of class HsvColorSpace.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common++/hsv_color_space.h>
#include <common++/safe_cast.h>

#include <algorithm>
#include <cmath>
#include <cassert>


#ifdef _MSC_VER
inline double round(double x) { return (x-floor(x))>0.5 ? ceil(x) : floor(x); }
#endif


namespace cngicuvc
{
namespace common
{


/*------------------------------------------------------------------------*
 *  class methods                                                         *
 *------------------------------------------------------------------------*/

void HsvColorSpace::fromRgb(int r, int g, int b, double* h, double* s, double* v) const
{
	assert(r >= 0 && r <= 255);
	assert(g >= 0 && g <= 255);
	assert(b >= 0 && b <= 255);

	const int rgb[] = { r, g, b };
	const int max = *std::max_element(&rgb[0], &rgb[3]);
	const int min = *std::min_element(&rgb[0], &rgb[3]);

	const double rv = r / 255.0;
	const double gv = g / 255.0;
	const double bv = b / 255.0;
	const double maxv = max / 255.0;
	const double minv = min / 255.0;
	const double diff = maxv - minv;

	double hv;
	if (max == min) {
		// By convention, h is set to 0 for all grey colors.
		hv = 0.0;
	} else if (max == r) {
		hv = 60.0 * (gv - bv)/diff + 0.0;
		while (hv < 0.0)
			hv += 360.0;
		hv = fmod(hv, 360.0);
	} else if (max == g) {
		hv = 60.0 * (bv - rv)/diff + 120.0;
	} else if (max == b) {
		hv = 60.0 * (rv - gv)/diff + 240.0;
	} else {
		// Really should not happen.
		throw "Unexpected maximum element found";
	}

	*h = hv;
	*s = (max == 0) ? 0.0 : (diff / maxv);
	*v = maxv;
}

void HsvColorSpace::toRgb(double h, double s, double v, int* r, int* g, int* b) const
{
	// h is implicitly checked below.
	assert(s >= 0.0 && s <= 1.0);
	assert(v >= 0.0 && v <= 1.0);

	const double hf = h / 60.0;
	const int    i  = safe_static_cast<int>(floor(hf));
	const double f  = hf - i;

	const double pv  = v * (1.0 - s);
	const double qv  = v * (1.0 - s * f);
	const double tv  = v * (1.0 - s * (1.0 - f));

	double R, G, B;

	switch (i) {
	case 0:
	case 6: // Treat 6 same as 0, because 6*60=360 shall be equal to 0
	        // (even though 360.0 is outside of the valid input range).
		R = v;  G = tv; B = pv;
		break;
	case 1: R = qv; G = v;  B = pv;
		break;
	case 2: R = pv; G = v;  B = tv;
		break;
	case 3: R = pv; G = qv; B = v;
		break;
	case 4: R = tv; G = pv; B = v;
		break;
	case 5: R = v;  G = pv; B = qv;
		break;
	default:
		// Violations of the valid input range (other than 6*60=360, see above)
		// are not allowed.
		assert(!"Invalid division remainder");
		R = G = B = 0.0;
		break;
	}

	R *= 255.0;
	G *= 255.0;
	B *= 255.0;

	*r = safe_static_cast<int>(round(R), 0, 255);
	*g = safe_static_cast<int>(round(G), 0, 255);
	*b = safe_static_cast<int>(round(B), 0, 255);
}


}  // namespace common
}  // namespace cngicuvc
