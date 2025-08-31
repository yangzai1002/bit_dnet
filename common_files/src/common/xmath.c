/**
 * @file
 * @brief  Helper functions for mathematics.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

// Log a stack trace when encountering NaN in certain situations.
//#define DEBUGNAN

#include <common/xmath.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <assert.h>


#ifdef _MSC_VER
# include <limits>
  static const double NAN = std::numeric_limits<double>::quiet_NaN();
  typedef __int64 int64_t;
# define isfinite _finite
# define isnan _isnan
# define BIGGEST_LONGLONG 0x8000000000000000i64  // FIXME: rename to SMALLEST_LONGLONG
#else
# ifdef DEBUGNAN
#  include "stacktrace.h"
# else
# endif
# define BIGGEST_LONGLONG 0x8000000000000000LL   // FIXME: rename to SMALLEST_LONGLONG
#endif

#if (__STDC_VERSION__ - 0) < 199901L
# define isgreater(x,y) (!isnan(x) && !isnan(y) && (x) > (y))
#else
# include <stdint.h>
#endif


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/*
DO NOT USE YET

// Usable AlmostEqual function,
// taken from http://www.cygnus-software.com/papers/comparingfloats/comparingfloats.htm
bool isAlmostEqual(float A, float B, int maxUlps)
{
	// Make sure maxUlps is non-negative and small enough that the
	// default NAN won't compare as equal to anything.
	assert(maxUlps > 0 && maxUlps < 4 * 1024 * 1024);

	int aInt = *(int*)&A;
	// Make aInt lexicographically ordered as a twos-complement int
	if (aInt < 0)
		aInt = 0x80000000 - aInt;
	// Make bInt lexicographically ordered as a twos-complement int
	int bInt = *(int*)&B;
	if (bInt < 0)
		bInt = 0x80000000 - bInt;
	int intDiff = abs(aInt - bInt);
	if (intDiff <= maxUlps)
		return true;
	return false;
}
*/

// calculate an angle between -180 and 179.999999
double xmath_NormalizeAngle(double winkel)
{
	winkel = fmod(winkel, 360.0);
	while (winkel < -180.0) {
		winkel += 360.0;
	}
	while (winkel >= 180.0) {
		winkel -= 360.0;
	}

	return winkel;
}

/**
 * @brief calculate an angle between -180 + reference_angle and 179.999999 + reference_angle
 */
double xmath_NormalizeAngleToPoint(double angle, double reference_angle)
{
	angle = fmod(angle,360.0);
	while (angle < -180.0 + reference_angle) {
		angle += 360.0;
	}
	while (angle >= 180.0 + reference_angle) {
		angle -= 360.0;
	}

	return angle;
}

/**
 * @brief calculate the difference between two angles between -180 and 179.999999
 */
double xmath_NormalizedAngleDifference(double w1, double w2)
{
	return xmath_NormalizeAngle(w2 - w1);
}

double xmath_ConstraintToInterval(double minvalue, double maxvalue, double param1, double safevalue)
{
	if (isnan(param1)) {
		// set safevalue if NAN
		param1 = safevalue;
	} else {
		if (param1 > maxvalue)
			param1 = maxvalue;
		if (param1 < minvalue)
			param1 = minvalue;
	}

	return param1;
}

double xmath_ConstraintToAbsInterval(double abs_constraint,double param1)
{
	if (isnan(param1)) {
		return param1;
	} else {
		if(abs_constraint < 0.0) {
			return param1;
		}
		if (param1 > abs_constraint)
			param1 = abs_constraint;
		if (param1 < -abs_constraint)
			param1 = -abs_constraint;
	}
	return param1;
}

/**
 * @brief  carry out a translation and then a rotation
 */
void xmath_InvertedTranslationThenInvertedRotation(double *x, double *y, CoordinateSystem2d param)
{
	*x += -param.x;
	*y += -param.y;
	if (fabs(param.angle) > 0.0000001) {
		double xbuf = *x * cos(-param.angle) - *y * sin(-param.angle);
		*y   = *x * sin(-param.angle) + *y * cos(-param.angle);
		*x = xbuf;
	}
}

/**
 * @brief carry out a rotation and then a translation
 */
void xmath_RotationThenTranslation(double *x, double *y, CoordinateSystem2d param)
{
	if (fabs(param.angle) > 0.0000001) {
		double xbuf = *x * cos(param.angle) - *y * sin(param.angle);
		*y   = *x * sin(param.angle) + *y * cos(param.angle);
		*x = xbuf;
	}
	*x += param.x;
	*y += param.y;
}

/**
 * @brief Carry out a rotation and then a translation
 */
void xmath_rot_trans_vec(double *x, double *y, double dx, double dy,double angle)
{
	if (fabs(angle) > 0.0000001) {
		double xbuf = *x * cos(angle) - *y * sin(angle);
		*y   = *x * sin(angle) + *y * cos(angle);
		*x = xbuf;
	}
	*x += dx;
	*y += dy;
}

/**
 * @brief Calculate a coordinate system from two 2D Points
 */
void xmath_XYPointsToCoordinateSystem(double xpos1, double ypos1, double xpos2, double ypos2, CoordinateSystem2d *coord_param)
{
	coord_param->x = xpos1;
	coord_param->y = ypos1;
	coord_param->angle = atan2(ypos2 - ypos1, xpos2 - xpos1);
}

/**
 * @brief Calculate a coordinate system from a 2D Point
 */
void xmath_XYPointToCoordinateSystem(double xpos1, double ypos1, CoordinateSystem2d *coord_param)
{
	coord_param->x = xpos1;
	coord_param->y = ypos1;
	coord_param->angle = 0.0;
}

/**
 * @brief Transform between two 2D Coordinate systems
 */
void xmath_CoordinateTransformation(double *x, double *y, double *angle, CoordinateSystem2d start_coord, CoordinateSystem2d dest_coord)
{
	xmath_RotationThenTranslation(x, y, start_coord);
	xmath_InvertedTranslationThenInvertedRotation(x, y, dest_coord);
	*angle += 180.0 * (start_coord.angle - dest_coord.angle)/M_PI;
	*angle = xmath_NormalizeAngle(*angle);
}

void xmath_CalculatePosChangeXYZ(const Coordinate_3D *offset, double panAngle, double tiltAngle, double distance, Coordinate_3D *pos_new)
{
	// some tiny optimizations
	 if (panAngle == 0.0) {
		 if (tiltAngle == 0.0)
		 {
			 pos_new->x = offset->x + distance;
			 pos_new->y = offset->y;
			 pos_new->z = offset->z;
			 return;
		 }
		 tiltAngle *= DEG2RAD;
		 pos_new->x = offset->x + cos(tiltAngle) * distance;
		 pos_new->y = offset->y;
		 pos_new->z = offset->z - sin(tiltAngle) * distance;
		 return;
	 }
	 if (tiltAngle == 0.0) {
		 panAngle  *= DEG2RAD;
		 pos_new->x = offset->x + cos(panAngle) * distance;
		 pos_new->y = offset->y + sin(panAngle) * distance;
		 pos_new->z = offset->z;
		 return;
	 }

	 panAngle  *= DEG2RAD;
	 tiltAngle *= DEG2RAD;
	 const double cos_p = cos(panAngle);
	 const double sin_p = sin(panAngle);
	 pos_new->x = offset->x + cos_p * cos(tiltAngle) * distance;
	 pos_new->y = offset->y + sin_p                  * distance;
	 pos_new->z = offset->z - cos_p * sin(tiltAngle) * distance;
}

double xmath_interpolateDouble(double t, double value1, double value2)
{
	assert(t >= 0.0 && t <= 1.0);

	// If t is outside of [0..1], NaN will be returned.
	if (!(t >= 0.0 && t <= 1.0)) {
		return NAN;
	}
	return (value1 + t * (value2 - value1));
}

double xmath_interpolateAngle(double t, double value1, double value2)
{
	assert(t >= 0.0 && t <= 1.0);

	// If t is outside of [0..1], NaN will be returned.
	if (!(t >= 0.0 && t <= 1.0)) {
		return NAN;
	}
	return (xmath_NormalizeAngle(value1 + t * xmath_NormalizedAngleDifference(value1, value2)));
}

void xmath_regressionLine(int numberOfValues, const double *x, const double *y, xmath_regressionData *reg_data)
{
	int i;
	int n = 0;                              // number of pair of variates
	double min_x = 0.0, max_x = 0.0;        // min and max of x-values
	double min_y = 0.0, max_y = 0.0;        // min and max of y-values
	double sx = 0.0;                        // sum of x-values
	double qx = 0.0;                        // sum of square of of x-values
	double sy = 0.0;                        // sum of y-values
	double qy = 0.0;                        // sum of square of of y-values
	double p = 0.0;                         // sum of products of x-values with y-values
	double sqx;                             // sum of square deviation of x-values
	double sqy;                             // sum of square deviation of y-values
	double spxy;                            // sum of deviation product

	assert(numberOfValues > 0);  // otherwise n will remain 0, resulting in division by zero
	for (i=0; i < numberOfValues; i++) {
		// look for min and max
	        if (n == 0) {
			min_x=x[i];
			max_x=x[i];
			min_y=y[i];
			max_y=y[i];
		} else {
			if (x[i] < min_x) min_x = x[i];
			if (x[i] > max_x) max_x = x[i];
			if (y[i] < min_y) min_y = y[i];
			if (y[i] > max_y) max_y = y[i];
		}

		n = n+1;                // count values
		sx = sx+x[i];           // sum x-values
		qx = qx+x[i]*x[i];      // sum squares of x-values
		sy = sy+y[i];           // sum y-values
		qy = qy+y[i]*y[i];      // sum squares of y-values
		p  = p +x[i]*y[i];      // sum squares of x-values and y-values
	}
	sqx  = qx - sx*sx/n;
	sqy  = qy - sy*sy/n;
	spxy = p  - sx*sy/n;

	// fill return structure
	reg_data->min_x = min_x;
	reg_data->max_x = max_x;
	reg_data->mean_x = sx/n;
	reg_data->variance_x = sqx/(n-1);
	reg_data->min_y = min_y;
	reg_data->max_y = max_y;
	reg_data->mean_y = sy/n;
	reg_data->variance_y = sqy/(n-1);
	reg_data->b = spxy/sqx;
	reg_data->a = reg_data->mean_y - reg_data->b * reg_data->mean_x;
	reg_data->variance_remain = (sqy-reg_data->b*spxy)/(n-2);
}

unsigned xmath_clz(uint32_t val)
{
	// Special case; this is needed for both methods below.
	if (val == 0)
		return 32;
#if __GNUC__ == 3 && __GNUC_MINOR__ >= 4 || __GNUC__ > 3
	return (unsigned)__builtin_clz(val);
#else
	unsigned i = 0;                 // no. of leading zeros detected so far
	unsigned j = 16;                // start with checking upper/lower 16 bits
	do {
		uint32_t top = val >> j;// check top half
		if (top == 0)           // top half all zeros?
			i += j;         // -> then can add all bits of half
		else
			val = top;      // -> else recurse into upper half

		j /= 2;                 // next iteration with half no. of bits
	} while (j != 0);

	return i;
#endif
}

unsigned xmath_clo(uint32_t val)
{
	val = ~val;
	return xmath_clz(val);
}
