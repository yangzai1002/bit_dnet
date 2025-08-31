/**
 * @file
 * @brief  Helper functions for mathematics.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef XMATH_H
#define XMATH_H


#include <stdbool.h>
#include <stdint.h>

#ifdef _MSC_VER
# ifndef isnan
#  include <float.h>
#  define isnan  _isnan
# endif
# ifndef M_PI
#  define M_PI  3.14159265358979323846
# endif
# define _attribute_deprecated_  /* ignore */
# ifndef uint32_t
   typedef unsigned __int32 uint32_t;
# endif
#else
# include <features.h>
#endif

#ifndef _attribute_deprecated_
# if __GNUC_PREREQ(3,3)
#  define _attribute_deprecated_  __attribute__((__deprecated__))
# else
#  define _attribute_deprecated_  /* ignore */
# endif
#endif

#define DEPRECATED  _attribute_deprecated_


#if defined(__cplusplus)
extern "C" {
#endif


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/** Determine minimum of two values. */
// type-safe macro, taken from Linux kernel (apparently not valid ISO C++)
#ifndef MIN
/*#define MIN(x,y) ({ \
        const typeof(x) _x = (x);       \
        const typeof(y) _y = (y);       \
        (void) (&_x == &_y);            \
        _x < _y ? _x : _y; })*/
#define MIN(x,y) ((x) < (y) ? (x) : (y))
#endif

/** Determine maximum of two values. */
// type-safe macro, taken from Linux kernel (apparently not valid ISO C++)
#ifndef MAX
/*#define MAX(x,y) ({ \
        const typeof(x) _x = (x);       \
        const typeof(y) _y = (y);       \
        (void) (&_x == &_y);            \
        _x > _y ? _x : _y; })*/
#define MAX(x,y) ((x) > (y) ? (x) : (y))
#endif

/** Determine absolute of specified value. */
#ifndef ABS
#define ABS(x) (((x) > 0) ? (x) : -(x))
#endif

/** Determine sign of specified value. */
#ifndef SIGN
#define SIGN(x) (((x) >= 0) ? 1 : -1)
#endif

/** Saturation. Chop off to 0 when \< 0. */
#ifndef SAT_0
#define SAT_0(x) (((x) >= 0) ? (x) : 0)
#endif

#ifndef RAD2DEG //myAdded
#define RAD2DEG         (180.0 / M_PI)
#endif  //myAdded

#ifndef DEG2RAD  //myAdded
#define DEG2RAD         (M_PI / 180.0)
#endif  //myAdded

#define MM_TO_M_FACTOR                          0.001


typedef struct CoordinateSystem2d {
	double x;
	double y;
	double angle;
} CoordinateSystem2d;


/* A cartesian coordinate in 3d */
typedef struct Coordinate_3D {
	double x;
	double y;
	double z;
} Coordinate_3D;


/* Tait-Bryan angles */
typedef struct Orientation_3D {
	double roll;            // um X-Achse
	double pitch;           // um Y-Achse
	double yaw;             // um Z-Achse
} Orientation_3D;


typedef struct Pose_3D {
	Coordinate_3D  position;
	Orientation_3D orientation;
} Pose_3D;

typedef struct xmath_regressionData {
	double min_x;
	double max_x;
	double mean_x;
	double variance_x;
	double min_y;
	double max_y;
	double mean_y;
	double variance_y;
	double a;
	double b;
	double variance_remain;
} xmath_regressionData;

/**
 * @brief Type describing a simple line in 3D Space.
 */
typedef struct Line {
	Coordinate_3D start_point;
	Coordinate_3D end_point;
} Line;

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief Constraint of a value param1 between minvalue and maxvalue with safevalue in case of NaN.
 *
 * @param  minvalue  minimum value
 * @param  maxvalue  maximum value
 * @param  param1  parameter which should be constrained
 * @param  safevalue  safevalue in case param1 is NaN
 *
 * @return constrained parameter
 */
double xmath_ConstraintToInterval(double minvalue, double maxvalue, double param1, double safevalue);

/**
 * @brief  Normalize an angle with specified center.
 *
 * Normalized angle will be greater or equal than (-180.0 + reference_angle) degrees
 * and less than (180.0 + reference_angle) degrees.
 *
 * @param  angle  angle to normalize
 * @param  reference_angle  center angle around which to normalize
 * @return normalized angle
 */
double xmath_NormalizeAngleToPoint(double angle, double reference_angle);

/**
 * @brief  Calculate angle w2 - w1 and normalize it with xmath_NormalizeAngle().
 * @param  w1  first angle
 * @param  w2  second angle
 *
 * @return normalized angle difference
 */
double xmath_NormalizedAngleDifference(double w1, double w2);

/**
 * @brief  Carry out a translation and then a rotation.
 *
 * @param  x  x position to transform
 * @param  y  y position to transform
 * @param  param  coordinate system to use as base for the transformation
 */
void xmath_InvertedTranslationThenInvertedRotation(double *x, double *y, CoordinateSystem2d param);

/**
 * @brief  Carry out a rotation and then a translation.
 *
 * @param  x  x position to transform
 * @param  y  y position to transform
 * @param  param  coordinate system to use as base for the transformation
 */
void xmath_RotationThenTranslation(double *x, double *y, CoordinateSystem2d param);

/**
 * @brief  Carry out a rotation and then a translation.
 *
 * @param  x  x position to transform
 * @param  y  y position to transform
 * @param  dx  position change for translation
 * @param  dy  position change for translation
 * @param  angle  angle to use for the rotation of the xy-position
 */
void xmath_rot_trans_vec(double *x, double *y, double dx, double dy,double angle);

/**
 * @brief  Fill coordinate system with new origin and calculate it orientation from to points.
 *
 * @param  xpos1  x position to use as origin
 * @param  ypos1  y position to use as origin
 * @param  xpos2  x position for orientation determination
 * @param  ypos2  y position for orientation determination
 * @param  coord_param  coordinate system to fill
 */
void xmath_XYPointsToCoordinateSystem(double xpos1, double ypos1, double xpos2, double ypos2, CoordinateSystem2d *coord_param);

/**
 * @brief  Fill coordinate system with new origin.
 *
 * @param  xpos1  x position to use
 * @param  ypos1  y position to use
 * @param  coord_param  coordinate system to fill
 */
void xmath_XYPointToCoordinateSystem(double xpos1, double ypos1, CoordinateSystem2d *coord_param);

/**
 * @brief  Transform 2D pose between two coordinate systems.
 *
 * @param  x  x position to transform
 * @param  y  y position to transform
 * @param  angle  angle to transform
 * @param  start_coord  original coordinate system
 * @param  dest_coord  destination coordinate system
 */
void xmath_CoordinateTransformation(double *x, double *y, double *angle, CoordinateSystem2d start_coord, CoordinateSystem2d dest_coord);

/**
 * @brief  Calculate the final point of ray starting at a start point, depending in the orientation and distance.
 *
 * @param  offset  start point of the ray
 * @param  panAngle  pan angle for the ray
 * @param  tiltAngle  tilt angle for the ray
 * @param  distance  distance or length of the ray
 * @param  pos_new  final point of ray
 */
void xmath_CalculatePosChangeXYZ (const Coordinate_3D *offset, double panAngle, double tiltAngle, double distance, Coordinate_3D *pos_new);

/**
 * @brief  Constrain absolute of given parameter to given maximum.
 *
 * @param  abs_constraint  positive maximum value, that absolute of parameter may have
 * @param  param1  parameter to constraint
 *
 * @return constrained parameter
 */
double xmath_ConstraintToAbsInterval(double abs_constraint, double param1);

/**
 * @brief  Normalize an angle.
 *
 * Normalized angle will be >=-180.0 degrees and <180.0 degrees.
 *
 * @param  angle  angle to normalize
 * @return normalized angle
 */
double xmath_NormalizeAngle(double angle);

/**
 * @brief  Interpolate between two doubles based on \a t in [0..1].
 *
 * The return value will be NaN if \a t is outside of [0..1].
 * In debug mode, an assertion will be activated instead.
 * For (t == 0.0), \a value1 will be returned, and for (t == 1.0) \a value2.
 *
 * @param  t  value between 0 and 1, which determines interpolation
 * @param  value1  first value
 * @param  value2  second value
 *
 * @return interpolated value
 */
double xmath_interpolateDouble(double t, double value1, double value2);

/**
 * @brief  Interpolate between two angles based on @a t in [0..1].
 *
 * The return value will be NaN if @a t is outside of [0..1].
 * In debug mode, an assertion will be activated instead.
 * For (t == 0.0), @a value1 will be returned, and for (t == 1.0) @a value2.
 * All returned angles are normalized in the range defined by
 * xmath_NormalizeAngle().
 *
 * @param  t  value between 0 and 1, which determines interpolation.
 * @param  value1  first angle
 * @param  value2  second angle
 *
 * @return normalized interpolated angle
 */
double xmath_interpolateAngle(double t, double value1, double value2);

/**
 * @brief  Calculate regression line for xy pairs of variates.
 *
 * @param  numberOfValues  number of xy pairs
 * @param  x  pointer to x-value array
 * @param  y  pointer to y-value array
 * @param[out]  reg_data - pointer to xmath_regressionData structure with regression line results
 * @deprecated Use new Coord classes
 */
void xmath_regressionLine(int numberOfValues, const double *x, const double *y, xmath_regressionData *reg_data);

/**
 * @brief  Count leading zero-bits in 32-bit argument value.
 *
 * @param  value  the value to be analyzed
 * @return number of leading '0' bits in @a val
 */
unsigned xmath_clz(uint32_t value);

/**
 * @brief  Count leading one-bits in 32-bit argument value.
 *
 * This is equivalent to xmath_clz(~value).
 *
 * @param  value  the value to be analyzed
 * @return number of leading '1' bits in @a val
 */
unsigned xmath_clo(uint32_t value);


#if defined(__cplusplus)
}
#endif


#endif  // XMATH_H
