/**
 * @file
 * @brief  A class for representation of spherical coordinates.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_COORD_SPHERICAL_H
#define CNGICUVC_COMMON_COORD_SPHERICAL_H


#include <common++/coord.h>
#include <common++/coordVector.h>

#include <iostream>


namespace cngicuvc
{
namespace common
{


/**
 * @brief A class for representation of spherical coordinates.
 *
 * The class uses the notation for zenith and azimuth as defined in physics
 * in accordance with the International Standards Organization (ISO 31-11).
 * Theta is used to denote the zenith angle and phi is used to denote the
 * azimuth angle. The class is designed to be used in conjunction with the
 * types of class Coord, class CoordVector, class CoordPose and class
 * CoordMatrix.
 */
template<typename T>
class CoordSpherical
{
public:
	/**
	 * @brief  Default constructor.
	 *
	 * The default constructor sets all values to 0.
	 */
	CoordSpherical()
		: r(0), theta(0), phi(0)
	{ }

	/**
	 * @brief  Constructor from CoordVector.
	 *
	 * Conversion from 3-dimensional Cartesian vector.
	 *
	 * @param  v  the vector
	 */
	CoordSpherical(const CoordVector<T> &v)
	{
		// Calculation of radial distance.
		r = sqrt(v[0]* v[0] + v[1] * v[1] + v[2] * v[2]);
		// Calculation of zenith.
		theta = atan2(sqrt(v[0] * v[0] + v[1] * v[1]), v[2]) * 180.0 / M_PI;
		// Calculation of azimuth;
		phi = atan2(v[1], v[0]) * 180.0 / M_PI;
	}

	/**
	 * @brief  Copy constructor.
	 *
	 * The copy constructor is defined only for spherical coordinates of the
	 * same type.
	 *
	 * @param  s  the spherical coordinates to copy
	 */
	CoordSpherical(const CoordSpherical &s)
		: r(s.r), theta(s.theta), phi(s.phi)
	{ }

	/**
	 * @brief  Constructor from radial distance, zenith and azimuth.
	 *
	 * Sets the translational part and the Euler angles from parameters.
	 * There are default values for z, roll, pitch, and yaw.
	 *
	 * @param  inR      the radial distance
	 * @param  inTheta  the zenith angle @f$ \theta @f$ in degree
	 * @param  inPhi    the azimuth angle @f$ \phi @f$ in degree
	 */
	CoordSpherical(T inR, double inTheta, double inPhi)
		: r(inR), theta(inTheta), phi(inPhi)
	{ }

	// The compiler-generated assignment operator is sufficient,
	// as long as we have only atomic attributes.

	/// The radial distance.
	T r;

	/**
	 * @brief  The zenith angle @f$ \theta @f$ in degrees.
	 *
	 * This is the angle from the positive z-axis.
	 */
	double theta;

	/**
	 * @brief  The azimuth angle @f$ \phi @f$ in degrees.
	 *
	 * This is the angle from the positive x-axis around the z-axis.
	 */
	double phi;
};


/**
 * @brief  Standard stream output operator.
 *
 * @param  os  the output stream
 * @param  s  the spherical coordinate to print
 *
 * @return a reference to the output stream
 */
template<typename T>
std::ostream& operator<<(std::ostream &os, const CoordSpherical<T> &s)
{
	os << "[" << s.r << "; " << s.theta << "; " << s.phi << "]";
	return os;
}


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_COORD_SPHERICAL_H
