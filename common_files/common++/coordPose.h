/**
 * @file
 * @brief  A class for representation of poses by (x, y ,z , roll, pitch, yaw).
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_COORD_POSE_H
#define CNGICUVC_COMMON_COORD_POSE_H


#include <common++/coord.h>
#include <common++/coordVector.h>

#include <iostream>


namespace cngicuvc
{
namespace common
{


// Forward declaration.
template <typename leftT, typename rightT>
class CoordMatrix;


/**
 * @brief  A class for representation of poses by (x, y, z, roll, pitch, yaw).
 *
 * This class combines translational values and Euler angles to define a
 * position and orientation in 3-dimensional space. The Euler angles are
 * given in degrees. This class is designed to be used in conjunction with
 * the types of class Coord, class CoordVector, class CoordSpherical and
 * class CoordMatrix.
 */
template<typename T>
class CoordPose
{
public:
	/**
	 * @brief  Default constructor.
	 *
	 * The default constructor sets the translational values to 0 and the Euler
	 * angles to UNSETANGLE.
	 */
	CoordPose()
		: x(0), y(0), z(0), roll(UNSETANGLE), pitch(UNSETANGLE), yaw(UNSETANGLE)
	{ }

	/**
	 * @brief  Copy constructor.
	 *
	 * The copy constructor is defined only for poses of the same type.
	 *
	 * @param  p  the pose to copy
	 */
	CoordPose(const CoordPose &p)
		: x(p.x), y(p.y), z(p.z), roll(p.roll), pitch(p.pitch), yaw(p.yaw)
	{ }

	/**
	 * @brief  Constructor from vector.
	 *
	 * Sets the translational part from the vector and the Euler angles to UNSETANGLE.
	 *
	 * @param  v  the vector
	 */
	CoordPose(const CoordVector<T> &v)
		: x(v[0]), y(v[1]), z(v[2]), roll(UNSETANGLE), pitch(UNSETANGLE), yaw(UNSETANGLE)
	{ }

	/**
	 * @brief  Constructor from x, y, z, roll, pitch, yaw values.
	 *
	 * Sets the translational part and the Euler angles from parameters.
	 * There are default values for z, roll, pitch, and yaw.
	 *
	 * @param  inX      translation in x-direction
	 * @param  inY      translation in y-direction
	 * @param  inZ      translation in z-direction; default value is 0
	 * @param  inRoll   Euler angle around x-axis; default value is UNSETANGLE
	 * @param  inPitch  Euler angle around y-axis; default value is UNSETANGLE
	 * @param  inYaw    Euler angle around z-axis; default value is UNSETANGLE
	 */
	CoordPose(T inX, T inY, T inZ = 0,
	          double inRoll = UNSETANGLE, double inPitch = UNSETANGLE, double inYaw = UNSETANGLE)
		: x(inX), y(inY), z(inZ), roll(inRoll), pitch(inPitch), yaw(inYaw)
	{ }

	/**
	 * @brief  Constructor from raw array.
	 *
	 * Sets the first @a num values from @a raw as x, y, z, roll, pitch, yaw
	 * (in this order). Values not taken from @a raw are set to 0.0 (for x,y,z)
	 * or UNSETANGLE (for roll, pitch, yaw).
	 * If @a num equals 0, this constructor behaves exactly like the default constructor.
	 * If @a num is greater than 6, it is silently interpreted as 6.
	 *
	 * This is a convenience function. Please note that it only works as expected
	 * when the template type 'T' is convertible to 'double'.
	 *
	 * @param  raw  an array holding exactly @a num values
	 * @param  num  number of elements in @a raw
	 */
	explicit CoordPose(T const* raw, unsigned num = 6)
		: x(num > 0 ? raw[0] : 0)
		, y(num > 1 ? raw[1] : 0)
		, z(num > 2 ? raw[2] : 0)
		, roll(num > 3 ? raw[3] : UNSETANGLE)
		, pitch(num > 4 ? raw[4] : UNSETANGLE)
		, yaw(num > 5 ? raw[5] : UNSETANGLE)
	{
	}

	/**
	 * @brief  Constructor from homogeneous 4x4 matrix.
	 *
	 * Set the translational part from the fourth column of the matrix and
	 * the Euler angles from the 3x3 rotational part of the matrix.
	 * Note: Matrices are defined to represent coordinate systems.
	 *
	 * @param  mat  the homogeneous 4x4 matrix
	 */
	template<typename rightT>
	CoordPose(const CoordMatrix<T,rightT> &mat)
	{
		x = T(mat[0][3]);
		y = T(mat[1][3]);
		z = T(mat[2][3]);

		pitch = atan2(-mat[2][0], sqrt(mat[0][0] * mat[0][0] + mat[1][0]
				* mat[1][0]));

		// The first two cases are the singular cases.
		if (fabs(pitch - 0.5 * M_PI) < 1E-15) {
			roll = atan2(mat[0][1], mat[1][1]);
			yaw = 0.0;
		}
		if (fabs(pitch + 0.5 * M_PI) < 1E-15) {
			roll = -atan2(mat[0][1], mat[1][1]);
			yaw = 0.0;
		} else {
			roll = atan2(mat[2][1], mat[2][2]);
			yaw  = atan2(mat[1][0], mat[0][0]);
		}


		roll  *= 180.0 / M_PI;
		pitch *= 180.0 / M_PI;
		yaw   *= 180.0 / M_PI;
	}

	//
	// Unary operators.
	//

	/**
	 * @brief  Unary plus operator.
	 *
	 * @return a copy of the pose
	 */
	CoordPose operator+() const { return CoordPose(*this); }

	/**
	 * @brief  Unary minus operator.
	 *
	 * @return the pose with change of sign in all components
	 */
	CoordPose operator-() const
	{
		return CoordPose(-x, -y, -z, -roll, -pitch, -yaw);
	}

	// The compiler-generated assignment operator is sufficient,
	// as long as we have only atomic attributes.

	/**
	 * @brief  Assignment by addition.
	 *
	 * Adds the values of another pose. This operator is defined only if the
	 * type of the other pose is equal.
	 *
	 * @param  p  the pose to add
	 *
	 * @return the pose after summation of values
	 */
	CoordPose& operator+=(const CoordPose& p)
	{
		x += p.x;
		y += p.y;
		z += p.z;
		roll += p.roll;
		yaw += p.yaw;
		pitch += p.pitch;

		return *this;
	}

	/**
	 * @brief  Assignment by difference.
	 *
	 * Subtract the values of another pose. This operator is defined only if
	 * the type of the other pose is equal.
	 *
	 * @param  p  the pose to subtract
	 *
	 * @return the pose after subtraction of values
	 */
	CoordPose& operator-=(const CoordPose& p)
	{
		x -= p.x;
		y -= p.y;
		z -= p.z;
		roll -= p.roll;
		yaw -= p.yaw;
		pitch -= p.pitch;

		return *this;
	}

	/**
	 * @brief  Assignment by multiplication.
	 *
	 * Multiply the values of another pose. This operator is defined only if
	 * the type of the other pose is euqal.
	 *
	 * @param  p  the pose to multiply
	 *
	 * @return the pose after multiplication of values
	 */
	CoordPose& operator*=(const CoordPose& p)
	{
		x *= p.x;
		y *= p.y;
		z *= p.z;
		roll *= p.roll;
		yaw *= p.yaw;
		pitch *= p.pitch;

		return *this;
	}

	/**
	 * @brief  Assignment by division.
	 *
	 * Divide through the values of another pose. This operator is defined
	 * only if the type of the other pose is equal. All values of the other
	 * pose must be different from zero.
	 *
	 * @param  p  the pose to divide
	 *
	 * @return the pose after division of values
	 */
	CoordPose& operator/=(const CoordPose& p)
	{
		x /= p.x;
		y /= p.y;
		z /= p.z;
		roll /= p.roll;
		yaw /= p.yaw;
		pitch /= p.pitch;

		return *this;
	}

	//
	// Binary operators.
	//

	/**
	 * @brief  Binary plus.
	 *
	 * Add two poses value by value. This operator is defined
	 * only if the type of the other pose is equal.
	 *
	 * @param  p  the other pose to add
	 *
	 * @return the result of the summation
	 */
	CoordPose operator+(const CoordPose& p) const
	{
		return CoordPose(x + p.x, y + p.y, z + p.z, roll + p.roll, pitch + p.pitch, yaw + p.yaw);
	}

	/**
	 * @brief  Binary minus.
	 *
	 * Subtract two poses value by value. This operator is defined
	 * only if the type of the other pose is equal.
	 *
	 * @param  p  the other pose to subtract
	 *
	 * @return the result of the subtraction
	 */
	CoordPose operator-(const CoordPose& p) const
	{
		return CoordPose(x - p.x, y - p.y, z - p.z, roll - p.roll, pitch - p.pitch, yaw - p.yaw);
	}

	/**
	 * @brief  Inner product of translational values.
	 *
	 * The Euler angles are discarded. This operator is defined only if the
	 * type of the other pose is equal.
	 *
	 * @param  p  the other pose to multiply
	 *
	 * @return the result of multiplication
	 */
	T operator*(const CoordPose& p) const
	{
		return (x * p.x + y * p.y + z * p.z);
	}

	/**
	 * @brief  Binary division.
	 *
	 * Division of the translational values of two poses value by value.
	 * The Euler angles are discarded and set to UNSETANGLE. This operator is
	 * defined only if the type of the other pose is equal.
	 * All values of the other pose must be different from zero.
	 *
	 * @param  p  the other pose to divide
	 *
	 * @return the result of the division
	 */
	CoordPose operator/(const CoordPose& p) const
	{
		return CoordPose(x / p.x, y / p.y, z / p.z);
	}

	//
	// Comparison operators.
	//

	/**
	 * @brief  Relational "equal to".
	 *
	 * This operator is defined for poses with equal types.
	 *
	 * @param  p  the pose to be compared
	 *
	 * @return whether the values are equal
	 */
	bool operator==(const CoordPose& p) const
	{
		return (x == p.x && y == p.y && z == p.z && roll == p.roll && pitch == p.pitch && yaw == p.yaw);
	}

	/**
	 * @brief  Relational "less than".
	 *
	 * This operator is defined for poses with equal types.
	 *
	 * @param  p  the vector to be compared
	 *
	 * @return whether all the values are lower
	 */
	bool operator<(const CoordPose& p) const
	{
		return (x < p.x && y < p.y && z < p.z && roll < p.roll && pitch < p.pitch && yaw < p.yaw);
	}

	/**
	 * @brief  Relational "not equal to".
	 *
	 * This operator is defined for poses with equal types.
	 *
	 * @param  p  the vector to be compared
	 *
	 * @return the result of comparison of values
	 */
	bool operator!=(const CoordPose& p) const
	{
		return !(x == p.x && y == p.y && z == p.z && roll == p.roll && pitch == p.pitch && yaw == p.yaw);
	}

	/**
	 * @brief  Relational "greater than".
	 *
	 * This operator is defined for poses with equal types.
	 *
	 * @param  p  the vector to be compared
	 *
	 * @return the result of comparison of values
	 */
	bool operator>(const CoordPose& p) const
	{
		return (p < *this);
	}

	/**
	 * @brief  Relational "less than or equal to".
	 *
	 * This operator is defined for poses with equal types.
	 *
	 * @param  p  the vector to be compared
	 *
	 * @return the result of comparison of values
	 */
	bool operator<=(const CoordPose& p) const
	{
		return !(p < *this);
	}

	/**
	 * @brief  Relational "greater than or equal to".
	 *
	 * This operator is defined for poses with equal types.
	 *
	 * @param  p  the vector to be compared
	 *
	 * @return the result of comparison of values
	 */
	bool operator>=(const CoordPose& p) const
	{
		return !(*this < p);
	}

	//
	// Distance and length operations.
	//

	/**
	 * @brief  Calculate Cartesian length of translational part.
	 * @return the length
	 */
	T length() const {
		 return T(sqrt((x * x + y * y + z * z)));
	}

	/**
	 * @brief  Normalization of Cartesian length of translational part to 1.
	 *
	 * @retval -1  if length is 0 and normalization is not possible
	 * @retval  0  otherwise
	 */
	int normalize()
	{
		T l = length();
		if (l > T(0.0)) {
			x /= l;
			y /= l;
			z /= l;
			return 0;
		} else {
			return -1;
		}
	}

	/**
	 * @internal
	 * @brief  Compute the angle to the x-axis of the vector (x,y).
	 *
	 * @return the angle to the x-axis in degree
	 */
	double polarAngleXY() const
	{
		return atan2(y, x) * 180.0 / M_PI;
	}

	//
	// Scalar operations.
	//

	/**
	 * @brief  Addition of scalar to translational values.
	 *
	 * @param  v  the summand
	 * @return operation result
	 */
	CoordPose operator+(const T v) const { return CoordPose(x + v, y + v, z + v); }

	/**
	 * @brief  Subtraction of scalar from translational values.
	 *
	 * @param  v  the subtrahend
	 * @return operation result
	 */
	CoordPose operator-(const T v) const { return CoordPose(x - v, y - v, z - v); }

	/**
	 * @brief  Multiplication of translational values by scalar.
	 *
	 * @param  v  the multiplier
	 * @return operation result
	 */
	CoordPose operator*(const T v) const { return CoordPose(x * v, y * v, z * v); }

	/**
	 * @brief  Division of translational values by scalar.
	 *
	 * @param  v  the divisor
	 * @return operation result
	 */
	CoordPose operator/(const T v) const { return CoordPose(x / v, y / v, z / v); }

	/**
	 * @brief  Value type assignment of translational values by sum.
	 *
	 * The Euler angles are unchanged.
	 *
	 * @param  v  summand
	 * @return operation result
	 */
	CoordPose& operator+=(const T v) { x += v; y += v; z += v; return *this; }

	/**
	 * @brief  Value type assignment of translational values by difference.
	 *
	 * The Euler angles are unchanged.
	 *
	 * @param  v  difference
	 * @return operation result
	 */
	CoordPose& operator-=(const T v) { x -= v; y -= v; z -= v; return *this; }

	/**
	 * @brief  Value type assignment of translational values by multiplication.
	 *
	 * The Euler angles are unchanged.
	 *
	 * @param  v  multiplier
	 * @return operation result
	 */
	CoordPose& operator*=(const T v) { x *= v; y *= v; z *= v; return *this; }

	/**
	 * @brief  Value type assignment of translational values by division.
	 *
	 * The Euler angles are unchanged.
	 *
	 * @param  v  dividend
	 * @return operation result
	 */
	CoordPose& operator/=(const T v) { x /= v; y /= v; z /= v; return *this; }

	/**
	 * @brief  Normalize the Euler angles to the interval [-180, 180].
	 */
	void normalizeAngleCenter0()
	{
		while (yaw <= -180.0) yaw += 360.0;
		while (yaw > 180.0) yaw -= 360.0;
		while (roll <= -180.0) roll += 360.0;
		while (roll > 180.0) roll -= 360.0;
		while (pitch <= -180.0) pitch += 360.0;
		while (pitch > 180.0) pitch -= 360.0;
	}

	/**
	 * @brief  Normalize the Euler angles to the interval [0, 360].
	 */
	void normalizeAngleCenterPi()
	{
		while (roll < 0.0) roll += 360.0;
		while (roll >= 360.0) roll -= 360.0;
		while (pitch < 0.0) pitch += 360.0;
		while (pitch >= 360.0) pitch -= 360.0;
		while (yaw < 0.0) yaw += 360.0;
		while (yaw >= 360.0) yaw -= 360.0;
	}

	/**
	 * @internal
	 * @brief  Create a pose and set its x and y to the polar vector of yaw.
	 *
	 * The other values of the created pose are set to 0 expect for yaw which
	 * is unchanged.
	 *
	 * @return the created pose
	 */
	CoordPose yaw2Vector() const
	{
		return CoordPose(T(cos(yaw * M_PI / 180.0)), T(sin(yaw * M_PI / 180.0)), 0, 0, 0, yaw);
	}

public:
	/// Translation value in x-direction.
	T x;
	/// Translation value in y-direction.
	T y;
	/// Translation value in z-direction.
	T z;
	/// Euler angle around the x-axis in degree.
	double roll;
	/// Euler angle around the y-axis in degree.
	double pitch;
	/// Euler angle around the z-axis in degree.
	double yaw;

	/**
	 * @brief A special value that marks an angle as unset.
	 *
	 * The value is set 1080 degrees and indicates that the angle is unset.
	 * 1080 is a multiple of 360 and allows calculations as with 0, therefore
	 * this value is usually treated as zero.
	 */
	static const double UNSETANGLE;
};

template <typename T>
const double CoordPose<T>::UNSETANGLE = 1080.0;


/**
 * @brief Standard stream output operator.
 *
 * @param os  the output stream
 * @param pose  the pose to print
 *
 * @return a reference to the output stream
 */
template<typename T>
std::ostream& operator<<(std::ostream &os, const CoordPose<T> &pose)
{
	os << "[" << pose.x << "; " << pose.y << "; " << pose.z << "; "
	   << pose.roll << "; " << pose.pitch << "; " << pose.yaw << "]";
	return os;
}

/**
 * @brief Coordinate conversion routine for poses.
 *
 * This function is used for coordinate conversion of poses with a homogeneous
 * 4x4 transformation matrix. The left type of the matrix has to equal the type
 * of the result pose. The right type of the matrix has to equal the type of
 * the input pose.
 *
 * @param  transformation the homogeneous 4x4 transformation matrix
 * @param  pose           the pose to transform
 * @return the transformed pose
 */
template<typename toT, typename fromT>
CoordPose<toT> coordConvert(const CoordMatrix<toT,fromT> &transformation, const CoordPose<fromT> &pose)
{
	// Transform pose to matrix.
	CoordMatrix<fromT,fromT> poseMatrix(pose);
	// Matrix multiplication and back-transformation to pose.
	return CoordPose<toT>(transformation * poseMatrix);
}


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_COORD_POSE_H
