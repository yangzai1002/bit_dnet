/**
 * @file
 * @brief  A class of 3-dimesional cartesian vectors.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_COORD_VECTOR_H
#define CNGICUVC_COMMON_COORD_VECTOR_H


#include <common++/coord.h>

#include <algorithm>
#include <iostream>


namespace cngicuvc
{
namespace common
{


// Forward declarations.
template<typename T>
class CoordPose;
template<typename T>
class CoordSpherical;


/**
 * @brief  A class of 3-dimensional Cartesian vectors.
 *
 * The vectors are designed to be used in conjunction with the types of class
 * Coord, class CoordVector, class CoordSpherical and class CoordMatrix.
 *
 * The 3-dimensional Cartesian vector can be transformed with the 4x4
 * homogeneous matrices of class CoordMatrix. Class CoordMatrix defines a
 * special matrix-vector multiplication operator, which extends the Cartesian
 * vector to homogeneous coordinates before multiplication.
 */
template<typename T>
class CoordVector
{
public:
	/**
	 * @brief  Constructor.
	 *
	 * Generation of zero vector.
	 *
	 * @f$
	 * \begin{pmatrix}
	 * 0 \\ 0 \\ 0
	 * \end{pmatrix}
	 * @f$
	 */
	CoordVector()
	{
		std::fill(&mElement[0], &mElement[3], 0);
	}

	/**
	 * @brief  Constructor from x, y, z values.
	 *
	 * @f$
	 * \begin{pmatrix}
	 * x \\ y \\ z
	 * \end{pmatrix}
	 * @f$
	 *
	 * @param  x  value in x-direction
	 * @param  y  value in y-direction
	 * @param  z  value in z-direction
	 */
	CoordVector(T x, T y, T z)
	{
		mElement[0] = x;
		mElement[1] = y;
		mElement[2] = z;
	}

	/**
	 * @brief  Constructor from x, y, z values in an array.
	 *
	 * @f$
	 * \begin{pmatrix}
	 * raw[0] \\ raw[1] \\ raw[2]
	 * \end{pmatrix}
	 * @f$
	 *
	 * @param  raw  values in x,y,z-direction
	 */
	explicit CoordVector(const T* raw)
	{
		std::copy(raw, raw+3, &mElement[0]);
	}

	/**
	 * @brief  Constructor from class CoordPose.
	 *
	 * Only the position values x, y, z are considered. The orientation angles
	 * roll, pitch, yaw are discarded.
	 *
	 * @f$
	 * \begin{pmatrix}
	 * x \\ y \\ z
	 * \end{pmatrix}
	 * @f$
	 *
	 * @param  pose  a pose with position and orientation
	 */
	CoordVector(const CoordPose<T> &pose)
	{
		mElement[0] = pose.x;
		mElement[1] = pose.y;
		mElement[2] = pose.z;
	}

	/**
	 * @brief  Constructor from class CoordSpherical.
	 *
	 * Conversion from a spherical coordinate to Cartesian vector. The notation
	 * for zenith and azimuth is defined as in physics in accordance with the
	 * International Standards Organization (ISO 31-11).
	 *
	 * @param  s  the spherical coordinate
	 */
	CoordVector(const CoordSpherical<T> &s)
	{
		mElement[0] = s.r * sin(s.theta / 180.0 * M_PI) * cos(s.phi / 180.0 * M_PI);
		mElement[1] = s.r * sin(s.theta / 180.0 * M_PI) * sin(s.phi / 180.0 * M_PI);
		mElement[2] = s.r * cos(s.theta / 180.0 * M_PI);
	}

	/**
	 * @brief  Copy constructor.
	 *
	 * The copy constructor is defined only for vectors of the same type.
	 *
	 * @param  vec  the vector to copy
	 */
	CoordVector(const CoordVector &vec)
	{
		std::copy(&vec[0], &vec[3], &mElement[0]);
	}

	/**
	 * @brief  Assignment operator.
	 *
	 * Assignment is only defined if type T is equal.
	 *
	 * @param  vec  the vector to be assigned
	 *
	 * @return the result of the assignment
	 */
	inline CoordVector<T>& operator=(const CoordVector<T> &vec)
	{
		mElement[0] = vec[0];
		mElement[1] = vec[1];
		mElement[2] = vec[2];
		return *this;
	}

	/**
	 * @brief  Inner product.
	 *
	 * This operator is defined only if the type of the other vector is equal.
	 *
	 * @param  v the other vector to multiply
	 *
	 * @return the result of multiplication
	 */
	T operator*(const CoordVector& v) const
	{
		return mElement[0] * v[0] + mElement[1] * v[1] + mElement[2] * v[2];
	}

	/**
	 * @brief  Cross product.
	 *
	 * This operator is defined only if the type of the other vector is equal.
	 *
	 * @param v t he vector to multiply from the right
	 *
	 * @return the result of the multiplication
	 */
	CoordVector crossProduct(const CoordVector& v) const
	{
		return CoordVector(mElement[1] * v[2] - mElement[2] * v[1],
				mElement[2] * v[0] - mElement[0] * v[2],
				mElement[0] * v[1] - mElement[1] * v[0]);
	}

	/**
	 * @brief Element access operator.
	 *
	 * @param i the number number of element
	 *
	 * @return a reference to the element
	 */
	T& operator [](unsigned i)
	{
		return mElement[i];
	}

	/**
	 * @brief Constant element access operator.
	 *
	 * @param i the number number of element
	 *
	 * @return a reference to the element
	 */
	const T& operator [](unsigned i) const
	{
		return mElement[i];
	}

	/**
	 * @brief  Unary plus operator.
	 *
	 * @return a copy of the vector
	 */
	CoordVector operator+() const
	{
		return CoordVector(*this);
	}

	/**
	 * @brief  Unary minus operator.
	 *
	 * @return the vector with change of sign in all components
	 */
	CoordVector operator-() const
	{
		return CoordVector(-mElement[0], -mElement[1], -mElement[2]);
	}

	/**
	 * @brief  Assignment by addition.
	 *
	 * Adds the values of another vector. This operator is defined only if the
	 * type of the other vector is equal.
	 *
	 * @param  v  the vector to add
	 *
	 * @return the vector after summation of values
	 */
	CoordVector& operator+=(const CoordVector& v)
	{
		mElement[0] += v[0];
		mElement[1] += v[1];
		mElement[2] += v[2];
		return *this;
	}

	/**
	 * @brief  Assignment by difference.
	 *
	 * Subtract the values of another vector. This operator is defined only if
	 * the type of the other vector is equal.
	 *
	 * @param  v  the vector to subtract
	 *
	 * @return the vector after subtraction of values
	 */
	CoordVector& operator-=(const CoordVector& v)
	{
		mElement[0] -= v[0];
		mElement[1] -= v[1];
		mElement[2] -= v[2];
		return *this;
	}

	/**
	 * @brief  Binary plus.
	 *
	 * Add two vectors value by value. This operator is defined
	 * only if the type of the other vector is equal.
	 *
	 * @param  v  the other vector to add
	 *
	 * @return the result of the summation
	 */
	CoordVector operator+(const CoordVector& v) const
	{
		return CoordVector(*this) += v;
	}

	/**
	 * @brief  Binary minus.
	 *
	 * Subtract two vectors value by value. This operator is defined
	 * only if the type of the other vector is equal.
	 *
	 * @param  v  the other vector to subtract
	 *
	 * @return the result of the subtraction
	 */
	CoordVector operator-(const CoordVector& v) const
	{
		return CoordVector(*this) -= v;
	}

	/**
	 * @brief  Relational "equal to".
	 *
	 * This operator is defined for vectors with equal types.
	 *
	 * @param  v  the vector to be compared
	 *
	 * @return whether the values are equal
	 */
	bool operator==(const CoordVector& v) const
	{
		return (mElement[0] == v[0] && mElement[1]== v[1] && mElement[2] == v[2]);
	}

	/**
	 * @brief  Relational "not equal to".
	 *
	 * This operator is defined for vectors with equal types.
	 *
	 * @param  v  the vector to be compared
	 *
	 * @return whether the values are equal
	 */
	bool operator!=(const CoordVector& v) const
	{
		return !(*this == v);
	}

	/**
	 * @brief  Value type assignment by multiplication.
	 *
	 * @param  s  multiplier
	 * @return operation result
	 */
	CoordVector& operator*=(const T s)
	{
		mElement[0] *= s;
		mElement[1] *= s;
		mElement[2] *= s;
		return *this;
	}

	/**
	 * @brief  Value type assignment by division.
	 *
	 * @param  s  dividend
	 * @return operation result
	 */
	CoordVector& operator/=(const T s)
	{
		mElement[0] /= s;
		mElement[1] /= s;
		mElement[2] /= s;
		return *this;
	}

	/**
	 * @brief  Value type multiplication.
	 *
	 * @param  s  multiplier
	 * @return operation result
	 */
	CoordVector operator*(const T s) const
	{
		return CoordVector(*this) *= s;
	}

	/**
	 * @brief  Value type division.
	 *
	 * @param  s  dividend
	 * @return operation result
	 */
	CoordVector operator/(const T s) const
	{
		return CoordVector(*this) /= s;
	}

	/**
	 * @brief  Calculation of Cartesian length.
	 *
	 * @return The length of the vector.
	 */
	double length() const
	{
		return sqrt(mElement[0] * mElement[0] + mElement[1] * mElement[1]
		         + mElement[2] * mElement[2]);
	}

private:
	T mElement[3];

};


/**
 * @brief Calculation of Cartesian distance of two vectors.
 *
 * @param vector1  the first vector
 * @param vector2  the second vector
 *
 * @return the squared distance
 */
template<typename T>
double distance(const CoordVector<T> &vector1, const CoordVector<T> &vector2)
{
	return (vector1 - vector2).length();
}


/**
 * @brief Calculation of squared Cartesian distance of two vectors.
 *
 * @param vector1  the first vector
 * @param vector2  the second vector
 *
 * @return the squared Cartesian distance
 */
template<typename T>
T squaredDistance(const CoordVector<T> &vector1, const CoordVector<T> &vector2)
{
	CoordVector<T> difference = vector1 - vector2;

	return (difference * difference);
}


/**
 * @brief Standard stream output operator.
 *
 * @param os  the output stream
 * @param vector  the vector to print
 *
 * @return a reference to the output stream
 */
template<typename T>
std::ostream& operator<<(std::ostream &os, const CoordVector<T> &vector)
{
	os << "[" << vector[0] << "; " << vector[1] << "; " << vector[2] << "]";
	return os;
}


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_COORD_VECTOR_H
