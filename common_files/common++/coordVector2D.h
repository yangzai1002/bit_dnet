/**
 * @file
 * @brief  A class of 2-dimesional cartesian vectors.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_COORD_VECTOR2D_H
#define CNGICUVC_COMMON_COORD_VECTOR2D_H


#include <common++/coord.h>

#include <iostream>


namespace cngicuvc
{
namespace common
{


/**
 * @brief  A class of 2-dimensional Cartesian vectors.
 *
 * The vectors are designed to be used in conjunction with the types of class
 * Coord.
 */
template<typename T>
class CoordVector2D
{
public:
	/**
	 * @brief  Constructor.
	 *
	 * Generation of zero vector.
	 *
	 * @f$
	 * \begin{pmatrix}
	 * 0 \\ 0
	 * \end{pmatrix}
	 * @f$
	 */
	CoordVector2D()
	{
		mElement[0] = 0.0;
		mElement[1] = 0.0;
	}

	/**
	 * @brief  Constructor from x, y values.
	 *
	 * @f$
	 * \begin{pmatrix}
	 * x \\ y
	 * \end{pmatrix}
	 * @f$
	 *
	 * @param  x  value in x-direction
	 * @param  y  value in y-direction
	 */
	CoordVector2D(T x, T y)
	{
		mElement[0] = x;
		mElement[1] = y;
	}

	/**
	 * @brief  Copy constructor.
	 *
	 * The copy constructor is defined only for vectors of the same type.
	 *
	 * @param  vec  the vector to copy
	 */
	CoordVector2D(const CoordVector2D &vec)
	{
		mElement[0] = vec[0];
		mElement[1] = vec[1];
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
	inline CoordVector2D<T>& operator=(const CoordVector2D<T> &vec)
	{
		mElement[0] = vec[0];
		mElement[1] = vec[1];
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
	T operator*(const CoordVector2D& v) const
	{
		return mElement[0] * v[0] + mElement[1] * v[1];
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
	CoordVector2D operator+() const
	{
		return CoordVector2D(*this);
	}

	/**
	 * @brief  Unary minus operator.
	 *
	 * @return the vector with change of sign in all components
	 */
	CoordVector2D operator-() const
	{
		return CoordVector2D(-mElement[0], -mElement[1]);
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
	CoordVector2D& operator+=(const CoordVector2D& v)
	{
		mElement[0] += v[0];
		mElement[1] += v[1];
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
	CoordVector2D& operator-=(const CoordVector2D& v)
	{
		mElement[0] -= v[0];
		mElement[1] -= v[1];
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
	CoordVector2D operator+(const CoordVector2D& v) const
	{
		return CoordVector2D(*this) += v;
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
	CoordVector2D operator-(const CoordVector2D& v) const
	{
		return CoordVector2D(*this) -= v;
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
	bool operator==(const CoordVector2D& v) const
	{
		return (mElement[0] == v[0] && mElement[1]== v[1]);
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
	bool operator!=(const CoordVector2D& v) const
	{
		return !(*this == v);
	}

	/**
	 * @brief  Value type assignment by multiplication.
	 *
	 * @param  s  multiplier
	 * @return operation result
	 */
	CoordVector2D& operator*=(const T s)
	{
		mElement[0] *= s;
		mElement[1] *= s;
		return *this;
	}

	/**
	 * @brief  Value type assignment by division.
	 *
	 * @param  s  dividend
	 * @return operation result
	 */
	CoordVector2D& operator/=(const T s)
	{
		mElement[0] /= s;
		mElement[1] /= s;
		return *this;
	}

	/**
	 * @brief  Value type multiplication.
	 *
	 * @param  s  multiplier
	 * @return operation result
	 */
	CoordVector2D operator*(const T s) const
	{
		return CoordVector2D(*this) *= s;
	}

	/**
	 * @brief  Value type division.
	 *
	 * @param  s  dividend
	 * @return operation result
	 */
	CoordVector2D operator/(const T s) const
	{
		return CoordVector2D(*this) /= s;
	}

	/**
	 * @brief  Calculation of Cartesian length.
	 *
	 * @return The length of the vector.
	 */
	double length() const
	{
		return T(sqrt(mElement[0] * mElement[0] + mElement[1] * mElement[1]));
	}

private:
	T mElement[2];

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
double distance(const CoordVector2D<T> &vector1, const CoordVector2D<T> &vector2)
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
T squaredDistance(const CoordVector2D<T> &vector1, const CoordVector2D<T> &vector2)
{
	CoordVector2D<T> difference = vector1 - vector2;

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
std::ostream& operator<<(std::ostream &os, const CoordVector2D<T> &vector)
{
	os << "[" << vector[0] << "; " << vector[1] << "]";
	return os;
}


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_COORD_VECTOR2D_H
