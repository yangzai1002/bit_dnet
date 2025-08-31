/**
 * @file
 * @brief  Type-safe coordinates for all coordinate systems.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_COORD_H
#define CNGICUVC_COMMON_COORD_H


#include <iostream>
#include <limits>
#include <cmath>


#ifdef _MSC_VER
inline long lround(double x) { return (x-floor(x))>0.5 ? (long)ceil(x) : (long)floor(x); }
#endif


namespace cngicuvc
{
namespace common
{


/**
 * @brief  An enum representing the different coordinate types.
 */
enum CoordType {
	 WCOORD_T       ///< World coordinates
	,RCOORD_T       ///< Robot coordinates
	,MCOORD_T       ///< Map coordinates
	,LCOORD_T       ///< Local coordinates
	,DCOORD_T       ///< Drifting coordinates
	,SCOORD_T       ///< Sensor coordinates
	,GCOORD_T       ///< Group coordinates
};


/**
 * @brief  Definition of type-safe coordinates for all coordinate systems.
 *
 * These classes have been written to prevent coordinates from different
 * systems to be assigned to each other without proper conversion. The
 * coordinates are the basic types of the classes CoordVector, CoordSpherical
 * and CoordPose.
 * You always have to use a homogeneous matrix of type CoordMatrix for
 * conversion of coordinates and assorted types. You can assign values of
 * the correct type (double or int) to the coordinates and do arithmetics
 * with such values.
 *
 * The different types of coordinate systems and common transformations
 * between these coordinate systems are depicted below. All coordinate
 * systems are right-handed Euclidean systems.
 *
 * @image html CoordinateSystems.png
 *
 * - WCoord The global \b world coordinate system in meters (double values).
 *          Typically estimated through GPS measurements referenced to UTM,
 *          therefore the estimated values can jump erratically.
 *
 * - LCoord The \b local coordinates in meters (double values). This is used
 *          for planning in the vicinity of the robot and is located initially
 *          at the start position of the robot. The idea is that the local
 *          coordinate systems is precise enough in the vicinity of the robot.
 *          The advantage of this system is that the pose of the robot is free
 *          of jumps while the x-y-plane is kept oriented towards the x-y-plane
 *          of the WCoord system and the maps.The origin of this coordinates is
 *          drifting without bounds in the x,y,z and yaw coordinates with each
 *          error correction from measurements. Whereas the null position of
 *          the roll and pitch coordinates are pulled back smoothly so that
 *          the x-y-plane of the LCoord system is planar to x-y-plane of the
 *          WCoord system.
 *
 * - DCoord The \b drifting coordinates in meters (double values). The origin
 *          of this coordinates is drifting in all 6 dimensions without bounds
 *          from the origin of the WCoord system with each error correction
 *          from measurements. This coordinate system is free of jumps in all
 *          dimensions, but its x-y-plane may rotate away from the x-y-plane of
 *          the world coordinates and maps. The coordinate system is located
 *          initially at the start position of the robot.
 *
 * - RCoord The \b robot coordinate system in meters (double values).
 *          Centered at the robot origin and oriented along the robots axes.
 *          The origin of the coordinate system depends on the type of robot.
 *
 * - SCoord Coordinate system to specify the position of \b sensor
 *          measurements. Usually the measurement direction is the positive
 *          z-axis. Axes are usually scaled in meters (double values). Usable
 *          for all kinds of sensors.
 *
 * - MCoord Discrete \b map coordinates for direct indexing of map elements
 *          (int values).
 *
 * - GCoord A local coordinate system which is shared along a \b group of
 *          robots. This coordinate system is used for atk convoy marker
 *          navigation.
 *
 * The following examples explain the usage of class Coord.
 *
 * @code
 * // Create scalar in world coordinates and assign value 1.0.
 * WCoord s_W;
 * s_W = 1.0;
 *
 * // Create a scalar in local coordinates and initialize it
 * // to value 2.0.
 * LCoord s_L(2.0);
 *
 * // This assignment would lead to a compiler error, because the coordinate
 * // systems are different.
 * s_W = s_L;     // ERROR
 * @endcode
 *
 * Some more example code to get an idea how to work with the classes
 * CoordVector, CoordPose and CoordMatrix is given below.
 *
 * @code
 * // Creation of a vector P (10,12,0,1) in sensor coordinates.
 * CoordVector<SCoord> P_S(10, 12, 0);
 *
 * // Creation of the pose S of the sensor in robot coordinates.
 * // (x=2.5, y=0.5, z=0.7, roll=10, pitch=90, yaw=0)
 * CoordPose<RCoord> S_R(2.5, 0.5, 0.7, 10, 90, 0);
 *
 * // Creation of the matrix defining the sensor coordinate system in robot
 * // coordinates from pose S.
 * CoordMatrix<SCoord,RCoord> S_T_R(S_R);
 *
 * // Transformation of the vector P from sensor coordinates to robot
 * // coordinates.
 * CoordVector<RCoord> P_R = S_T_R * P_S;
 *
 * // Printing of result to stdout.
 * std::cout << P_R << std::endl;
 *
 * // This attempt to assign values directly would result in a compiler
 * // error, because the coordinate types are different.
 * P_R = P_S;
 * @endcode
 *
 * Refer to the documentation of the used classes for further documentation.
 */
template<CoordType Type, typename ValueType>
class Coord
{
public:
	/**
	 * @brief  Default constructor.
	 *
	 * The default constructor uses the default constructor of the value type
	 * to initialize the value. This value is generally zero.
	 */
	Coord()
		: val()
	{}

	/**
	 * @brief  Copy constructor.
	 *
	 * @param  inCoord  the coordinate to copy
	 */
	Coord(const Coord &inCoord)
		: val(inCoord.val)
	{}

	/**
	 * @brief  Constructor from value type.
	 *
	 * @param  inVal  the initial value
	 */
	Coord(ValueType const inVal)
		: val(inVal)
	{}

	/**
	 * @brief  Value type operator.
	 *
	 * @return the value
	 */
	operator ValueType() const {return val;}

	/**
	 * @brief  Unary plus.
	 *
	 * @return operation result
	 */
	Coord operator+() const {return Coord(*this);}

	/**
	 * @brief  Unary minus.
	 *
	 * @return operation result
	 */
	Coord operator-() const {return Coord(-val);}

	/**
	 * @brief  Unary bitwise NOT.
	 *
	 * @return operation result
	 */
	Coord operator~() const {return Coord(~val);}

	/**
	 * @brief  Unary logical NOT.
	 *
	 * @return operation result
	 */
	Coord operator!() const {return Coord(!val);}

	//
	// Increment and decrement operators
	//

	/**
	 * @brief  Increment (prefix).
	 *
	 * @return operation result
	 */
	const Coord& operator++() {++val; return *this;} // Prefix

	/**
	 * @brief  Decrement (prefix).
	 *
	 * @return operation result
	 */
	const Coord& operator--() {--val; return *this;} // Prefix

	/**
	 * @brief  Increment (postfix).
	 *
	 * @return operation result
	 */
	const Coord operator++(int) {Coord before(*this); ++*this; return before;} // Postfix

	/**
	 * @brief  Decrement (postfix).
	 *
	 * @return operation result
	 */
	const Coord operator--(int) {Coord before(*this); --*this; return before;} // Postfix

	// The compiler-generated assignment operator is sufficient,
	// as long as we have only atomic attributes.

	/**
	 * @brief  Assignment by sum.
	 *
	 * @param  y  summand
	 * @return operation result
	 */
	Coord& operator+=(const Coord& y) {val += y.val; return *this;}

	/**
	 * @brief  Assignment by difference.
	 *
	 * @param  y  difference
	 * @return operation result
	 */
	Coord& operator-=(const Coord& y) {val -= y.val; return *this;}

	/**
	 * @brief  Assignment by multiplication.
	 *
	 * @param  y  multiplier
	 * @return operation result
	 */
	Coord& operator*=(const Coord& y) {val *= y.val; return *this;}

	/**
	 * @brief  Assignment by division.
	 *
	 * @param  y  dividend
	 * @return operation result
	 */
	Coord& operator/=(const Coord& y) {val /= y.val; return *this;}

	/**
	 * @brief  Assignment by remainder.
	 *
	 * @param  y  remainder
	 * @return operation result
	 */
	Coord& operator%=(const Coord& y) {val %= y.val; return *this;}

	/**
	 * @brief  Assignment by bitwise left shift.
	 *
	 * @param  y  shift amount
	 * @return operation result
	 */
	Coord& operator<<=(int y) {val <<= y; return *this;}

	/**
	 * @brief  Assignment by bitwise or arithmetic right shift.
	 *
	 * In C and C++, right-shift operations on unsigned values use
	 * logical shifts; right-shifts on signed values may use logical
	 * or arithmetic shifts, depending on the implementation.
	 *
	 * @param  y  shift amount
	 * @return operation result
	 */
	Coord& operator>>=(int y) {val >>= y; return *this;}

	/**
	 * @brief  Assignment by bitwise AND.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord& operator&=(const Coord& y) {val &= y.val; return *this;}

	/**
	 * @brief  Assignment by bitwise OR.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord& operator|=(const Coord& y) {val |= y.val; return *this;}

	/**
	 * @brief  Assignment by bitwise XOR.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord& operator^=(const Coord& y) {val ^= y.val; return *this;}

	//
	// Allow use of return optimization for all return by values.
	//

	/**
	 * @brief  Addition.
	 *
	 * @param  y  summand
	 * @return operation result
	 */
	Coord operator+(const Coord& y) const {return Coord(val + y.val);}

	/**
	 * @brief  Difference.
	 *
	 * @param  y  subtrahend
	 * @return operation result
	 */
	Coord operator-(const Coord& y) const {return Coord(val - y.val);}

	/**
	 * @brief  Multiplication.
	 *
	 * @param  y  multiplier
	 * @return operation result
	 */
	Coord operator*(const Coord& y) const {return Coord(val * y.val);}

	/**
	 * @brief  Division.
	 *
	 * @param  y  divisor
	 * @return operation result
	 */
	Coord operator/(const Coord& y) const {return Coord(val / y.val);}

	/**
	 * @brief  Modulus.
	 *
	 * @param  y  divisor
	 * @return the remainder
	 */
	Coord operator%(const Coord& y) const {return Coord(val % y.val);}

	/**
	 * @brief  Bitwise AND.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord operator&(const Coord& y) const {return Coord(val & y.val);}

	/**
	 * @brief  Bitwise OR.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord operator|(const Coord& y) const {return Coord(val | y.val);}

	/**
	 * @brief  Bitwise XOR.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord operator^(const Coord& y) const {return Coord(val ^ y.val);}

	/**
	 * @brief  Bitwise left shift.
	 *
	 * @param  y  shift amount
	 * @return operation result
	 */
	Coord operator<<(int y) const {return Coord(val << y);}

	/**
	 * @brief  Bitwise right shift.
	 *
	 * @param  y  shift amount
	 * @return operation result
	 */
	Coord operator>>(int y) const {return Coord(val >> y);}

	/**
	 * @brief  Comma operator.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord operator,(const Coord& y)  const {return Coord(val, y.val);}

	/**
	 * @brief  Relational "equal to".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator==(const Coord& y) const {return (val == y.val);}

	/**
	 * @brief  Relational "less than".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator<(const Coord& y) const {return (val <  y.val);}

	/**
	 * @brief  Relational "not equal to".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator!=(const Coord& y) const {return !(val == y.val);}

	/**
	 * @brief  Relational "greater than".
	 *
	 * @param  y  operand.
	 * @return operation result
	 */
	bool operator>(const Coord& y) const {return (y < *this);}

	/**
	 * @brief  Relational "less than or equal to".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator<=(const Coord& y) const {return !(y < *this);}

	/**
	 * @brief  Relational "greater than or equal to".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator>=(const Coord& y) const {return !(*this < y);}

	//
	// ValueType operators.
	//

	/**
	 * @brief  Value type assignment by sum.
	 *
	 * @param  y  summand
	 * @return operation result
	 */
	Coord& operator+=(const ValueType& y) {val += y; return *this;}

	/**
	 * @brief  Value type assignment by difference.
	 *
	 * @param  y  difference
	 * @return operation result
	 */
	Coord& operator-=(const ValueType& y) {val -= y; return *this;}

	/**
	 * @brief  Value type assignment by multiplication.
	 *
	 * @param  y  multiplier
	 * @return operation result
	 */
	Coord& operator*=(const ValueType& y) {val *= y; return *this;}

	/**
	 * @brief  Value type assignment by division.
	 *
	 * @param  y  dividend
	 * @return operation result
	 */
	Coord& operator/=(const ValueType& y) {val /= y; return *this;}

	/**
	 * @brief  Value type assignment by remainder.
	 *
	 * @param  y  remainder
	 * @return operation result
	 */
	Coord& operator%=(const ValueType& y) {val %= y; return *this;}

	/**
	 * @brief  Value type assignment by bitwise AND.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord& operator&=(const ValueType& y) {val &= y; return *this;}

	/**
	 * @brief  Value type assignment by bitwise OR.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord& operator|=(const ValueType& y) {val |= y; return *this;}

	/**
	 * @brief  Value type assignment by bitwise XOR.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord& operator^=(const ValueType& y) {val ^= y; return *this;}

	/**
	 * @brief  Value type addition.
	 *
	 * @param  y  summand
	 * @return operation result
	 */
	Coord operator+(const ValueType& y) const {return Coord(val + y);}

	/**
	 * @brief  Value type difference.
	 *
	 * @param  y  subtrahend
	 * @return operation result
	 */
	Coord operator-(const ValueType& y) const {return Coord(val - y);}

	/**
	 * @brief  Value type multiplication.
	 *
	 * @param  y  multiplier
	 * @return operation result
	 */
	Coord operator*(const ValueType& y) const {return Coord(val * y);}

	/**
	 * @brief  Value type division.
	 *
	 * @param  y  divisor
	 * @return operation result
	 */
	Coord operator/(const ValueType& y) const {return Coord(val / y);}

	/**
	 * @brief  Value type modulus.
	 *
	 * @param  y  divisor
	 * @return the remainder
	 */
	Coord operator%(const ValueType& y) const {return Coord(val % y);}

	/**
	 * @brief  Value type bitwise AND.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord operator&(const ValueType& y) const {return Coord(val & y);}

	/**
	 * @brief  Value type bitwise OR.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord operator|(const ValueType& y) const {return Coord(val | y);}

	/**
	 * @brief  Value type bitwise XOR.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord operator^(const ValueType& y) const {return Coord(val ^ y);}

	/**
	 * @brief  Value type comma operator.
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	Coord operator,(const ValueType& y) const {return Coord(val, y);}

	/**
	 * @brief  Value type relational "equal to".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator==(const ValueType& y) const {return(val == y);}

	/**
	 * @brief  Value type relational "less than".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator<(const ValueType& y) const {return(val <  y);}

	/**
	 * @brief  Value type relational "not equal to".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator!=(const ValueType& y) const {return(val != y);}

	/**
	 * @brief  Value type relational "greater than".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator>(const ValueType& y) const {return(val >  y);}

	/**
	 * @brief  Value type relational "less than or equal to".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator<=(const ValueType& y) const {return(val <= y);}

	/**
	 * @brief  Value type relational "greater than or equal to".
	 *
	 * @param  y  operand
	 * @return operation result
	 */
	bool operator>=(const ValueType& y) const {return(val >= y);}

protected:
	/// The coordinate value.
	ValueType val;
};


// Forward declarations.
class WCoord;
class RCoord;
class MCoord;
class LCoord;
class DCoord;
class SCoord;
class GCoord;


/**
 * @brief  The global world coordinate system in meters (double values).
 *
 * Usually estimated through GPS measurements referenced to UTM,
 * therefore the estimated values can jump erratically.
 */
class WCoord : public Coord<WCOORD_T, double>
{
public:
	/// Default constructor.
	WCoord()
	{}

	/**
	 * @brief Constructor from value type.
	 *
	 * @param inVal the value
	 */
	WCoord(double const inVal)
		: Coord<WCOORD_T,double>(inVal)
	{}

	/**
	 * @brief Copy constructor.
	 *
	 * @param inCoord the coordinate to copy
	 */
	WCoord(Coord<WCOORD_T,double> inCoord)
		: Coord<WCOORD_T,double>(inCoord)
	{}

	/**
	 * @brief Assignment by value.
	 *
	 * @param inVal the value to assign
	 * @return the new value
	 */
	WCoord operator=(double const inVal) { val = inVal; return *this; }

	/**
	 * @brief Assignment.
	 *
	 * @param inCoord a coordinate of the same coordinate system
	 * @return the new value
	 */
	WCoord operator=(Coord<WCOORD_T,double> inCoord)
	{
		val = static_cast<double>(inCoord);
		return *this;
	}

private:
	operator RCoord() const;
	operator MCoord() const;
	operator LCoord() const;
	operator DCoord() const;
	operator SCoord() const;
	operator GCoord() const;

	WCoord operator=(RCoord const);
	WCoord operator=(MCoord const);
	WCoord operator=(LCoord const);
	WCoord operator=(DCoord const);
	WCoord operator=(SCoord const);
	WCoord operator=(GCoord const);

};


/**
 * @brief  The robot coordinate system in meters (double values).
 *
 * Centered at the robot origin and oriented along the robot's axes.
 * The origin of the coordinate system depends on the type of robot.
 */
class RCoord : public Coord<RCOORD_T, double>
{
public:
	/// Default constructor.
	RCoord()
	{}

	/**
	 * @brief Constructor from value type.
	 *
	 * @param inVal the value
	 */
	RCoord(double const inVal)
		: Coord<RCOORD_T,double>(inVal)
	{}

	/**
	 * @brief Copy constructor.
	 *
	 * @param inCoord the coordinate to copy
	 */
	RCoord(Coord<RCOORD_T,double> inCoord)
		: Coord<RCOORD_T,double>(inCoord)
	{}

	/**
	 * @brief Assignment by value.
	 *
	 * @param inVal the value to assign
	 * @return the new value
	 */
	RCoord operator=(double const inVal) { val = inVal; return *this; }

	/**
	 * @brief Assignment.
	 *
	 * @param inCoord a coordinate of the same coordinate system
	 * @return the new value
	 */
	RCoord operator=(Coord<RCOORD_T,double> inCoord)
	{
		val = static_cast<double>(inCoord);
		return *this;
	}

private:
	operator WCoord() const;
	operator MCoord() const;
	operator LCoord() const;
	operator DCoord() const;
	operator SCoord() const;
	operator GCoord() const;

	RCoord operator=(WCoord const);
	RCoord operator=(MCoord const);
	RCoord operator=(LCoord const);
	RCoord operator=(DCoord const);
	RCoord operator=(SCoord const);
	RCoord operator=(GCoord const);

};


/**
 * @brief  Coordinate system to specify the position of sensor measurements.
 *
 * Usually the measurement direction is the positive z-axis. Axes are usually
 * scaled in meters (double values). Usable for all kinds of sensors.
 */
class SCoord : public Coord<SCOORD_T, double>
{
public:
	/// Default constructor.
	SCoord()
	{}

	/**
	 * @brief Constructor from value type.
	 *
	 * @param inVal the value
	 */
	SCoord(double const inVal)
		: Coord<SCOORD_T,double>(inVal)
	{}

	/**
	 * @brief Copy constructor.
	 *
	 * @param inCoord the coordinate to copy
	 */
	SCoord(Coord<SCOORD_T,double> inCoord)
		: Coord<SCOORD_T,double>(inCoord)
	{}

	/**
	 * @brief Assignment by value.
	 *
	 * @param inVal the value to assign
	 * @return the new value
	 */
	SCoord operator=(double const inVal) { val = inVal; return *this; }

	/**
	 * @brief Assignment.
	 *
	 * @param inCoord a coordinate of the same coordinate system
	 * @return the new value
	 */
	SCoord operator=(Coord<SCOORD_T,double> inCoord)
	{
		val = static_cast<double>(inCoord);
		return *this;
	}

private:
	operator WCoord() const;
	operator MCoord() const;
	operator LCoord() const;
	operator DCoord() const;
	operator RCoord() const;
	operator GCoord() const;

	SCoord operator=(WCoord const);
	SCoord operator=(MCoord const);
	SCoord operator=(LCoord const);
	SCoord operator=(DCoord const);
	SCoord operator=(RCoord const);
	SCoord operator=(GCoord const);
};


/**
 * @brief  Discrete map coordinates for direct indexing of map elements (int values).
 */
class MCoord : public Coord<MCOORD_T, int>
{
public:
	/// Default constructor.
	MCoord()
	{}

	/**
	 * @brief Constructor from value type.
	 *
	 * @param inVal the value
	 */
	MCoord(const int inVal)
		: Coord<MCOORD_T,int>(inVal)
	{}

	/**
	 * @brief Constructor from floating-point number.
	 *
	 * The argument is rounded to the nearest integer value using lround().
	 *
	 * If NDEBUG is set the the limits of the input value are checked
	 * before conversion to int and the value is truncated if the limits are
	 * exceeded. Otherwise no such restriction is done.
	 *
	 * @param inVal the value
	 */
	MCoord(const double inVal)
	{
	#ifdef NDEBUG
		// Conversion from  double to int with check of limits
		// and truncation if out of range in release mode.
		if (inVal > std::numeric_limits<int>::max()) {
			val = std::numeric_limits<int>::max();
		} else {
			if (inVal < std::numeric_limits<int>::min()) {
				val = std::numeric_limits<int>::min();
			} else {
				val = static_cast<int>(lround(inVal));
			}
		}
	#else
		// No such clamping is done in debug mode;
		// we're relying on an FPU exception being generated.
		val = static_cast<int>(lround(inVal));
	#endif
	}

	/**
	 * @brief Copy constructor.
	 *
	 * @param inCoord the coordinate to copy
	 */
	MCoord(Coord<MCOORD_T,int> inCoord)
		: Coord<MCOORD_T,int>(inCoord)
	{}

	/**
	 * @brief Assignment by value.
	 *
	 * @param inVal the value to assign
	 * @return the new value
	 */
	MCoord operator=(const int inVal) { val = inVal; return *this; }

	/**
	 * @brief Assignment.
	 *
	 * @param inCoord a coordinate of the same coordinate system
	 * @return the new value
	 */
	MCoord operator=(Coord<MCOORD_T,int> inCoord) { val = (int)inCoord; return *this; }

	/**
	 * @brief Assignment by floating-point number.
	 *
	 * The value is rounded to the nearest integer value using lround().
	 *
	 * If NDEBUG is set this assignment checks the limits of the input value
	 * before conversion to int and the value is truncated if the limits are
	 * exceeded. Otherwise no such restriction is done.
	 **
	 * @param inVal the value to assign
	 * @return the new value
	 */
	MCoord operator=(const double inVal)
	{
	#ifdef NDEBUG
		// Conversion from  double to int with check of limits
		// and truncation if out of range in release mode.
		if (inVal > std::numeric_limits<int>::max()) {
			val = std::numeric_limits<int>::max();
		} else {
			if (inVal < std::numeric_limits<int>::min()) {
				val = std::numeric_limits<int>::min();
			} else {
				val = static_cast<int>(lround(inVal));
			}
		}
	#else
		// No such clamping is done in debug mode;
		// we're relying on an FPU exception being generated.
		val = static_cast<int>(lround(inVal));
	#endif

		return *this;
	}

private:
	operator WCoord() const;
	operator RCoord() const;
	operator LCoord() const;
	operator DCoord() const;
	operator SCoord() const;
	operator GCoord() const;

	MCoord operator=(WCoord const);
	MCoord operator=(RCoord const);
	MCoord operator=(LCoord const);
	MCoord operator=(DCoord const);
	MCoord operator=(SCoord const);
	MCoord operator=(GCoord const);
};


/**
 * @brief The local coordinate system in meters (double values).
 *
 * This is used for planning in the vicinity of the robot and is located
 * initially at the start position of the robot. The idea is that the local
 * coordinate systems is precise enough in the vicinity of the robot. The
 * advantage of this system is that the pose of the robot is free of jumps
 * while the x-y-plane is kept oriented towards the x-y-plane of the
 * WCoord system and the maps.The origin of this coordinates is drifting
 * without bounds in the x,y,z and yaw coordinates with each error correction
 * from measurements. Whereas the null position of the roll and pitch
 * coordinates are pulled back smoothly so that the x-y-plane of the LCoord
 * system is planar to x-y-plane of the WCoord system.
 *
 * @note The maximum error correction of roll and pitch per second is currently
 *       bounded by 0.025 degrees per second. This is a first guess.
 */
class LCoord : public Coord<LCOORD_T, double>
{
public:
	/// Default constructor.
	LCoord()
	{}

	/**
	 * @brief Constructor from value type.
	 *
	 * @param inVal the value
	 */
	LCoord(double const inVal)
		: Coord<LCOORD_T,double>(inVal)
	{}

	/**
	 * @brief Copy constructor.
	 *
	 * @param inCoord the coordinate to copy
	 */
	LCoord(Coord<LCOORD_T,double> inCoord)
		: Coord<LCOORD_T,double>(inCoord)
	{}

	/**
	 * @brief Assignment by value.
	 *
	 * @param inVal the value to assign
	 * @return the new value
	 */
	LCoord operator=(double const inVal) { val = inVal; return *this; }

	/**
	 * @brief Assignment.
	 *
	 * @param inCoord a coordinate of the same coordinate system
	 * @return the new value
	 */
	LCoord operator=(Coord<LCOORD_T,double> inCoord)
	{
		val = static_cast<double>(inCoord);
		return *this;
	}

private:
	operator WCoord() const;
	operator RCoord() const;
	operator MCoord() const;
	operator DCoord() const;
	operator SCoord() const;
	operator GCoord() const;

	LCoord operator=(WCoord const);
	LCoord operator=(RCoord const);
	LCoord operator=(MCoord const);
	LCoord operator=(DCoord const);
	LCoord operator=(SCoord const);
	LCoord operator=(GCoord const);
};



/**
 * @brief The drifting coordinate system in meters (double values).
 *
 * The origin of this coordinates is drifting in all 6 dimensions without
 * bounds from the origin of the WCoord system with each error correction
 * from measurements. This coordinate system is free of jumps in all
 * dimensions, but its x-y-plane may rotate away from the x-y-plane of the
 * world coordinates and maps. The coordinate system is located initially
 * at the start position of the robot.
 */
class DCoord : public Coord<DCOORD_T, double>
{
public:
	/// Default constructor.
	DCoord()
	{}

	/**
	 * @brief Constructor from value type.
	 *
	 * @param inVal the value
	 */
	DCoord(double const inVal)
		: Coord<DCOORD_T,double>(inVal)
	{}

	/**
	 * @brief Copy constructor.
	 *
	 * @param inCoord the coordinate to copy
	 */
	DCoord(Coord<DCOORD_T,double> inCoord)
		: Coord<DCOORD_T,double>(inCoord)
	{}

	/**
	 * @brief Assignment by value.
	 *
	 * @param inVal the value to assign
	 * @return the new value
	 */
	DCoord operator=(double const inVal) { val = inVal; return *this; }

	/**
	 * @brief Assignment.
	 *
	 * @param inCoord a coordinate of the same coordinate system
	 * @return the new value
	 */
	DCoord operator=(Coord<DCOORD_T,double> inCoord)
	{
		val = static_cast<double>(inCoord);
		return *this;
	}

private:
	operator WCoord() const;
	operator RCoord() const;
	operator MCoord() const;
	operator LCoord() const;
	operator SCoord() const;
	operator GCoord() const;

	DCoord operator=(WCoord const);
	DCoord operator=(RCoord const);
	DCoord operator=(MCoord const);
	DCoord operator=(LCoord const);
	DCoord operator=(SCoord const);
	DCoord operator=(GCoord const);
};


/**
 * @brief The group coordinate system in meters (double values).
 *
 * The origin of this coordinate system is usually defined by the leader of the
 * group.
 */
class GCoord : public Coord<GCOORD_T, double>
{
public:
	/// Default constructor.
	GCoord()
	{}

	/**
	 * @brief Constructor from value type.
	 *
	 * @param inVal the value
	 */
	GCoord(double const inVal)
		: Coord<GCOORD_T,double>(inVal)
	{}

	/**
	 * @brief Copy constructor.
	 *
	 * @param inCoord the coordinate to copy
	 */
	GCoord(Coord<GCOORD_T,double> inCoord)
		: Coord<GCOORD_T,double>(inCoord)
	{}

	/**
	 * @brief Assignment by value.
	 *
	 * @param inVal the value to assign
	 * @return the new value
	 */
	GCoord operator=(double const inVal) { val = inVal; return *this; }

	/**
	 * @brief Assignment.
	 *
	 * @param inCoord a coordinate of the same coordinate system
	 * @return the new value
	 */
	GCoord operator=(Coord<GCOORD_T,double> inCoord)
	{
		val = static_cast<double>(inCoord);
		return *this;
	}

private:
	operator WCoord() const;
	operator RCoord() const;
	operator MCoord() const;
	operator LCoord() const;
	operator SCoord() const;
	operator DCoord() const;

	GCoord operator=(WCoord const);
	GCoord operator=(RCoord const);
	GCoord operator=(MCoord const);
	GCoord operator=(LCoord const);
	GCoord operator=(SCoord const);
	GCoord operator=(DCoord const);
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_COORD_H
