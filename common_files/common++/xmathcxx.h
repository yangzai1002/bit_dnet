/**
 * @file
 * @brief  Helper functions for mathematics.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_XMATHCXX_H
#define CNGICUVC_COMMON_XMATHCXX_H


#include <boost/version.hpp>
#include <boost/utility/enable_if.hpp>
#include <boost/type_traits/is_unsigned.hpp>
#include <boost/type_traits/is_integral.hpp>
#include <boost/type_traits/is_same.hpp>
#if (BOOST_VERSION >= 103500)
#include <boost/type_traits/make_unsigned.hpp>
#include <boost/type_traits/integral_promotion.hpp>
#endif

namespace cngicuvc
{
namespace common
{


/**
 * @brief  Function object for decrementing a value in the bounded range [0..max).
 *
 * This function object can be used to decrement a value that is to
 * stay inside the bounds [0..max). If the value is 0, it becomes (max - 1),
 * otherwise (value - 1).
 *
 * Thus, the result of applying this function is equivalent to:
 * @code
 * result = (value - 1 + max) % max;
 * @endcode
 *
 * and, in fact, this is the exact generic implementation of this function.
 * However, for unsigned types it might be able to avoid the expensive
 * division operation, replacing it with usually faster comparisons,
 * and - on some architectures - possibly with conditional move instructions.
 *
 * A convenience template function dec_mod() exists that eases
 * the usage of this function object, by allowing to omit the template
 * parameter.
 *
 * @param  T  the type to be handled
 */
template <typename T, class Enable = void>
struct DecModFunc
{
	/**
	 * @brief  Perform the decrement operation on @a value.
	 * @param  value  the value to decrement
	 * @param  max  the upper bound of the range [0..max)
	 * @return (value - 1 + max) % max
	 */
	T operator()(T value, T max) const
	{
		// Canonical implementation: use modulo operation.
		return (value - 1 + max) % max;
	}
};

#ifndef DOXYGEN_SHOULD_SKIP_THIS
// Partial specialization for unsigned types. We are able to get rid of the
// division, replacing it with one conditional move.
// On certain architectures (eg. ARM, or x86 from PentiumPro onwards), this will
// not use any branch.
template <typename T>
struct DecModFunc<T, typename boost::enable_if<boost::is_unsigned<T> >::type>
{
	T operator()(T value, T max) const
	{
		// Make use of unsigned arithmetics.
		return (value - 1 > max - 1 ? max - 1 : value - 1);
	}
};
#endif

/**
 * @brief  Function adapter for easy usage of DecModFunc.
 *
 * Being a non-member function, this function allows omitting the
 * template parameter of DecModFunc.
 *
 * Example usage:
 * @code
 * unsigned value = 0;
 * value = dec_mod(value, 1024);
 * assert(value == 1023);
 * @endcode
 *
 * @param  value  the value to decrement
 * @param  max  the upper bound of the range [0..max)
 * @return (value - 1 + max) % max
 */
template <typename T>
inline T dec_mod(T value, T max)
{
	DecModFunc<T> func;
	return func(value, max);
}


/**
 * @brief  Function object to count the number of leading '0'-bits in an integral value.
 *
 * This function object allows to determine the number of '0'-bits
 * at the "upper" end of the input parameter (ie, the most significant bits).
 * It is only valid to be used on integral types. 
 *
 * The value returned depends on the size of the input parameter.
 * For example, the parameter 0xff in a 'short' variable will result in
 * the value 8 being returned (there are 8 leading zeroes left in a 'short'),
 * whereas the same parameter 0xff in a 'char' variable will result in the
 * return value 0.
 *
 * Examples:
 * The 'int' value 0x00ffffff has eight '0'-bits at its most significant position,
 * hence the number 8 would be returned.
 * For the 'short int' value 0x7f00, there is only one '0'-bit before the first
 * '1'-bit, so the number 1 is returned.
 *
 * A convenience template function clz() exists that eases
 * the usage of this function object, by allowing to omit the template
 * parameter.
 *
 * @param  T  the type to be handled
 */
template <typename T, class Enable = void>
class ClzFunc
{
	// The number of bits in a 'T'.
	enum { numBits = sizeof(T) * 8 };

public:
	/**
	 * @brief  Execute the counting.
	 * @param  value  the value to be analyzed
	 * @return the number of leading '0'-bits in @a value
	 */
	unsigned operator()(T value) const
	{
		// Special case; this is needed.
		if (value == 0)
			return numBits;

#if (BOOST_VERSION >= 103500)
		// Force the type to be unsigned.
		typedef typename boost::make_unsigned<T>::type uT;
		// Avoid implicit promotion back to a signed type upon '>>' below, by promoting explicitly here.
		typedef typename boost::integral_promotion<uT>::type luT;
#else
		// No boost::make_unsigned or boost::integral_promotion available.
		// This might lead to some compiler warnings.
		typedef T luT;
#endif
		luT lvalue = value;

		unsigned num = 0;               // no. of leading zeros detected so far
		unsigned j = numBits >> 1;      // start with checking upper/lower 16 bits
		do {
#if (BOOST_VERSION >= 103500)
			luT top = lvalue >> j;  // check top half
#else
			// Need this cast to avoid compiler warning because of automatic type promotion.
			luT top = static_cast<luT>(lvalue >> j);
#endif
			if (top == 0)           // top half all zeros?
				num += j;       // -> then can add all bits of half
			else
				lvalue = top;   // -> else recurse into upper half

			j /= 2;                 // next iteration with half no. of bits
		} while (j != 0);

		return num;
	}
};

#if (BOOST_VERSION >= 103500)
// boost::make_unsigned is available.
#if __GNUC__ == 3 && __GNUC_MINOR__ >= 4 || __GNUC__ > 3
// Template specializations for ClzFunc, using gcc's builtin clz intrinsics
// which result in the processor's appropriate instruction being used.
template <typename T>
struct ClzFunc<T, typename boost::enable_if<boost::is_integral<T> >::type>
{
	// Generic selector of proper builtin function; not implemented.
	// All work is done in template specializations below.
	template <typename vT, class Enable = void>
	struct selector { };

	// This specialization uses __builtin_clzll() to handle unsigned long long values.
	template <typename vT>
	struct selector<vT, typename boost::enable_if<boost::is_same<typename boost::make_unsigned<vT>::type, unsigned long long> >::type> {
		typedef typename boost::make_unsigned<vT>::type utype;
		static unsigned clz(utype value) {
			return __builtin_clzll(value);
		}
	};

	// This specialization uses __builtin_clzl() to handle unsigned long values.
	template <typename vT>
	struct selector<vT, typename boost::enable_if<boost::is_same<typename boost::make_unsigned<vT>::type, unsigned long> >::type> {
		typedef typename boost::make_unsigned<vT>::type utype;
		static unsigned clz(utype value) {
			return __builtin_clzl(value);
		}
	};

	// This specialization uses __builtin_clz() to handle unsigned values.
	template <typename vT>
	struct selector<vT, typename boost::enable_if<boost::is_same<typename boost::make_unsigned<vT>::type, unsigned> >::type> {
		typedef typename boost::make_unsigned<vT>::type utype;
		static unsigned clz(utype value) {
			return __builtin_clz(value);
		}
	};

	// This specialization uses __builtin_clz() to handle unsigned short values.
	template <typename vT>
	struct selector<vT, typename boost::enable_if<boost::is_same<typename boost::make_unsigned<vT>::type, unsigned short> >::type> {
		enum { size_diff = sizeof(unsigned) - sizeof(unsigned short) };
		typedef typename boost::make_unsigned<vT>::type utype;
		static unsigned clz(utype value) {
			return __builtin_clz(value << (size_diff * 8));
		}
	};

	// This specialization uses __builtin_clz() to handle unsigned char values.
	template <typename vT>
	struct selector<vT, typename boost::enable_if<boost::is_same<typename boost::make_unsigned<vT>::type, unsigned char> >::type> {
		enum { size_diff = sizeof(unsigned) - sizeof(unsigned char) };
		typedef typename boost::make_unsigned<vT>::type utype;
		static unsigned clz(utype value) {
			return __builtin_clz(value << (size_diff * 8));
		}
	};

	/*
	 * @brief  Execute the counting.
	 * @param  value  the value to be analyzed
	 * @return the number of leading '0'-bits in @a val
	 */
	unsigned operator()(T value) const
	{
		// Special case; this is needed.
		if (value == 0)
			return static_cast<unsigned>(sizeof(T) * 8);

		return selector<T>::clz(value);
	}
};
#endif  // __GNUC__
#endif  // (BOOST_VERSION >= 103500)

/**
 * @brief  Function adapter for easy usage of ClzFunc.
 *
 * Being a non-member function, this function allows omitting the
 * template parameter of ClzFunc.
 *
 * Example usage:
 * @code
 * int value = 0x00ffffff;
 * unsigned leadingZeroes = clz(value);
 * assert(leadingZeroes == 8);
 * @endcode
 *
 * @param  value  the value to analyze
 * @return the number of leading '0'-bits in @a value
 */
template <typename T>
inline unsigned clz(T value)
{
	ClzFunc<T> func;
	return func(value);
}


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_XMATHCXX_H
