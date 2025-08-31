/**
 * @file
 * @brief  Helper classes for STL algorithms.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_STLHELPER_H
#define CNGICUVC_COMMON_STLHELPER_H


#include <functional>


namespace cngicuvc
{
namespace common
{


/**
 * @brief  Function object for deleting specified object.
 *
 * This function object simplifies deletion of object lists via for_each or transform.
 * It is suitable for std::for_each() as well as std::transform()).
 *
 * For example, to delete all objects of type @c Object in @a list:
 * @code
 * for_each(list.begin(), list.end(), Deleter<Object>());
 * list.clear();
 * @endcode
 * or:
 * @code
 * transform(list.begin(), list.end(), list.begin(), Deleter<Object>());
 * list.clear();
 * @endcode
 */
template <typename T>
struct Deleter : public std::unary_function<T*, T*>
{
	/**
	 * @brief  Call operator delete on object argument.
	 *
	 * @pre t points to dynamically allocated memory that has been
	 *      allocated with new, or is 0
	 * @post t is 0
	 * @post the dynamically allocated memory pointed to by t has been deleted
	 *
	 * @param  t  the object to delete
	 * @return 0
	 */
	T* operator()(T* t) const
	{
		delete t;
		return 0;
	}
};

/**
 * @brief  Function adapter object for applying an unary predicate functor on a dereferenced type.
 *
 * This class can be used, for instance, for performing STL algorithms
 * on containers of iterators or any other dereferencable type:
 * @code
 * vector<list<bool>::iterator> vec;
 * // ...fill vector with iterators into some list<bool>...
 *
 * // Count elements that are not logically true, ie. all values that are false.
 * int g = std::count_if(vec.begin(), vec.end(), UnaryDeref<std::logical_not<int> >());
 * @endcode
 * For ease of use, the unary_deref() function template may be used instead of
 * instantiating the UnaryDeref class template directly.
 */
template <typename UnaryPredicateT>
class UnaryDeref : public std::unary_function<typename UnaryPredicateT::argument_type, bool>
{
	UnaryPredicateT mPred;

public:
	/**
	 * @brief  Construct a new instance of this class.
	 * @param  pred  an STL-compatible unary predicate functor
	 */
	explicit UnaryDeref(const UnaryPredicateT& pred = UnaryPredicateT())
		: mPred(pred)
	{ }

	/**
	 * @brief  Apply predicate to dereferenced argument.
	 * @param  v  argument to predicate @a pred
	 * @retval true  if pred(*v) is true
	 * @retval false  if pred(*v) is false
	 */
	template <typename T>
	bool operator()(const T& v) const
	{
		return mPred(v.operator*());
	}
};

/**
 * @brief  Function adapter object for applying a binary predicate functor on dereferenced types.
 *
 * This class can be used, for instance, for performing STL algorithms
 * on containers of iterators or any other dereferencable type:
 * @code
 * vector<list<bool>::iterator> vec;
 * // ...fill vector with iterators into some list<bool>...
 *
 * // Sort vector based on the +contents+ of its iterators (ie. the dereferenced iterators).
 * std::sort(vec.begin(), vec.end(), BinaryDeref<std::less<int> >());
 * @endcode
 * For ease of use, the binary_deref() function template may be used instead of
 * instantiating the BinaryDeref class template directly.
 */
template <typename BinaryPredicateT>
class BinaryDeref : public std::binary_function<typename BinaryPredicateT::first_argument_type, typename BinaryPredicateT::second_argument_type, bool>
{
	BinaryPredicateT mPred;

public:
	/**
	 * @brief  Construct a new instance of this class.
	 * @param  pred  an STL-compatible binary predicate functor
	 */
	explicit BinaryDeref(const BinaryPredicateT& pred = BinaryPredicateT())
		: mPred(pred)
	{ }

	/**
	 * @brief  Apply predicate to dereferenced argument.
	 * @param  v  first argument to predicate @a pred
	 * @param  w  second argument to predicate @a pred
	 * @retval true  if pred(*v, *w) is true
	 * @retval false  if pred(*v, *w) is false
	 */
	template <typename T1, typename T2>
	bool operator()(const T1& v, const T2& w) const
	{
		return mPred(v.operator*(), w.operator*());
	}
};

template <class PredicateT>
inline BinaryDeref<PredicateT> binary_deref(const PredicateT& pred = PredicateT())
{
	return BinaryDeref<PredicateT>(pred);
}

template <class PredicateT>
inline UnaryDeref<PredicateT> unary_deref(const PredicateT& pred = PredicateT())
{
	return UnaryDeref<PredicateT>(pred);
}


/**
 * @brief  Function adapter object for "calling" the specified argument.
 *
 * This adapter takes its argument, @a f, and performs a function call
 * on it, either directly (if @a f is a function pointer), or by calling
 * @c operator() on it.
 *
 * For example, to call <tt>void operator()()</tt> on each object in a list,
 * use:
 * @code
 * std::for_each(list.begin(), list.end(), make_apply<void>());
 * @endcode
 */
template <typename T>
struct Apply0
{
	typedef T result_type;

	template <typename funcT>
	result_type operator()(funcT& f) const
	{
		return f();
	}
};

// Legacy version of Apply0<>; do not use in new code.
template <typename T>
struct Apply
{
	typedef T result_type;

	template <typename funcT>
	result_type operator()(funcT& f) const
	{
		return f();
	}
};

// Version with one argument.
// Use as in:
//   std::for_each(list.begin(), list.end(), make_apply<void>(a));
template <typename T, typename A1>
struct Apply1 : public std::unary_function<A1, T>
{
	typedef T result_type;
	typedef A1 argument_type;

	A1& mArg;

	Apply1(A1& arg)
		: mArg(arg)
	{ }

	template <typename funcT>
	T operator()(funcT& f) const {
		f(mArg);
	}
};

// Version with two arguments.
// Use as in:
//   std::for_each(list.begin(), list.end(), make_apply<void>(a, b));
template <typename T, typename A1, typename A2>
struct Apply2 : public std::binary_function<A1, A2, T>
{
	typedef T result_type;
	typedef A1 first_argument_type;
	typedef A2 second_argument_type;

	A1& mArg1;
	A2& mArg2;

	Apply2(A1& arg1, A2& arg2)
		: mArg1(arg1), mArg2(arg2)
	{ }

	template <typename funcT>
	T operator()(funcT& f) const {
		f(mArg1, mArg2);
	}
};

template <typename T>
static Apply0<T> make_apply()
{
	return Apply0<T>();
}

template <typename T, typename A1>
static Apply1<T,A1> make_apply(A1& a1)
{
	return Apply1<T,A1>(a1);
}

template <typename T, typename A1, typename A2>
static Apply2<T,A1,A2> make_apply(A1& a1, A2& a2)
{
	return Apply2<T,A1,A2>(a1, a2);
}


// see also lambda/detail/function_adaptors.hpp


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_STLHELPER_H
