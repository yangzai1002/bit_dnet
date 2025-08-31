/**
 * @file
 * @brief  Interface to class template TimedBuffer::Interpolator.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_TIMED_BUFFER_INTERPOLATOR_H
#define CNGICUVC_COMMON_TIMED_BUFFER_INTERPOLATOR_H


#include <common++/search_policies.h>
#include <common++/timed_buffer.h>
#include <common++/xmathcxx.h>

#include <iostream>
#include <cmath>
#include <cstddef>


namespace cngicuvc
{
namespace common
{


//#define DO_DEBUG

#ifdef DO_DEBUG
# define DEBUG(...)  fprintf(stderr, __VA_ARGS__)
#else
# define DEBUG(...)
#endif


/**
 * @brief  A function object for returning the lower bound of two TimedValues.
 *
 * This is an interpolate policy class to be used as template argument to class TimedBuffer::Interpolator.
 *
 * Being tasked with interpolating two instances of TimedBuffer::TimedValue, it simply returns
 * the one with the lower timestamp.
 */
template <typename T>
struct LowerBound
{
	/** Shortcut name. */
	typedef typename TimedBuffer<T>::TimedValue value_type;

	/**
	 * @brief  Return the lower bound of @a start and @a end, ie. return @a start.
	 *
	 * @param  timestamp  not used
	 * @param[out]  result  pointer for result
	 * @param  start  start point
	 * @param  end  not used
	 */
	void operator()(timestamp_t timestamp, value_type* result, const value_type& start, const value_type& end) const {
		(void)timestamp;  // not used
		(void)end;        // not used
		*result = start;
	}
};

/**
 * @brief  A function object for returning the upper bound of two TimedValues.
 *
 * This is an interpolate policy class to be used as template argument to class TimedBuffer::Interpolator.
 *
 * Being tasked with interpolating two instances of TimedBuffer::TimedValue, it simply returns
 * the one with the higher timestamp.
 * This can be useful, for instance, if the caller wants to retrieve a value with a specific
 * timestamp that is known to be available in the TimedBuffer. Because any valid search policy
 * returns the entry with the lowest timestamp that is higher than or equal to the requested
 * timestamp, UpperBound is guaranteed to return an exact match for a timestamp that is indeed
 * available in the TimedBuffer.
 *
 * However, be aware that a TimedBuffer::Interpolator cannot retrieve the very first entry
 * of a TimedBuffer at all, even if it is an exact match.
 *
 * Example:
 * @code
 * TimedBuffer<double> tb(10);
 * tb.addValue(0.0, 1);          // Interpolator cannot retrieve the very first entry in a TimedBuffer, so must add at least one more entry
 * tb.addValue(42.0, 12345678);
 *
 * TimedBuffer<double>::Interpolator<UpperBound, LinearSearch> tbi = tb.getInterpolator<UpperBound, LinearSearch>();
 * TimedBuffer<double>::TimedValue tv;
 * int ret = tbi.get(12345678, &tv);
 * assert(ret == 0);
 * assert(tv.timestamp == 12345678);
 * assert(tv.value == 42.0);     // for demonstration only; might not be exactly equal, due to the properties of floating-point math
 * @endcode
 */
template <typename T>
struct UpperBound
{
	/** Shortcut name. */
	typedef typename TimedBuffer<T>::TimedValue value_type;

	/**
	 * @brief  Return the upper bound of @a start and @a end, ie. return @a end.
	 *
	 * @param  timestamp  not used
	 * @param[out]  result  pointer for result
	 * @param  start  not used
	 * @param  end  end point
	 */
	void operator()(timestamp_t timestamp, value_type* result, const value_type& start, const value_type& end) const {
		(void)timestamp;  // not used
		(void)start;      // not used
		*result = end;
	}
};

/**
 * @brief  A function object for performing linear interpolation on TimedValues.
 *
 * This is an interpolate policy class to be used as template argument to class TimedBuffer::Interpolator.
 *
 * It performs linear interpolation between @a start and @a end.
 *
 * The type T must support addition and subtraction as well as multiplication with double.
 */
template <typename T>
struct LinearInterpolate
{
	/** Shortcut name. */
	typedef typename TimedBuffer<T>::TimedValue value_type;

	/**
	 * @brief  Perform linear interpolation between @a start and @a end.
	 *
	 * @param  timestamp  target timestamp
	 * @param[out]  result  pointer for interpolation result
	 * @param  start  start point, with start.timestamp < timestamp
	 * @param  end  end point, with end.timestamp >= timestamp
	 */
	void operator()(timestamp_t timestamp, value_type* result, const value_type& start, const value_type& end) const {
		const timestamp_diff_t gap = end.timestamp - start.timestamp;
		const double nominator = static_cast<double>(timestamp - start.timestamp);
		const double denominator = static_cast<double>(gap);
		const double t = nominator / denominator;

		const T res = start.value + ((end.value - start.value) * t);
		result->value = res;
		result->timestamp = timestamp;
	}
};

/**
 * @brief  A function object for performing cosine interpolation on TimedValues.
 *
 * This is an interpolate policy class to be used as template argument to class TimedBuffer::Interpolator.
 *
 * It performs cosine interpolation between @a start and @a end using the formula
 * @f$ v = \mathrm{start.value} \cdot \left( 1 - \frac{1 - cos(t\cdot\pi)}{2} \right) + \mathrm{end.value} \cdot \frac{1 - cos(t\cdot\pi)}{2} @f$
 * with @em t being the fraction of @a timestamp inside the range (start..end].
 *
 * The type T must support addition as well as multiplication with double.
 */
template <typename T>
struct CosineInterpolate
{
	/** Shortcut name. */
	typedef typename TimedBuffer<T>::TimedValue value_type;

	/**
	 * @brief  Perform cosine interpolation between @a start and @a end.
	 *
	 * @param  timestamp  target timestamp
	 * @param[out]  result  pointer for interpolation result
	 * @param  start  start point, with start.timestamp < timestamp
	 * @param  end  end pointer, with end.timestamp >= timestamp
	 */
	void operator()(timestamp_t timestamp, value_type* result, const value_type& start, const value_type& end) const {
		const timestamp_diff_t gap = end.timestamp - start.timestamp;
		const double nominator = static_cast<double>(timestamp - start.timestamp);
		const double denominator = static_cast<double>(gap);
		const double t = nominator / denominator;

		const T mu = (1.0 - cos(t * M_PI)) / 2.0;
		const T res = (start.value * (1.0 - mu) + end.value * mu);
		result->value = res;
		result->timestamp = timestamp;
	}
};


/**
 * @brief  A random-access accessor class for TimedBuffer with interpolation capability.
 *
 * This class can be used to retrieve items from the TimedBuffer
 * from specific timestamps.@n
 * The interpolator object will perform interpolation in order to
 * satisfy the demand for the value of a specific timestamp as
 * good as possible. The interpolation method can (and, in fact,
 * must) be specified by the user.
 *
 * Additionally, the user must specify a function object that performs
 * the search inside the TimedBuffer for a nearest match on which the
 * interpolation policy is to be applied.
 */
template <typename T>
template <
	 template <typename> class interpolateT
	,template <typename> class searchT
>
class TimedBuffer<T>::Interpolator
{
	const TimedBuffer<T>* mBuffer;          ///< the underlying TimedBuffer
	size_t mSize;                           ///< convenience shortcut for mBuffer->mRingSize
	interpolateT<T> mInterpolate;           ///< function object for performing interpolation
	searchT<T> mSearch;                     ///< function object for performing search for timestamp

public:
	/**
	 * @brief   Possible return codes for the methods of this class.
	 */
	enum eReturnValue {
		  OK            =  0    ///< no error
		, ERROR         = -1    ///< general error
	//      , UNUSED        = -2    ///< reserved, avoid confusion with Reader::eReturnValue
	//      , UNUSED        = -3    ///< reserved, avoid confusion with Reader::eReturnValue
		, TOO_EARLY     = -4    ///< timestamp later than newest buffer value requested
		, TOO_LATE      = -5    ///< timestamp older than oldest buffer value requested
	};

public:
	/**
	 * @brief   Construct a new, invalid instance.
	 *
	 * The created instance is not associated with any TimedBuffer;
	 * you need to call TimedBuffer::getInterpolator() in order to get
	 * a valid instance, or assign a valid instance to this one.
	 */
	Interpolator()
		: mBuffer(0)
		, mSize(0)
		, mInterpolate()
		, mSearch()
	{
	}

	/**
	 * @brief   Copy constructor.
	 * @param   other  another instance
	 */
	Interpolator(const Interpolator& other)
		: mBuffer(other.mBuffer)
		, mSize(other.mSize)
		, mInterpolate(other.mInterpolate)
		, mSearch(other.mSearch)
	{
	}

	/**
	 * @brief   Assignment operator.
	 * @param   other  another instance
	 * @return  updated *this
	 */
	Interpolator& operator=(const Interpolator& other)
	{
		mBuffer = other.mBuffer;
		mSize = other.mSize;
		mInterpolate = other.mInterpolate;
		mSearch = other.mSearch;
		return *this;
	}

	/**
	 * @brief   Construct a new instance for the specified TimedBuffer.
	 *
	 * This constructor is usually only called by class TimedBuffer
	 * via its TimedBuffer::getInterpolator() method.
	 *
	 * @param   buffer  pointer to underlying TimedBuffer
	 * @param   interpolate  an instance of the interpolation policy
	 * @param   search  an instance of the search policy
	 */
	explicit Interpolator(const TimedBuffer<T>* buffer, const interpolateT<T>& interpolate = interpolateT<T>(), const searchT<T>& search = searchT<T>())
		: mBuffer(buffer)
		, mSize(buffer->mRingSize)
		, mInterpolate(interpolate)
		, mSearch(search)
	{
	}

	/**
	 * @brief   Return pointer to underlying TimedBuffer.
	 *
	 * This method returns a pointer to the TimedBuffer from which this
	 * Interpolator instance has originated. If no TimedBuffer is associated
	 * with this Interpolator instance, 0 is returned.
	 *
	 * @return  pointer to underlying TimedBuffer, or 0 if not associated
	 */
	inline const TimedBuffer<T>* getBuffer() const;

	/**
	 * @brief   Get a TimedValue that is interpolated at the given timestamp.
	 *
	 * First, the position which best matches the specified timestamp
	 * is searched, using the search policy of this Interpolator. The
	 * search policy searches for a TimedValue whose timestamp is equal to
	 * or higher than @a timestamp.
	 * Please note that the complexity of this search operation depends
	 * on the search policy used and might be O(n) (for LinearSearch),
	 * O(log n) (for BinarySearch), or entirely different.
	 *
	 * Values will be interpolated between the two adjacent entries in the
	 * buffer, i.e. the one found by the search policy and the one before
	 * that.
	 *
	 * Note that on return from this function, @a value->timestamp might
	 * be unequal to @a timestamp, depending on the interpolation policy
	 * used.
	 *
	 * Also, note that the very first entry in the TimedBuffer cannot be
	 * retrieved with an Interpolator object.
	 *
	 * @param   timestamp  timestamp for which a TimedValue is requested.
	 * @param[out]  value  the interpolated value
	 * @retval  OK  interpolation was executed, @a value contains a valid TimedValue
	 * @retval  TOO_EARLY  the timestamp is too early, there was no value older than
	 * the given timestamp and therefore, no interpolation could be done
	 * @retval  TOO_LATE  the timestamp is too old, there was no value more recent
	 * than the given timestamp and therefore and no interpolation could be done
	 */
	int get(timestamp_t timestamp, TimedValue* value);
};

template <typename T>
template <
	 template <typename> class interpolateT
	,template <typename> class searchT
>
const TimedBuffer<T>* TimedBuffer<T>::Interpolator<interpolateT, searchT>::getBuffer() const
{
	return mBuffer;
}

template <typename T>
template <
	 template <typename> class interpolateT
	,template <typename> class searchT
>
int TimedBuffer<T>::Interpolator<interpolateT, searchT>::get(timestamp_t timestamp, TimedValue* value)
{
	ScopedLock lock(mBuffer->mMutex);

	const size_t used = mBuffer->mUsed;
	if (used == 0) {
		// This case would be problematic down below, so we're checking for it here.
		DEBUG("## find: buffer has no values at all yet\n");
		return TOO_EARLY;       // requested timestamp not yet available in buffer
	}

	const size_t head = mBuffer->mHead;
	// Index to newest buffer entry. This is always (head - 1), but cropped to buffer bounds.
	// Buffer bounds are taken as [0..mSize) here (ie, without considering 'used'), because
	// any cropping will only happen when (used == mSize) anyway.
	const size_t newest = dec_mod(head, mSize);
	// Index to tail (ie, oldest entry still in buffer).
	// Usually tail equals head, except when the buffer has not been fully filled yet.
	size_t tail = head;
	if (used != mSize)
		tail = (head - used + mSize) % mSize;
	DEBUG("find: Getting at %lld (head=%zu,used=%zu,tail=%zu,newest=%zu)\n", timestamp, head, used, tail, newest);

	const std::vector<TimedValue>& ringBuffer = mBuffer->mRingBuffer;

//	// this would have to be done to handle the special case of 'timestamp' being found
//	// at the very buffer start (ie, oldest value in buffer)
//	// Currently, we return TOO_LATE in this case.
//	// --> If we're doing this, some interpolateT<> tricks might become impossible,
//	//     because the interpolateT is not being called in this case
//	if (timestamp == ringBuffer[tail].timestamp) {
//		*value = ringBuffer[tail];
//		return OK;
//	}
	// Check whether the requested timestamp is in the current buffer range at all.
	if (timestamp > ringBuffer[newest].timestamp) {
		DEBUG("## find: requested timestamp %lld is newer than newest in buf (%lld)\n", timestamp, ringBuffer[newest].timestamp);
		return TOO_EARLY;       // requested timestamp not yet available in buffer
	}
	if (timestamp <= ringBuffer[tail].timestamp) {
		// Even if the timestamp at 'tail' matches 'timestamp' exactly, we return TOO_LATE - it
		// would not be possible to interpolate between it and its "left" (ie, older) neighbor,
		// because there is no "left" neighbor.
		DEBUG("## find: requested timestamp %lld is older than oldest in buf (%lld)\n", timestamp, ringBuffer[tail].timestamp);
		return TOO_LATE;        // requested timestamp not available in buffer anymore
	}

	// Determine range in which to search for the requested timestamp.
	// The searchT gets an iterator-like range, that is: [start,end).
	size_t found = 0;
	size_t lower_bound;
	size_t upper_bound;
	const timestamp_t first = ringBuffer[0].timestamp;              // first used entry
	if (first <= timestamp) {
		// Search in [0..head).
		// Since I want the upper bound of a full buffer to point +beyond+ the buffer end,
		// I cannot use 'head' (which is always cropped), so I'm using (newest + 1).
		lower_bound = 0;
		upper_bound = newest + 1;
		DEBUG("find: searching at buffer-start: [%zu,%zu)\n", lower_bound, upper_bound);
	} else if (timestamp <= ringBuffer[used - 1].timestamp) {       // last used entry (might be same as first)
		// Search in [tail..used).
		lower_bound = tail;
		upper_bound = used;
		DEBUG("find: searching at buffer-end: [%zu,%zu)\n", lower_bound, upper_bound);
		assert(used == mSize);  // because the buffer obviously has already looped at least once
	} else {
		// The target timestamp lies at the wrap-around point of the ring buffer.
		DEBUG("find: searching -> taking past-end-of-buffer: %zu\n", used);
		assert(used == mSize);  // because the buffer obviously has already looped at least once
		found = used;           // avoid performing the search, since we already know the exact position
		lower_bound = upper_bound = 0;     // only neede to avoid gcc warning
	}
	if (found != used)
		found = mSearch(ringBuffer, timestamp, lower_bound, upper_bound);
//	assert(found != 0 || used == mSize);
	DEBUG("get: found target pos. at +%zu (but starting with offset -1)\n", found);
	// The searchT always gives us the index to the element that is +greater or equal+ to timestamp;
	// this means that our lower bound for the interpolation (which shall be lower than timestamp)
	// is the element before that.
	found = dec_mod(found, mSize);
	DEBUG("get: starting with offset %zu\n", found);

	const TimedValue* before = &ringBuffer[found];
	DEBUG("get: before is (%lld,%d)\n", before->timestamp, before->value);
	const TimedValue* after;
	if (++found != mSize) {
		after = before + 1;
		DEBUG("get: ++found %zu != size %zu -> after = (%lld,%d)\n", found, mSize, after->timestamp, after->value);
	} else {
		after = &ringBuffer[0];
		DEBUG("get: ++found %zu == size %zu -> after = (%lld,%d)\n", found, mSize, after->timestamp, after->value);
	}

	assert(before->timestamp < timestamp);
	assert(timestamp <= after->timestamp);

	mInterpolate(timestamp, value, *before, *after);

	lock.unlock();

	return OK;
}


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_TIMED_BUFFER_INTERPOLATOR_H
