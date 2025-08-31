/**
 * @file
 * @brief  Interface to TimedBuffer::Interpolator search policies.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_SEARCH_POLICIES_H
#define CNGICUVC_COMMON_SEARCH_POLICIES_H


#include <common++/timed_buffer.h>

#include <common/timestamp.h>

#include <vector>
#include <algorithm>
#include <functional>
#include <cstddef>


namespace cngicuvc
{
namespace common
{


#ifndef DEBUG
#define DEBUG(...)
#endif


/**
 * @brief  A search policy performing a forward linear search inside a TimedBuffer.
 *
 * This is a search policy class to be used as template argument to class TimedBuffer::Interpolator.
 */
template <typename T>
struct LinearSearch
{
	/** Shortcut name. */
	typedef typename TimedBuffer<T>::TimedValue value_type;

	/**
	 * @brief  Execute the search.
	 *
	 * This method searches the range [start..pastEnd) for a TimedValue whose
	 * timestamp is equal to or higher than @a timestamp. The search starts
	 * at index @a start.
	 *
	 * @param  buffer  the underlying TimedBuffer
	 * @param  timestamp  the timestamp being sought
	 * @param  start  buffer index of start of range
	 * @param  pastEnd  first buffer index beyond end of range
	 * @return index to found TimedValue
	 */
	size_t operator()(const std::vector<value_type>& buffer, timestamp_t timestamp, size_t start, size_t pastEnd) const {
		for (size_t idx = start; idx < pastEnd; ++idx) {
			DEBUG("Linear: checking %zu (%lld)...\n", idx, buffer[idx].timestamp);
			if (buffer[idx].timestamp >= timestamp) {
				DEBUG("Linear: found at index +%zu: timestamp %lld >= wanted %lld.\n", idx, buffer[idx].timestamp, timestamp);
				return idx;
			}
		}
		DEBUG("Linear: not found; must be past last value\n");
		return pastEnd;
	}
};

/**
 * @brief  A search policy performing a backwards linear search inside a TimedBuffer.
 *
 * This is a search policy class to be used as template argument to class TimedBuffer::Interpolator.
 */
template <typename T>
struct ReverseLinearSearch
{
	/** Shortcut name. */
	typedef typename TimedBuffer<T>::TimedValue value_type;

	/**
	 * @brief  Execute the search.
	 *
	 * This method searches the range [start..pastEnd) for a TimedValue whose
	 * timestamp is equal to or higher than @a timestamp. The search starts
	 * at index (@a pastEnd - 1).
	 *
	 * @param  buffer  the underlying TimedBuffer
	 * @param  timestamp  the timestamp being sought
	 * @param  start  buffer index of start of range
	 * @param  pastEnd  first buffer index beyond end of range
	 * @return index to found TimedValue
	 */
	size_t operator()(const std::vector<value_type>& buffer, timestamp_t timestamp, size_t start, size_t pastEnd) const {
		for (size_t idx = pastEnd; idx != start; --idx) {
			DEBUG("Reverse: checking %zu (%lld)...\n", idx-1, buffer[idx-1].timestamp);
			if (buffer[idx-1].timestamp < timestamp) {
				DEBUG("Reverse: found at index +%zu: timestamp %lld < wanted %lld.\n", idx-1, buffer[idx-1].timestamp, timestamp);
				return idx;     // must return index of first value that is >= wanted
			}
		}
		DEBUG("Reverse: not found; must be the very first value\n");
		return 0;
	}
};

/**
 * @brief  A search policy performing a binary search inside a TimedBuffer.
 *
 * This is a search policy class to be used as template argument to class TimedBuffer::Interpolator.
 */
template <typename T>
struct BinarySearch
{
	/** Shortcut name. */
	typedef typename TimedBuffer<T>::TimedValue value_type;

	/**
	 * @brief  Execute the search.
	 *
	 * This method searches the range [start..pastEnd) for a TimedValue whose
	 * timestamp is equal to or higher than @a timestamp.
	 *
	 * @param  buffer  the underlying TimedBuffer
	 * @param  timestamp  the timestamp being sought
	 * @param  start  buffer index of start of range
	 * @param  pastEnd  first buffer index beyond end of range
	 * @return index to found TimedValue
	 */
	size_t operator()(const std::vector<value_type>& buffer, timestamp_t timestamp, size_t start, size_t pastEnd) const {
		DEBUG("in StlSearch for %lld between [%zu,%zu)\n", timestamp, start, pastEnd);

		typedef typename std::vector<value_type>::const_iterator it_type;
		it_type start_it = buffer.begin();
		std::advance(start_it, start);
		it_type end_it = buffer.begin();
		std::advance(end_it, pastEnd);

		value_type value;
		value.timestamp = timestamp;
		it_type it = std::lower_bound(start_it, end_it, value, MyLessCompare());
		// std::lower_bound() returns the +first+ container element at which 'value' could be +inserted+
		// without altering the container's ordering.
		// eg. with {10, 20, 20, 30} -> lower_bound(..,20) (or ..,11 through ..,19) returns the first '20' element.
		// If 'value' is greater than each element in container, it returns end()
		DEBUG("__found: timestamp %lld >= wanted %lld.\n", it->timestamp, timestamp);
		const ssize_t offset = it - buffer.begin();
		return static_cast<size_t>(offset);
	}

private:
	// Implement Strict Weak Ordering for TimedValue.
	struct MyLessCompare : public std::binary_function<value_type, value_type, bool>
	{
		bool operator()(const value_type& v1, const value_type& v2) const {
			return (v1.timestamp < v2.timestamp);
		}
	};
};

/**
 * @brief  A search policy that tries to guess the position in a TimedBuffer, assuming equidistant timestamps.
 *
 * This is a search policy class to be used as template argument to class TimedBuffer::Interpolator.
 *
 * The position is guessed based on the assumption that the TimedValues in the TimedBuffer
 * have approximately equidistant timestamps.
 * After the initial guess, the search continues with a linear search, either
 * forwards or backwards.
 */
template <typename T>
struct DirectedSearch
{
	/** Shortcut name. */
	typedef typename TimedBuffer<T>::TimedValue value_type;

	/**
	 * @brief  Execute the search.
	 *
	 * This method searches the range [start..pastEnd) for a TimedValue whose
	 * timestamp is equal to or higher than @a timestamp.
	 *
	 * @param  buffer  the underlying TimedBuffer
	 * @param  timestamp  the timestamp being sought
	 * @param  start  buffer index of start of range
	 * @param  pastEnd  first buffer index beyond end of range
	 * @return index to found TimedValue
	 */
	size_t operator()(const std::vector<value_type>& buffer, timestamp_t timestamp, size_t start, size_t pastEnd) const {
		DEBUG("Directed: searching in [%zu..%zu) for %lld...\n", start, pastEnd, timestamp);
		DEBUG("Directed: start has %lld, end has %lld\n", buffer[start].timestamp, buffer[pastEnd-1].timestamp);
		const timestamp_diff_t fullRange = buffer[pastEnd-1].timestamp - buffer[start].timestamp;
		if (fullRange == 0)
			return start;   // only one entry available, so this must be it!
		const timestamp_diff_t diffToWanted = timestamp - buffer[start].timestamp;
		const double t = static_cast<double>(diffToWanted) / static_cast<double>(fullRange);
		DEBUG("Directed: Using %lld / %lld = %f\n", diffToWanted, fullRange, t);
		const double estimate = (double)start + t * static_cast<double>(pastEnd - start);
		DEBUG("Directed: estimate = %f\n", estimate);
		size_t guess = static_cast<size_t>(estimate);             // this seems to be the fastest
		DEBUG("Directed: guess index = %zu\n", guess);
		// Sometimes (when I'm searching exactly for the most recent timestamp) 'guess' equals 'pastEnd',
		// which must not occur.
		guess = (guess > pastEnd - 1 ? pastEnd - 1 : guess);

		if (timestamp >= buffer[guess].timestamp) {
			DEBUG("Directed: wanted %lld is >= guessed %lld\n", timestamp, buffer[guess].timestamp);
			DEBUG("Directed: now searching linearly forward in [%zu..%zu)\n", guess, pastEnd);
			return linearSearch(buffer, timestamp, guess, pastEnd);
		} else {
			DEBUG("Directed: wanted %lld is < guessed %lld\n", timestamp, buffer[guess].timestamp);
			DEBUG("Directed: now searching linearly backwards in [%zu..%zu)\n", start, guess+1);
			return reverseLinearSearch(buffer, timestamp, start, guess+1);
		}

		return guess;
	}
	LinearSearch<T> linearSearch;
	ReverseLinearSearch<T> reverseLinearSearch;
};


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_SEARCH_POLICIES_H
