/**
 * @file
 * @brief  Interface to class TimedBuffer.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_TIMED_BUFFER_H
#define CNGICUVC_COMMON_TIMED_BUFFER_H


#include <common++/mutex.h>
#include <common++/scoped_lock.h>
#include <common++/xmathcxx.h>

#include <logger/logger.h>
#include <common/timestamp.h>

#include <string>
#include <vector>
#include <cassert>


namespace cngicuvc
{
namespace common
{


/**
 * @brief  A ring buffer that stores arbitrary values with associated timestamps.
 *
 * This class provides storage of arbitrary values (of the templated type)
 * along with a timestamp. Each value together with its timestamp form a
 * TimedBuffer::TimedValue structure that can be retrieved by different means;
 * see below for details.
 *
 * The timestamp part is expected to be a number of microseconds since some
 * %common prior point in time and must be strictly increasing when entering
 * values into the TimedBuffer. That means that the TimedValue
 * of the TimedBuffer are always strictly sorted by their timestamp part.@n
 * No restrictions of any kind are imposed on the value part. However, be
 * aware that any values that are put into the buffer are copied by value.
 * So, if you intend to put large objects into the buffer, consider storing
 * them as pointers only.
 *
 * Using a TimedBuffer::Reader or an TimedBuffer::Interpolator, users can
 * query the TimedBuffer sequentially (using a Reader) or indexed with
 * a timestamp (using an Interpolator). See these classes' documentation
 * for details on their usage.
 *
 * All values (as well as the timestamps) are stored by value. If their data
 * type is getting too large, performance will degrade because of excessive
 * copying taking place.
 * When storing "large" data types, consider storing only smart pointers
 * to them.
 */
template <typename T>
class TimedBuffer
{
public:
	/**
	 * @brief  Possible return codes for the methods of this class.
	 */
	enum eReturnValue {
		  OK            =  0            ///< no error
		, ERROR         = -1            ///< general error
	};

	/**
	 * @brief  The data type that is stored in a TimedBuffer.
	 *
	 * The @a timestamp part is meant to define the acquisition time of @a value
	 * and must be unique throughout each whole TimedBuffer instance.
	 */
	struct TimedValue
	{
		typedef T value_type;

		/**
		 * @brief Default constructor, needed for compatibility with STL containers.
		 *
		 * This constructor initializes the timestamp part to -1, invalidating it.
		 */
		TimedValue()
			: value()
			, timestamp(-1)
		{ }

		T value;                        ///< the value itself
		timestamp_t timestamp;          ///< timestamp, or -1 for 'uninitialized'
	};

public:
	/**
	 * @brief  A bidirectional accessor class for TimedBuffer that retrieves values sequentially.
	 *
	 * This class can be used to retrieve items from the TimedBuffer
	 * in a way similar to a bidirectional STL iterator.
	 * It is not an iterator, though, since its semantics differ from
	 * those of iterators in subtle ways because of the looping behavior
	 * of the ring buffer.@n
	 * In particular, retrieving an element from the TimedBuffer
	 * by means of a perfectly valid Reader can result in no valid value
	 * being returned, because the buffer may have looped in the meantime,
	 * overwriting the value pointed to by the Reader. The Reader
	 * recognizes this and returns an error code in this case.@n
	 * Therefore, any retrieval of buffer elements must be followed
	 * by a check for validity of the value, by checking the return codes
	 * of the Reader's various @c get*() methods.
	 *
	 * Another difference to STL iterators is that an iterator points
	 * @em to an element, whereas a Reader points @em between elements.
	 * In practice, this distinction means that once you retrieved a
	 * value using a Reader, the Reader's state has changed. Thus, in order
	 * to read the same value twice, you have to alternate calls to getNext()
	 * and getPrevious(). Additionally, a Reader maintains information
	 * about the TimedBuffer whence it originated, so it is able to
	 * detect buffer overflows. This is why every call to one of the
	 * @c get*() methods should check their return codes.
	 *
	 * A Reader object does not modify the underlying TimedBuffer in any
	 * way; it is a pure read-only accessor.
	 *
	 * Example usage:
	 * @code
	 *   TimedBuffer<double> buffer(1024, "voltages");
	 *   [... fill buffer, possibly in some other thread ...]
	 *   TimedBuffer<double>::Reader rd = buffer.getReader();
	 *   TimedBuffer<double>::TimedValue tv;
	 *   do {
	 *     int ret = rd.getNext(&tv);
	 *     if (ret == 0) {
	 *       printf("Read value: %f @%lld\n", tv.value, tv.timestamp);
	 *     } else {
	 *       printf("Failed to read value (code %d)\n", ret);
	 *     }
	 *   } while (ret == 0);
	 * @endcode
	 *
	 * A Reader object maintains a "current position" into the TimedBuffer
	 * whence it originated. Upon creation, this current position points
	 * past the most recent entry in the buffer at that time.
	 * Thus, immediately after its creation, getNext() will not yield
	 * any entry (the error code Reader::BUFFER_END is returned
	 * instead), and whether or not getPrevious() returns an entry
	 * depends on whether this buffer contains any entries at all.
	 * If at least one entry is available in the buffer, getPrevious()
	 * will return the most recently added value before instantiation
	 * of this Reader.
	 * Please note that this description assumes that no new
	 * values are being written to the buffer concurrently.
	 * If that is the case, getNext() may well return a valid entry,
	 * whereas getPrevious() might not (if a full buffer size's
	 * worth of values has been written in the meantime, thereby
	 * invalidating this Reader).@n
	 *
	 * Many typical uses of this class only proceed into one direction,
	 * either forwards or backwards in time. However, it is absolutely
	 * possible to change the direction back and forth at will, until
	 * a call to either getPrevious() or getNext() returns an error.@n
	 * If either getPrevious() or getNext() returned an error, the
	 * Reader must be reinitialized, either by creating it anew (via
	 * TimedBuffer::getReader()), or by jumping to the most recent
	 * entry of the buffer (via getLast()).
	 *
	 * While this class provides thread-safe multiple access to the
	 * same underlying TimedBuffer, an object of this class is itself
	 * not thread-safe, i.e., you should not call any methods
	 * from multiple threads concurrently on the same Reader object,
	 * or undefined behavior may occur.@n
	 * You can, however, access the same TimedBuffer from multiple
	 * threads if every thread uses its own Reader instance.
	 * Every Reader instance will hold its own state, which allows
	 * simultaneous iteration through the TimedBuffer in different threads.
	 *
	 * Please note that Reader instances do not know whether their
	 * underlying TimedBuffer is still available; they are not notified
	 * upon its destruction. Therefore, users should take care to destruct
	 * the TimedBuffer only if all its Reader instances are known to be
	 * inactive.
	 */
	class Reader
	{
		const TimedBuffer<T> *mBuffer;  ///< the underlying TimedBuffer object
		size_t mSize;                   ///< convenience shortcut for mBuffer->mRingSize
		size_t mTail;                   ///< index of item to be returned on first getNext()
		unsigned mLoops;                ///< number of buffer loops at time of Reader creation

		friend class TimedBuffer;

	public:
		/**
		 * @brief  Possible return codes for the methods of this class.
		 */
		enum eReturnValue {
			  OK            =  0    ///< no error
			, ERROR         = -1    ///< general error
			, BUFFER_END    = -2    ///< reached end of buffer
			, BUFFER_LOOPED = -3    ///< buffer has looped
		//	, UNUSED        = -4    ///< reserved, avoid confusion with Interpolator::eReturnValue
		//	, UNUSED        = -5    ///< reserved, avoid confusion with Interpolator::eReturnValue
		};

	public:
		/**
		 * @brief   Construct a new, invalid instance.
		 *
		 * The created instance is not associated with any TimedBuffer;
		 * you need to call TimedBuffer::getReader() in order to get
		 * a valid instance, or assign another, valid instance to this one.
		 */
		Reader()
			: mBuffer(0)
			, mSize(0)
			, mTail(0)
			, mLoops(0)
		{
		}

		/**
		 * @brief  Copy constructor.
		 * @param  other  another instance
		 */
		Reader(const Reader &other)
			: mBuffer(other.mBuffer)
			, mSize(other.mSize)
		{
			ScopedLock lock(other.mBuffer->mMutex);
			mTail = other.mTail;
			mLoops = other.mLoops;
		}

		/**
		 * @brief  Assignment operator.
		 * @param  other  another instance
		 * @return updated *this
		 */
		Reader &operator=(const Reader &other)
		{
			if (this == &other)
				return *this;
			ScopedLock otherLock(other.mBuffer->mMutex);
			mBuffer = other.mBuffer;
			mSize = other.mSize;
			mTail = other.mTail;
			mLoops = other.mLoops;
			return *this;
		}

	private:
		// Only to be used by TimedBuffer::getReader().
		/**
		 * @brief   Construct a new instance for the specified TimedBuffer.
		 *
		 * Upon creation, this Reader will point past the newest entry
		 * in the buffer.
		 * Thus, immediately after its creation, getNext() will not yield
		 * any entry (the error code Reader::BUFFER_END is returned
		 * instead), and whether or not getPrevious() returns an entry
		 * depends on whether this buffer contains any entries at all.
		 * If at least one entry is available in the buffer, getPrevious()
		 * will return the most recently added value before instantiation
		 * of this Reader.@n
		 * Please note that the description above assumes that no new
		 * values are being written to the buffer concurrently.
		 * If that is the case, getNext() may well return a valid entry,
		 * whereas getPrevious() might not (if a full buffer size's
		 * worth of values has been written in the meantime, thereby
		 * invalidating this Reader).@n
		 * This constructor is usually only called by class
		 * TimedBuffer via its getReader() method.
		 *
		 * @param   buffer  pointer to underlying TimedBuffer
		 */
		explicit Reader(const TimedBuffer<T> *buffer)
			: mBuffer(buffer)
			, mSize(buffer->mRingSize)
		{
			ScopedLock lock(mBuffer->mMutex);
			mTail = buffer->mHead;
			mLoops = buffer->mLoops;
		}

	public:
		/**
		 * @brief   Return pointer to underlying TimedBuffer.
		 *
		 * This method returns a pointer to the TimedBuffer from which this
		 * Reader instance has originated. If no TimedBuffer is associated
		 * with this Reader instance, 0 is returned.
		 *
		 * @return  pointer to underlying TimedBuffer, or 0 if not associated
		 */
		inline const TimedBuffer<T>* getBuffer() const;

		/**
		 * @brief   Return newest element with timestamp prior to current position.
		 *
		 * For instance, if the TimedBuffer contains these values at
		 * the time the Reader is being created:
		 * @code
		 * (1000, 42)
		 * (1003, 43)
		 * (1011, 44)
		 * @endcode
		 * Then, assuming no other values are concurrently inserted into it,
		 * calling getPrevious() on this Reader returns
		 * the value (1011, 44). The next two calls of getPrevious()
		 * on this Reader instance will return (1003, 43) and (1000, 42)
		 * respectively.
		 * All subsequent calls will return Reader::BUFFER_END, until
		 * new values are added to the buffer via TimedBuffer::addValue(),
		 * at which point Reader::BUFFER_LOOPED will be returned.
		 *
		 * If values are being added to the buffer concurrently, this does
		 * not change the value retrieval order described above, except
		 * when a full buffer capacity's worth of values have been
		 * added since the last query of this Reader. In this case,
		 * this call returns Reader::BUFFER_LOOPED to indicate that this
		 * data is not available anymore. A new Reader object must then be
		 * created to continue working on the TimedBuffer; the old
		 * instance is no longer suitable for value retrieval.
		 *
		 * Reader::BUFFER_END is returned if no value is available that
		 * has a timestamp lower than the current position's. This is the
		 * case when this Reader already points prior the oldest element
		 * in the buffer.
		 *
		 * The parameter @a value may be 0 if only the return code is of
		 * interest to the caller, but not the actual element data.
		 * A suitable value will still be searched for in the buffer, and
		 * the internal current position decreased, though.
		 *
		 * Return codes in case of errors are always negative.
		 *
		 * @param[out] value  pointer to result
		 * @retval  0  on success
		 * @retval  Reader::ERROR  if an internal error occurred
		 * @retval  Reader::BUFFER_END  if no prior value is available
		 * @retval  Reader::BUFFER_LOOPED  if the buffer has looped
		 */
		inline int getPrevious(TimedValue *value);

		/**
		 * @brief   Return oldest element with timestamp that is past current position.
		 *
		 * This method is analogous to getPrevious(), only it proceeds
		 * forward with regard to timestamps instead of backwards.
		 *
		 * The parameter @a value may be 0 if only the return code is of
		 * interest to the caller, but not the actual element data.
		 * A suitable value will still be searched for in the buffer, and
		 * the internal current position increased, though.
		 *
		 * Return codes in case of errors are always negative.
		 *
		 * @param[out] value  pointer to result
		 * @retval  0  on success
		 * @retval  Reader::ERROR  if an internal error occurred
		 * @retval  Reader::BUFFER_END  if no next value is available
		 * @retval  Reader::BUFFER_LOOPED  if the buffer has looped
		 */
		inline int getNext(TimedValue *value);

		/**
		 * @brief   Return most recent element.
		 *
		 * This call advances the internal current position to point
		 * past the most recent entry in the buffer, and then returns
		 * that to the caller.
		 *
		 * Assuming that no buffer modifications happen in the
		 * meantime, calling getLast() once is equivalent to calling
		 * getNext() repeatedly until Reader::BUFFER_END is returned,
		 * and then returning the entry before that. However, it is
		 * much more efficient than repeatedly calling getNext(),
		 * because it returns in O(1).@n
		 * After invocation of getLast(), the Reader's current position
		 * points past the most recent entry, so subsequent invocations
		 * of getNext() will return Reader::BUFFER_END (again, assuming
		 * that no buffer modifications happen in the meantime).
		 *
		 * If @a advanced is not 0, the number of elements by which
		 * the current position has advanced in order to reach the
		 * most recent element is returned to the caller. The number
		 * returned includes all buffer loops that the Reader has
		 * detected in the meantime.
		 * If no new elements are available in the TimedBuffer, then
		 * no advancement is done, and 0 is written into @a advanced.@n
		 * Skipping elements by means of this method does not prevent
		 * them from being read later via getPrevious() and getNext().
		 *
		 * This call can only fail when it is called before any element
		 * has been added to the buffer (that is, the buffer currently
		 * has no elements at all in it). In this case Reader::BUFFER_END
		 * is returned. Otherwise (i.e., if there is at least one element
		 * in the buffer), this method never fails.
		 * In particular, it never returns Reader::BUFFER_LOOPED,
		 * since the user specifically requested the most recent value
		 * anyway. However, the number of entries returned in
		 * @a advanced is counted including all detected buffer loops.
		 *
		 * The parameter @a value may be 0 if only the return code is
		 * of interest to the caller, but not the actual element data.
		 * The internal current position will still be set, though.
		 *
		 * Return codes in case of errors are always negative.
		 *
		 * @param[out] value  pointer to result
		 * @param[out] advanced  pointer to number of entries advanced by this call
		 * @retval  0  on success
		 * @retval  Reader::BUFFER_END  if the buffer contains no values at all
		 */
		inline int getLast(TimedValue *value, size_t* advanced = 0);
	};

public:
	/**
	 * @brief  Forward declaration of Interpolator, which is defined in timed_buffer_interpolator.h
	 */
	template <
		 template <typename> class interpolateT
		,template <typename> class searchT
	>
	class Interpolator;

public:
	/**
	 * @brief   Constructor
	 *
	 * The buffer size specified here must be greater than 1,
	 * and it cannot be changed later.
	 *
	 * @param   size  capacity of ring buffer
	 * @param   name  name of buffer for identification and debug purposes
	 */
	TimedBuffer(size_t size, const std::string &name);

	/**
	 * @brief   Constructor
	 *
	 * The buffer size specified here must be greater than 1,
	 * and it cannot be changed later.
	 *
	 * @param   size  size of ring buffer
	 */
	explicit TimedBuffer(size_t size);

	/**
	 * @brief   Destructor
	 *
	 * Please be aware that there might still exist Reader or Interpolator
	 * accessors that reference this TimedBuffer. Using those accessors
	 * after destructing the TimedBuffer may result in undefined behavior.
	 */
	~TimedBuffer();

	/**
	 * @brief   Add a new timestamped value to this buffer.
	 *
	 * The timestamp given here must be greater than every of the other
	 * timestamps existing in the buffer already, otherwise the behavior
	 * of the TimedBuffer is undefined. In addition, the timestamp may
	 * not be smaller than zero.
	 *
	 * Please note that this method is not safe to be called from multiple
	 * threads concurrently without explicit synchronization.
	 *
	 * @param   value  value to add
	 * @param   timestamp  timestamp of @a value
	 * @retval  0  on success
	 * @retval  ERROR  if @a timestamp is invalid
	 */
	int addValue(T value, timestamp_t timestamp);

	/**
	 * @brief   Return capacity of this buffer.
	 *
	 * This is simply the buffer size that has been specified
	 * in the constructor.
	 *
	 * @return  number of elements that can fit in this buffer
	 */
	size_t getCapacity() const;

	/**
	 * @brief   Return number of valid elements in this buffer.
	 *
	 * This is lower than the value returned by getCapacity() only until
	 * the buffer has been filled to its capacity once. After that,
	 * getSize() always returns the same value as getCapacity().
	 *
	 * @return  number of elements
	 */
	size_t getSize() const;

	/**
	 * @brief   Create new Reader object for this buffer.
	 *
	 * With this object, the buffer elements can be accessed sequentially,
	 * similar to an iterator, but taking the ring buffer properties
	 * into account.@n
	 * Upon creation, the new Reader will point past the newest entry
	 * in the buffer.
	 *
	 * Multiple Reader (as well as Interpolator) objects can be used
	 * from different threads simultaneously.
	 *
	 * @return  Reader object for this buffer
	 * @sa      getInterpolator()
	 */
	Reader getReader() const;

	/**
	 * @brief  Create new Interpolator object for this buffer.
	 *
	 * With this object, interpolated values to the buffer can be
	 * requested at arbitrary timestamps. The interpolation
	 * result depends on the interpolation policy used, which must
	 * be specified as a template parameter. The second template
	 * parameter defines the search strategy to be used for finding
	 * the nearest match for any requested timestamp.@n
	 * Multiple Interpolator (as well as Reader) objects can be used
	 * from different threads simultaneously.
	 *
	 * @param   ip  an instance of the interpolation policy
	 * @param   search  an instance of the search policy
	 * @return  Interpolator object for this buffer
	 * @sa      getReader()
	 */
	template <
		 template <typename> class interpolateT
		,template <typename> class searchT
	>
	Interpolator<interpolateT, searchT> getInterpolator(const interpolateT<T>& ip = interpolateT<T>(), const searchT<T>& search = searchT<T>()) const;

private:
	/** Disable copy constructor. */
	TimedBuffer(const TimedBuffer &other);

	/** Disable assignment operator. */
	TimedBuffer &operator=(const TimedBuffer &other);

private:
	Logger_s *mLogger;                      ///< Logger for TimedBuffer
	const std::string mBufferName;          ///< name/identification of buffer
	const size_t mRingSize;                 ///< capacity of ring buffer (in elements)
	std::vector<TimedValue> mRingBuffer;    ///< the fixed-size buffer itself

	unsigned mLoops;                        ///< number of timed the buffer has looped
	size_t mHead;                           ///< index of next value to be entered
	size_t mUsed;                           ///< number of valid elements in buffer

	mutable Mutex mMutex;                   ///< mutex for accessing ring buffer metadata
};

#ifdef TB_LOW_LEVEL_DBL_DEBUG
static void dump_buf(const std::vector<TimedBuffer<int>::TimedValue> &vec, size_t head)
{
	typedef TimedBuffer<int>::TimedValue type;
	size_t i = 0;
	for (std::vector<type>::const_iterator it = vec.begin(); it != vec.end(); ++it) {
		const type &tv = *it;
		const char *h = (head == i) ? " <- head" : "";
		fprintf(stderr, "  %zu: (%lld, %d)%s\n", i, tv.timestamp, tv.value, h);
		++i;
	}
}
#endif

template <typename T>
TimedBuffer<T>::TimedBuffer(size_t size, const std::string &name)
	: mBufferName(name)
	, mRingSize(size)
	, mRingBuffer(size)
	, mLoops(0)
	, mHead(0)
	, mUsed(0)
{
	assert(size > 1);

	std::string s("common++.TB_" + mBufferName);
	mLogger = logx_get_logger(s.c_str());
	logx(mLogger, LOG_INFO, "Created buffer '%s' with size %zd.\n", s.c_str(), mRingSize);
}

template <typename T>
TimedBuffer<T>::TimedBuffer(size_t size)
	: mBufferName("")
	, mRingSize(size)
	, mRingBuffer(size)
	, mLoops(0)
	, mHead(0)
	, mUsed(0)
{
	assert(size > 1);

	mLogger = logx_get_logger("common++.TB");
	logx(mLogger, LOG_INFO, "Created unnamed buffer with size %zd.\n", mRingSize);
}

template <typename T>
TimedBuffer<T>::~TimedBuffer()
{
}

template <typename T>
size_t TimedBuffer<T>::getCapacity() const
{
	return mRingSize;
}

template <typename T>
size_t TimedBuffer<T>::getSize() const
{
	return mUsed;
}

template <typename T>
typename TimedBuffer<T>::Reader TimedBuffer<T>::getReader() const
{
	return Reader(this);
}

template <typename T>
template <
	 template <typename> class interpolateT
	,template <typename> class searchT
>
#ifdef _MSC_VER
// Otherwise MSVC++ 10 does not compile this.
typename
#endif
TimedBuffer<T>::Interpolator<interpolateT, searchT> TimedBuffer<T>::getInterpolator(const interpolateT<T>& ip, const searchT<T>& search) const
{
	return Interpolator<interpolateT, searchT>(this, ip, search);
}

template <typename T>
int TimedBuffer<T>::addValue(T value, timestamp_t timestamp)
{
	if (timestamp < 0)
		return ERROR;

	int ret = OK;

	// As the documentation states, this addValue() method must never
	// be called by different threads on the same TimedBuffer object
	// concurrently.
	// Because of this assumption (and the fact that this method is the
	// only one that actually modifies the buffer state), I can read
	// the values here without acquiring the mutex. Only further below,
	// when writing them, I have to get hold of it (in order to avoid
	// clashes with any Reader objects reading them).
	const size_t head = mHead;
	const size_t used = mUsed;
	const size_t tail = (head - used + mRingSize) % mRingSize;
#ifdef TB_LOW_LEVEL_DBL_DEBUG
	fprintf(stderr, "Adding (%lld, %d): head=%zu, used=%zu, tail=%zu, loops=%u\n", timestamp, value, head, used, tail, mLoops);
	dump_buf(mRingBuffer, mHead);
#endif

	if (timestamp > mRingBuffer[tail].timestamp) {
		// While writing data (and ring buffer metadata), must take care that
		// no Reader gets partially written data.
		ScopedLock lock(mMutex);
		mRingBuffer[head].timestamp = timestamp;
		mRingBuffer[head].value = value;
		mHead = (head + 1) % mRingSize;
		if (mHead < head)
			mLoops += 1;
		if (used < mRingSize)
			mUsed = used + 1;
#ifdef TB_LOW_LEVEL_DBL_DEBUG
		fprintf(stderr, "Added: (%lld, %d) at +%zu (head=%zu, used=%zu, loops=%u)\n", timestamp, value, head, mHead, mUsed, mLoops);
		dump_buf(mRingBuffer, mHead);
#endif
		lock.unlock();
	} else {
		// The timestamp supplied is older than that of the oldest existing
		// entry in buffer.
		// This is invalid usage - users must always add values with strictly
		// monotonic increasing timestamps.
		logx(mLogger, LOG_ERROR, "Failed to add value with timestamp %lld - oldest timestamp is %lld\n", timestamp, mRingBuffer[tail].timestamp);
		ret = ERROR;
//		fprintf(stderr,"Supplied timestamp is too old. name=%s, ts=%lld, oldest=%lld, newest=%lld, used=%d, \n", mBufferName.c_str(), timestamp, mRingBuffer[tail].timestamp, mRingBuffer[head].timestamp, used);
//		assert(!"Supplied timestamp is too old");
	}

	return ret;
}

template <typename T>
const TimedBuffer<T>* TimedBuffer<T>::Reader::getBuffer() const
{
	return mBuffer;
}

template <typename T>
int TimedBuffer<T>::Reader::getPrevious(TimedValue *value)
{
	common::ScopedLock lock(mBuffer->mMutex);
	const unsigned loops = mBuffer->mLoops;
	const size_t head = mBuffer->mHead;
	const size_t used = mBuffer->mUsed;
	size_t tail = mTail;

	const size_t taken = (mSize * (loops - mLoops)) + head - tail;
#ifdef TB_LOW_LEVEL_DBL_DEBUG
	fprintf(stderr, "getPr: head=%zu, used=%zu, tail=%zu, bloops=%u (rloops=%u) --> taken=%zu\n", head, used, tail, loops, mLoops, taken);
#endif

	if ((used-taken) > mSize) {
#ifdef TB_LOW_LEVEL_DBL_DEBUG
		fprintf(stderr, "getPr: buffer loops detected with %zu taken\n", taken);
#endif
		return BUFFER_LOOPED;
	}
	if ((used-taken) == 0) {
#ifdef TB_LOW_LEVEL_DBL_DEBUG
		fprintf(stderr, "getPr: end of buffer reached! must stop!\n");
#endif
		return BUFFER_END;
	}

	tail = dec_mod(tail, mSize);

	if (value)
		*value = mBuffer->mRingBuffer[tail];
	lock.unlock();

	if (mTail < tail)
		mLoops -= 1;
	mTail = tail;

	return 0;
}

template <typename T>
int TimedBuffer<T>::Reader::getNext(TimedValue *value)
{
	ScopedLock lock(mBuffer->mMutex);
	const unsigned loops = mBuffer->mLoops;
	const size_t head = mBuffer->mHead;
	const size_t tail = mTail;

	const size_t unreadItems = (mSize * (loops - mLoops)) + head - tail;
#ifdef TB_LOW_LEVEL_DBL_DEBUG
	const size_t used = mBuffer->mUsed;
	fprintf(stderr, "getNe: head=%zu, used=%zu, tail=%zu, bloops=%u (rloops=%u) --> unread=%zu\n", head, used, tail, loops, mLoops, unreadItems);
#endif

	if (unreadItems > mSize) {
#ifdef TB_LOW_LEVEL_DBL_DEBUG
		fprintf(stderr, "getNe: buffer loops detected with %zd unread\n", unreadItems);
#endif
		return BUFFER_LOOPED;
	}
	if (unreadItems == 0) {
#ifdef TB_LOW_LEVEL_DBL_DEBUG
		fprintf(stderr, "getNe: end of buffer reached! must stop!\n");
#endif
		return BUFFER_END;
	}

	if (value)
		*value = mBuffer->mRingBuffer[tail];
	lock.unlock();

	mTail = (tail + 1) % mSize;
	if (mTail < tail)
		mLoops += 1;

	return 0;
}

template <typename T>
int TimedBuffer<T>::Reader::getLast(TimedValue *value, size_t* advanced)
{
	ScopedLock lock(mBuffer->mMutex);
	if (mBuffer->mUsed == 0) {
		// Only cause of error: no entries available in the buffer at all.
		return BUFFER_END;
	}
	const unsigned loops = mBuffer->mLoops;
	const size_t head = mBuffer->mHead;

	if (value) {
		// Spool forward to most recent item.
		const size_t tail = (head - 1 + mSize) % mSize;
		*value = mBuffer->mRingBuffer[tail];
#ifdef TB_LOW_LEVEL_DBL_DEBUG
		fprintf(stderr, "getLast: got tail value from %zu: (%lld,%d)\n", tail, value->timestamp, value->value);
#endif
	}
	lock.unlock();

	if (advanced) {
		const size_t numUnreadItems = (mSize * (loops - mLoops)) + head - mTail;
#ifdef TB_LOW_LEVEL_DBL_DEBUG
		fprintf(stderr, "getLast: head,tail,loops,mLoops = %zu,%zu,%u,%u -> unread = %zu\n", head, mTail, loops, mLoops, numUnreadItems);
#endif
		*advanced = numUnreadItems;
	}

	mTail = head;   // I have now "consumed" all available entries.
	mLoops = loops; // I have now "consumed" all of the buffer's loops as well.
#ifdef TB_LOW_LEVEL_DBL_DEBUG
	fprintf(stderr, "getLast: set mTail to %zu and mLoops to %zu\n", mTail, mLoops);
#endif

	return 0;
}


}  // namespace common
}  // namespace cngicuvc


#endif  // CNGICUVC_COMMON_TIMED_BUFFER_H
