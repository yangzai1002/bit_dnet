#ifdef USE_EXPORT_TEMPLATES
/**
 * @file
 * @brief  Iterator for yait image types.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */
 #include <common++/yait.h>
#else
 #define export /*nothing*/
#endif

#include <common++/rwassert.h>


namespace cngicuvc
{
namespace common
{

/*------------------------------------------------------------------------*/
/* class YaitBase                                                         */
/*------------------------------------------------------------------------*/

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType> YaitBase<DataType>::begin()
{
	return iterator<AccessType>(*this);
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType> YaitBase<DataType>::begin(size_t bbX, size_t bbY,
	                                                                size_t bbWidth, size_t bbHeight)
{
	return iterator<AccessType>(*this, bbX, bbY, bbWidth, bbHeight);
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType> YaitBase<DataType>::end()
{
	return iterator<AccessType>(*this).end();
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType> YaitBase<DataType>::end(size_t bbX, size_t bbY,
	                                                              size_t bbWidth, size_t bbHeight)
{
	return iterator<AccessType>(*this, bbX, bbY, bbWidth, bbHeight).end();
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType> YaitBase<DataType>::begin() const
{
	return const_iterator<AccessType>(*this);
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType> YaitBase<DataType>::begin(size_t bbX, size_t bbY,
	                                                                      size_t bbWidth, size_t bbHeight) const
{
	return const_iterator<AccessType>(*this, bbX, bbY, bbWidth, bbHeight);
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType> YaitBase<DataType>::end() const
{
	return const_iterator<AccessType>(*this).end();
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType> YaitBase<DataType>::end(size_t bbX, size_t bbY,
	                                                                    size_t bbWidth, size_t bbHeight) const
{
	return const_iterator<AccessType>(*this, bbX, bbY, bbWidth, bbHeight).end();
}

/*------------------------------------------------------------------------*/
/* class Yait::iterator                                                   */
/*------------------------------------------------------------------------*/

export
template <typename DataType>
template <typename AccessType>
const typename YaitBase<DataType>::template iterator<AccessType>::difference_type
YaitBase<DataType>::iterator<AccessType>::mColOffset = sizeof(AccessType)/sizeof(DataType);

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType>::iterator()
	: mData()
	, mWidth(0)
	, mHeight(0)
	, mRowOffset(0)
	, mCurrentData(0)
	, mCurrentX(0)
	, mCurrentY(0)
{
}


export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType>::iterator(YaitBase<DataType> &img)
	: mData(img.getData())
	, mWidth(img.getWidth()*img.getChannels()*sizeof(DataType)/sizeof(AccessType))
	, mHeight(img.getHeight())
	, mRowOffset(img.getStep())
	, mCurrentData(img.getData())
	, mCurrentX(0)
	, mCurrentY(0)
{
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType>::iterator(YaitBase<DataType> &img,
	                                                size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight)
	: mData(img.getData() + bbY*img.getStep() + bbX)
	, mHeight((bbY + bbHeight > img.getHeight()) ? img.getHeight() - bbY : bbHeight)
	, mRowOffset(img.getStep())
	, mCurrentData(mData)
	, mCurrentX(0)
	, mCurrentY(0)
{
	if (bbX*sizeof(DataType) + bbWidth*sizeof(AccessType) > img.getWidth()*img.getChannels()*sizeof(DataType))
	   mWidth = img.getWidth()*img.getChannels()*(sizeof(DataType)/sizeof(AccessType))-bbX;
	else
	   mWidth = bbWidth;
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType>::iterator(const iterator &toCopy)
	: mData(toCopy.mData)
	, mWidth(toCopy.mWidth)
	, mHeight(toCopy.mHeight)
	, mRowOffset(toCopy.mRowOffset)
	, mCurrentData(toCopy.mCurrentData)
	, mCurrentX(toCopy.mCurrentX)
	, mCurrentY(toCopy.mCurrentY)
{
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType> &YaitBase<DataType>::iterator<AccessType>::operator=(const iterator &toCopy)
{
	mData = toCopy.mData;
	mWidth = toCopy.mWidth;
	mHeight = toCopy.mHeight;
	mRowOffset = toCopy.mRowOffset;
	mCurrentData = toCopy.mCurrentData;
	mCurrentX = toCopy.mCurrentX;
	mCurrentY = toCopy.mCurrentY;

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::iterator<AccessType>::~iterator()
{
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> YaitBase<DataType>::iterator<AccessType>::begin() const
{
	iterator it = *this;
	it.mCurrentData = mData;
	it.mCurrentX = 0;
	it.mCurrentY = 0;

	return it;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> YaitBase<DataType>::iterator<AccessType>::end() const
{
	iterator it = *this;

	it.mCurrentData = mData + mHeight * mRowOffset;
	it.mCurrentY = mHeight;
	it.mCurrentX = 0;

	return it;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType>::reference YaitBase<DataType>::iterator<AccessType>::operator*() const
{
	return reinterpret_cast<AccessType &>(*mCurrentData);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType>::pointer YaitBase<DataType>::iterator<AccessType>::operator->() const
{
	return reinterpret_cast<AccessType *>(mCurrentData);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> &YaitBase<DataType>::iterator<AccessType>::operator++()
{
	++mCurrentX;
	if (mCurrentX >= static_cast<difference_type>(mWidth)) {
		mCurrentX = 0;
		++mCurrentY;
		mCurrentData = mData + mCurrentY*mRowOffset;
		rwassert(*this <= this->end());
	} else {
		mCurrentData += mColOffset;
	}

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> YaitBase<DataType>::iterator<AccessType>::operator++(int)
{
	iterator it = *this;
	++(*this);

	return it;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> &YaitBase<DataType>::iterator<AccessType>::operator--()
{
	if (mCurrentX > 0) {
	   mCurrentX--;
	   mCurrentData -=mColOffset;
	} else {
	   mCurrentX = static_cast<difference_type>(mWidth)-1;
	   --mCurrentY;
	   mCurrentData = mData + mCurrentY*mRowOffset + mCurrentX*mColOffset;
	   rwassert(*this >= this->begin());
	}

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> YaitBase<DataType>::iterator<AccessType>::operator--(int)
{
	iterator<AccessType> it = *this;
	--(*this);

	return it;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType>::reference YaitBase<DataType>::iterator<AccessType>::operator[](difference_type n) const
{
	return at(n);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType>::reference YaitBase<DataType>::iterator<AccessType>::at(difference_type n) const
{
	difference_type dy = n / static_cast<difference_type>(mWidth);
	difference_type dx = n - dy * static_cast<difference_type>(mWidth);
	if (mCurrentX + dx >= static_cast<difference_type>(mWidth)) {
	   ++dy;
	   dx -= mWidth;
	}
	if (mCurrentX + dx <0) {
	   --dy;
	   dx += mWidth;
	}
	return *reinterpret_cast<pointer>(mCurrentData + dy*mRowOffset + dx*mColOffset);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType>::reference YaitBase<DataType>::iterator<AccessType>::at(difference_type dx, difference_type dy) const
{
	return at(dy*static_cast<difference_type>(mWidth)+dx);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> &YaitBase<DataType>::iterator<AccessType>::operator+=(difference_type n)
{
	difference_type dy = n / static_cast<difference_type>(mWidth);
	difference_type dx = n - dy * static_cast<difference_type>(mWidth);
	if (mCurrentX + dx >= static_cast<difference_type>(mWidth)) {
	   ++dy;
	   dx -= mWidth;
	}
	if (mCurrentX + dx <0) {
	   --dy;
	   dx += mWidth;
	}
	return advance(dx,dy);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> &YaitBase<DataType>::iterator<AccessType>::advance(difference_type dx, difference_type dy)
{
	mCurrentData += dy*mRowOffset;
	mCurrentY += dy;

	// Prevent program from getting stuck in an endless loop.
	rwassert(mWidth > 0);

	while (mCurrentX + dx >= static_cast<difference_type>(mWidth)) {
	   mCurrentData += mRowOffset;
	   ++mCurrentY;
	   dx -= mWidth;
	}
	while (mCurrentX + dx < 0) {
	   mCurrentData -= mRowOffset;
	   --mCurrentY;
	   dx += mWidth;
	}
	mCurrentData += dx*mColOffset;
	mCurrentX += dx;

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> YaitBase<DataType>::iterator<AccessType>::operator+(difference_type n) const
{
	iterator<AccessType> it(*this);
	return (it+=n);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> &YaitBase<DataType>::iterator<AccessType>::operator-=(difference_type n)
{
	return operator+=(-n);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType> YaitBase<DataType>::iterator<AccessType>::operator-(difference_type n) const
{
	iterator<AccessType> it(*this);
	return (it-=n);
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::iterator<AccessType>::operator==(const iterator &toCompare) const
{
	return (   mData == toCompare.mData
	        && mWidth == toCompare.mWidth
	        && mHeight == toCompare.mHeight
	        && mCurrentData == toCompare.mCurrentData
	        && mCurrentX == toCompare.mCurrentX
	        && mCurrentY == toCompare.mCurrentY
	       );
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::iterator<AccessType>::operator!=(const iterator &toCompare) const
{
	return !operator==(toCompare);
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::iterator<AccessType>::operator<(const iterator &toCompare) const
{
	return (    mCurrentY < toCompare.mCurrentY
	         || (mCurrentY == toCompare.mCurrentY && mCurrentX < toCompare.mCurrentX)
	       );
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::iterator<AccessType>::operator>(const iterator &toCompare) const
{
	return (    mCurrentY > toCompare.mCurrentY
	         || (mCurrentY == toCompare.mCurrentY && mCurrentX > toCompare.mCurrentX)
	       );
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::iterator<AccessType>::operator<=(const iterator &toCompare) const
{
	return (    mCurrentY < toCompare.mCurrentY
	         || (mCurrentY == toCompare.mCurrentY && mCurrentX <= toCompare.mCurrentX)
	       );
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::iterator<AccessType>::operator>=(const iterator &toCompare) const
{
	return (    mCurrentY > toCompare.mCurrentY
	         || (mCurrentY == toCompare.mCurrentY && mCurrentX >= toCompare.mCurrentX)
	       );
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template iterator<AccessType>::difference_type YaitBase<DataType>::iterator<AccessType>::operator-(const iterator &other) const
{
	return ((mCurrentY-other.mCurrentY)*static_cast<difference_type>(mWidth) + mCurrentX - other.mCurrentX);
}

export
template <typename DataType>
template <typename AccessType>
std::pair<typename YaitBase<DataType>::template iterator<AccessType>::difference_type,
          typename YaitBase<DataType>::template iterator<AccessType>::difference_type>
YaitBase<DataType>::iterator<AccessType>::pos() const
{
	return std::make_pair(mCurrentX, mCurrentY);
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::iterator<AccessType>::checkPosition(difference_type n) const
{
	iterator it = *this + n;
	return it < end() && it >= begin();
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::iterator<AccessType>::checkPosition(difference_type dx, difference_type dy) const
{
	iterator it = *this;
	it.advance(dx,dy);
	return it < end() && it >= begin();
}

/*------------------------------------------------------------------------*/
/* class Yait::const_iterator                                             */
/*------------------------------------------------------------------------*/

export
template <typename DataType>
template <typename AccessType>
const typename YaitBase<DataType>::template const_iterator<AccessType>::difference_type
YaitBase<DataType>::const_iterator<AccessType>::mColOffset = sizeof(AccessType)/sizeof(DataType);

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType>::const_iterator()
	: mData()
	, mWidth(0)
	, mHeight(0)
	, mRowOffset(0)
	, mCurrentData(0)
	, mCurrentX(0)
	, mCurrentY(0)
{
}


export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType>::const_iterator(YaitBase<DataType> const &img)
	: mData(img.getConstData())
	, mWidth(img.getWidth()*img.getChannels()*sizeof(DataType)/sizeof(AccessType))
	, mHeight(img.getHeight())
	, mRowOffset(img.getStep())
	, mCurrentData(img.getConstData())
	, mCurrentX(0)
	, mCurrentY(0)
{
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType>::const_iterator(YaitBase<DataType> const &img, size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight)
	: mData(img.getConstData() + bbY*img.getStep() + bbX)
	, mHeight((bbY + bbHeight > img.getHeight()) ? img.getHeight() - bbY : bbHeight)
	, mRowOffset(img.getStep())
	, mCurrentData(mData)
	, mCurrentX(0)
	, mCurrentY(0)
{
	if (bbX*sizeof(DataType) + bbWidth*sizeof(AccessType) > img.getWidth()*img.getChannels()*sizeof(DataType))
	   mWidth = img.getWidth()*img.getChannels()*sizeof(DataType)/sizeof(AccessType)-bbX;
	else
	   mWidth = bbWidth;
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType>::const_iterator(const YaitBase<DataType>::iterator<AccessType> &toCopy)
	: mData(toCopy.mData)
	, mWidth(toCopy.mWidth)
	, mHeight(toCopy.mHeight)
	, mRowOffset(toCopy.mRowOffset)
	, mCurrentData(toCopy.mCurrentData)
	, mCurrentX(toCopy.mCurrentX)
	, mCurrentY(toCopy.mCurrentY)
{
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType>::const_iterator(const const_iterator &toCopy)
	: mData(toCopy.mData)
	, mWidth(toCopy.mWidth)
	, mHeight(toCopy.mHeight)
	, mRowOffset(toCopy.mRowOffset)
	, mCurrentData(toCopy.mCurrentData)
	, mCurrentX(toCopy.mCurrentX)
	, mCurrentY(toCopy.mCurrentY)
{
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType> &YaitBase<DataType>::const_iterator<AccessType>::operator=(const const_iterator &toCopy)
{
	mData = toCopy.mData;
	mWidth = toCopy.mWidth;
	mHeight = toCopy.mHeight;
	mRowOffset = toCopy.mRowOffset;
	mCurrentData = toCopy.mCurrentData;
	mCurrentX = toCopy.mCurrentX;
	mCurrentY = toCopy.mCurrentY;

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType> &YaitBase<DataType>::const_iterator<AccessType>::operator=(const YaitBase<DataType>::iterator<AccessType> &toCopy)
{
	mData = toCopy.mData;
	mWidth = toCopy.mWidth;
	mHeight = toCopy.mHeight;
	mRowOffset = toCopy.mRowOffset;
	mCurrentData = toCopy.mCurrentData;
	mCurrentX = toCopy.mCurrentX;
	mCurrentY = toCopy.mCurrentY;

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
YaitBase<DataType>::const_iterator<AccessType>::~const_iterator()
{
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> YaitBase<DataType>::const_iterator<AccessType>::begin() const
{
	const_iterator it = *this;
	it.mCurrentData = mData;
	it.mCurrentX = 0;
	it.mCurrentY = 0;

	return it;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> YaitBase<DataType>::const_iterator<AccessType>::end() const
{
	const_iterator it = *this;

	it.mCurrentData = mData + mHeight * mRowOffset;
	it.mCurrentY = mHeight;
	it.mCurrentX = 0;

	return it;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType>::const_reference
YaitBase<DataType>::const_iterator<AccessType>::operator*() const
{
	return reinterpret_cast<const AccessType &>(*mCurrentData);
}

export
template <typename DataType>
template <typename AccessType>
const typename YaitBase<DataType>::template const_iterator<AccessType>::pointer YaitBase<DataType>::const_iterator<AccessType>::operator->() const
{
	return reinterpret_cast<const AccessType *>(mCurrentData);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> &YaitBase<DataType>::const_iterator<AccessType>::operator++()
{
	++mCurrentX;
	if (mCurrentX >= static_cast<difference_type>(mWidth)) {
	   mCurrentX = 0;
	   ++mCurrentY;
	   mCurrentData = mData + mCurrentY*mRowOffset;
	   rwassert(*this <= this->end());
	} else {
	   mCurrentData += mColOffset;
	}

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> YaitBase<DataType>::const_iterator<AccessType>::operator++(int)
{
	const_iterator it = *this;
	++(*this);

	return it;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> &YaitBase<DataType>::const_iterator<AccessType>::operator--()
{
	if (mCurrentX > 0) {
	   mCurrentX--;
	   mCurrentData -=mColOffset;
	} else {
	   mCurrentX = static_cast<difference_type>(mWidth)-1;
	   --mCurrentY;
	   mCurrentData = mData + mCurrentY*mRowOffset + mCurrentX*mColOffset;
	   rwassert(*this >= this->begin());
	}

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> YaitBase<DataType>::const_iterator<AccessType>::operator--(int)
{
	const_iterator<AccessType> it = *this;
	--(*this);

	return it;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType>::const_reference YaitBase<DataType>::const_iterator<AccessType>::operator[](difference_type n) const
{
	return at(n);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType>::const_reference YaitBase<DataType>::const_iterator<AccessType>::at(difference_type n) const
{
	difference_type dy = n / static_cast<difference_type>(mWidth);
	difference_type dx = n - dy * static_cast<difference_type>(mWidth);
	if (mCurrentX + dx >= static_cast<difference_type>(mWidth)) {
	   ++dy;
	   dx -= mWidth;
	}
	if (mCurrentX + dx <0) {
	   --dy;
	   dx += mWidth;
	}
	return *reinterpret_cast<const pointer>(mCurrentData + dy*mRowOffset + dx*mColOffset);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType>::const_reference YaitBase<DataType>::const_iterator<AccessType>::at(difference_type dx,
	                                                                                                                                  difference_type dy) const
{
	return at(dy*static_cast<difference_type>(mWidth)+dx);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> &YaitBase<DataType>::const_iterator<AccessType>::operator+=(difference_type n)
{
	difference_type dy = n / static_cast<difference_type>(mWidth);
	difference_type dx = n - dy * static_cast<difference_type>(mWidth);
	if (mCurrentX + dx >= static_cast<difference_type>(mWidth)) {
	   ++dy;
	   dx -= mWidth;
	}
	if (mCurrentX + dx <0) {
	   --dy;
	   dx += mWidth;
	}
	return advance(dx,dy);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> &YaitBase<DataType>::const_iterator<AccessType>::advance(difference_type dx, difference_type dy)
{
	mCurrentData += dy*mRowOffset;
	mCurrentY += dy;
	while (mCurrentX + dx >= static_cast<difference_type>(mWidth)) {
	   mCurrentData += mRowOffset;
	   ++mCurrentY;
	   dx -= mWidth;
	}
	while (mCurrentX + dx < 0) {
	   mCurrentData -= mRowOffset;
	   --mCurrentY;
	   dx += mWidth;
	}
	mCurrentData += dx*mColOffset;
	mCurrentX += dx;

	return *this;
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> YaitBase<DataType>::const_iterator<AccessType>::operator+(difference_type n) const
{
	const_iterator<AccessType> it(*this);
	return (it+=n);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> &YaitBase<DataType>::const_iterator<AccessType>::operator-=(difference_type n)
{
	return operator+=(-n);
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType> YaitBase<DataType>::const_iterator<AccessType>::operator-(difference_type n) const
{
	const_iterator<AccessType> it(*this);
	return (it-=n);
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::const_iterator<AccessType>::operator==(const const_iterator &toCompare) const
{
	return (   mData == toCompare.mData
	        && mWidth == toCompare.mWidth
	        && mHeight == toCompare.mHeight
	        && mCurrentData == toCompare.mCurrentData
	        && mCurrentX == toCompare.mCurrentX
	        && mCurrentY == toCompare.mCurrentY
	       );
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::const_iterator<AccessType>::operator!=(const const_iterator &toCompare) const
{
	return !operator==(toCompare);
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::const_iterator<AccessType>::operator<(const const_iterator &toCompare) const
{
	return (    mCurrentY < toCompare.mCurrentY
	         || (mCurrentY == toCompare.mCurrentY && mCurrentX < toCompare.mCurrentX)
	       );
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::const_iterator<AccessType>::operator>(const const_iterator &toCompare) const
{
	return (    mCurrentY > toCompare.mCurrentY
	         || (mCurrentY == toCompare.mCurrentY && mCurrentX > toCompare.mCurrentX)
	       );
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::const_iterator<AccessType>::operator<=(const const_iterator &toCompare) const
{
	return (    mCurrentY < toCompare.mCurrentY
	         || (mCurrentY == toCompare.mCurrentY && mCurrentX <= toCompare.mCurrentX)
	       );
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::const_iterator<AccessType>::operator>=(const const_iterator &toCompare) const
{
	return (    mCurrentY > toCompare.mCurrentY
	         || (mCurrentY == toCompare.mCurrentY && mCurrentX >= toCompare.mCurrentX)
	       );
}

export
template <typename DataType>
template <typename AccessType>
typename YaitBase<DataType>::template const_iterator<AccessType>::difference_type YaitBase<DataType>::const_iterator<AccessType>::operator-(const const_iterator &other) const
{
	return ((mCurrentY-other.mCurrentY)*static_cast<difference_type>(mWidth) + mCurrentX - other.mCurrentX);
}

export
template <typename DataType>
template <typename AccessType>
std::pair<typename YaitBase<DataType>::template const_iterator<AccessType>::difference_type,
          typename YaitBase<DataType>::template const_iterator<AccessType>::difference_type>
YaitBase<DataType>::const_iterator<AccessType>::pos() const
{
	return std::make_pair(mCurrentX, mCurrentY);
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::const_iterator<AccessType>::checkPosition(difference_type n) const
{
	const_iterator it = *this + n;
	return it < end() && it >= begin();
}

export
template <typename DataType>
template <typename AccessType>
bool YaitBase<DataType>::const_iterator<AccessType>::checkPosition(difference_type dx, difference_type dy) const
{
	const_iterator it = *this;
	it.advance(dx, dy);
	return it < end() && it >= begin();
}


}  // namespace common
}  // namespace cngicuvc
