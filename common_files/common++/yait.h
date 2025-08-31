/**
 * @file
 * @brief  Interface to classes Yait, YaitFloat, and YaitDouble.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef CNGICUVC_COMMON_YAIT_H
#define CNGICUVC_COMMON_YAIT_H


#include <common++/yait_annotation.h>

#include <memory>
#include <utility>
#include <iterator>
#include <iosfwd>
#include <stdint.h>


namespace cngicuvc
{
namespace common
{


// defined outside of YaitBase to save us the trouble of the gruesome typename necessity
enum YaitSaveAsType { YAIT_SAVE_AS_JPG, YAIT_SAVE_AS_PNM, YAIT_SAVE_AS_PNG }; ///< type of saved file for yait images
/// yait error return codes
enum YaitErrorReturn { YAIT_OK
	              ,YAIT_FILE_BAD_ERROR
	              ,YAIT_FILE_TOO_SMALL_ERROR
	              ,YAIT_UNSUPPORTED_ERROR
	              ,YAIT_ALLOCATION_ERROR
	              ,YAIT_UNKNOWN_HEADER_ERROR
	              ,YAIT_JPEG_ERROR
	              ,YAIT_CONVERSION_ERROR
	             };

class CvYait;

/**
 * @brief  Yet Another Image Type
 *
 * The OpenCV support is in cvYait.h (OpenCV uses BGR for color image pixel ordering!)
 * load, save of color images uses BGR ordering. If you need RGB use swapChannels(0,2) where necessary.
 * Use the derived classes below (atm Yait and YaitDouble).
 */
template <typename DataType>
class YaitBase
{
public:
	typedef DataType DataType_t;

	// Constructors/Initializers/Destructors-------------------------------------
public:
	/**
	 * @brief  default constructor. Constructs an empty image of size 0.
	 */
	YaitBase();

	/**
	 * @brief  presize constructor. On error (could not allocate data) all values are 0.
	 *
	 * @param  width      the width (number of columns) of the image in pixel (range: [0 - maximum pos value of difference_type])
	 * @param  height     the height (number of rows) of the image in pixel (range: [0 - maximum pos value of difference_type])
	 * @param  widthStep  the size of a row in bytes. For all values smaller than the minimum
	 *                    (mWidth*sizeof(DataType)*mChannels) the minimum is substituted.
	 *                    Has to be a multiple of sizeof(DataType)!
	 */
	YaitBase(size_t width, size_t height, size_t channels, size_t widthStep=0);

	/**
	 * @brief  virtual destructor.
	 */
	virtual ~YaitBase();

	// Data Access---------------------------------------------------------------
public:
	// --- Data:
	/**
	 * @brief  get the data array.
	 *
	 * Data is in interleaved form. Mind the widthStep:
	 * access pixel at position x,y,c through getData[getStep()*y + x*getChannels() + c]
	 * (see also the YaitIterator classes).
	 */
	DataType *getData();

	/**
	 * @brief  get the data array as const.
	 *
	 * Data is in interleaved form. Mind the widthStep:
	 * access pixel at position x,y,c through getData[getStep()*y + x*getChannels() + c]
	 * (see also the YaitIterator classes).
	 */
	const DataType *getConstData() const;

	// --- Dimensions:
	/**
	 * @brief  image width access
	 */
	size_t getWidth() const;

	/**
	 * @brief  image height access
	 */
	size_t getHeight() const;

	/**
	 * @brief  number of channels access
	 */
	size_t getChannels() const;

	/**
	 * @brief  image width step (size of a row in bytes) access
	 *
	 * The width step is always >= width*sizeof(DataType)*channels.
	 */
	size_t getWidthStep() const;

	/**
	 * @brief  image step (size of a row) access (= getWidthStep()/sizeof(DataType))
	 *
	 * The step is always >= width.
	 */
	size_t getStep() const;

	// --- Image Annotations:
	/**
	 * @brief  generic annotations as a list
	 */
	YaitAnnotations &getAnnotations();

	/**
	 * @brief generic annotations as a constant list
	 */
	const YaitAnnotations &getAnnotations() const;

	/**
	 * @brief  returns the list of all annotations with the given type.
	 *
	 * @param   type  the requested annotations type
	 * @return        the list of annotations of the given type. The list may be empty
	 */
	std::auto_ptr<YaitAnnotations> getAnnotationsOfType(YaitAnnotation::eType type) const;

	/**
	 * @brief  return the first annotation of the given type.
	 *
	 * @param  type  The requested annotations type.
	 * @return       The first found Annotation of the given type or NULL if none was found.
	 */
	YaitAnnotation *getFirstAnnotationOfType(YaitAnnotation::eType type);

	/**
	 * @brief  return the first annotation of the given type with const access.
	 *
	 * @param  type  The requested annotations type.
	 * @return       The first found Annotation of the given type or NULL if none was found.
	 */
	const YaitAnnotation *getFirstAnnotationOfType(YaitAnnotation::eType type) const;

	// Data Control--------------------------------------------------------------
public:
	/**
	 * @brief  sets the image size. Invalidates previous image data except the annotations.
	 *
	 * @param  width      the width (number of columns) of the image in pixel (range: [0 - maximum pos value of difference_type])
	 * @param  height     the height (number of rows) of the image in pixel (range: [0 - maximum pos value of difference_type])
	 * @param  widthStep  the size of a row in bytes. For all values smaller than the minimum
	 *                    (mWidth*sizeof(DataType)*mChannels) the minimum is substituted.
	 *                    Has to be a multiple of sizeof(DataType)!
	 *
	 * @return  the success of the operation
	 * @retval  true   the operation succeeded
	 * @retval  false  the operation did not succeed. The size if 0 afterwards (clearData is called).
	 */
	bool setSize(size_t width, size_t height, size_t channels, size_t widthStep=0);

	/**
	 * @brief  sets the image size from the other image. Invalidates previous image data except the annotations.
	 *
	 * @param  the image to take the dimensions from
	 *
	 * @return  the success of the operation
	 * @retval  true   the operation succeeded
	 * @retval  false  the operation did not succeed. The size if 0 afterwards (clearData is called).
	 */
	template <typename DT>
	bool setSize(const YaitBase<DT> &t)
	{
		return setSize(t.mWidth, t.mHeight, t.mChannels, t.mWidthStep);
	}

	/**
	 * @brief  Delete the old data and set new one. Be sure to have the right internal data representation!
	 *
	 * @param  data       the input data to take over. IT WILL BE FREED THROUGH delete []!
	 * @param  width      the width (number of columns) of the image in pixel (range: [0 - maximum pos value of difference_type])
	 * @param  height     the height (number of rows) of the image in pixel (range: [0 - maximum pos value of difference_type])
	 * @param  widthStep  the size of a row in bytes. For all values smaller than the minimum
	 *                    (mWidth*sizeof(DataType)*mChannels) the minimum is substituted.
	 *                    Has to be a multiple of sizeof(DataType)!
	 */
	void setData(DataType *data, size_t width, size_t height, size_t channels, size_t widthStep=0);

	/**
	 * @brief  Resize the images to the given dimensions and copy the data (that is assumed to have the right size!).
	 *
	 * @param  data       the input data to copy.
	 * @param  width      the width (number of columns) of the image in pixel (range: [0 - maximum pos value of difference_type])
	 * @param  height     the height (number of rows) of the image in pixel (range: [0 - maximum pos value of difference_type])
	 * @param  widthStep  the size of a row in bytes. For all values smaller than the minimum
	 *                    (mWidth*sizeof(DataType)*mChannels) the minimum is substituted.
	 *                    Has to be a multiple of sizeof(DataType)!
	 *
	 * @return  the success of the operation
	 * @retval  true   the operation succeeded
	 * @retval  false  the operation did not succeed. The size if 0 afterwards (clearData is called).
	 */
	bool copyData(const DataType *data, size_t width, size_t height, size_t channels, size_t widthStep=0);

	/**
	 * @brief  releases the memory of the data and sets dimensions to zero. (Does not delete the annotations.)
	 *
	 * @return  the data. The caller is responsible to call delete []!
	 */
	DataType *releaseData();

	/**
	 * @brief  releases all data and annotations and sets sizes to 0
	 */
	void clearAll();

	/**
	 * @brief  deletes the data and sets the image size to 0. Annotations are not deleted.
	 */
	void clearData();

	/**
	 * @brief  deletes all annotations and resets the list to empty
	 */
	void clearAnnotations();

	// Utility Methods-----------------------------------------------------------
public:
	/**
	 * @brief  load an image from a file. Sets the dimensions appropriately.
	 *
	 * Only images with 1 or 3 channels are supported. No annotations are read, yet. All annotations are cleared.
	 *
	 * @param  filename  the name of the file to load
	 *
	 * @return  error code. On error the state of the image is cleared
	 *          (all data released (incl. annotations), all dimenstions set to 0)
	 * @retval  YAIT_OK                    operation succeeded
	 * @retval  YAIT_FILE_BAD_ERROR        error occurred: file is bad
	 * @retval  YAIT_FILE_TOO_SMALL_ERROR  error occurred: file is too small
	 * @retval  YAIT_UNSUPPORTED_ERROR     error occurred: unspported number of channels
	 * @retval  YAIT_ALLOCATION_ERROR      error occurred: allocation of data failed
	 * @retval  YAIT_UNKNOWN_HEADER_ERROR  error occurred: unknown header
	 * @retval  YAIT_JPEG_ERROR            error occurred: jpeg error
	 * @retval  YAIT_CONVERSION_ERROR      error occurred: could not convert the data format of the image to the DataType
	 */
	virtual YaitErrorReturn load(const char *filename) = 0;

	/**
	 * @brief  saves an image to a file.
	 *
	 * Only images with 1 or 3 channled are supported. No annotations are saved, yet. No EXIF is written, yet.
	 *
	 * @param  filename  the name of the file to save to
	 * @param  saveAs    the format to save
	 * @param  quality   the quality to save (currently applies only to jpeg quality, pnm us lossless)
	 *
	 * @return  error code.
	 * @retval  YAIT_OK                    operation succeeded
	 * @retval  YAIT_FILE_BAD_ERROR        error occurred: file is bad
	 * @retval  YAIT_FILE_TOO_SMALL_ERROR  error occurred: file is too small
	 * @retval  YAIT_UNSUPPORTED_ERROR     error occurred: unspported number of channels
	 * @retval  YAIT_ALLOCATION_ERROR      error occurred: allocation of data failed
	 * @retval  YAIT_UNKNOWN_HEADER_ERROR  error occurred: unknown header
	 * @retval  YAIT_JPEG_ERROR            error occurred: jpeg error
	 * @retval  YAIT_CONVERSION_ERROR      error occurred: could not convert the data format of the image to the DataType
	 */
	virtual YaitErrorReturn save(const char *filename, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const = 0;

	/**
	 * @brief  saves an image to an old style C-file pointer.
	 * Only images with 1 or 3 channels are supported. No annotations are read, yet. All annotations are cleared.
	 *
	 * @param  dataFile  the file pointer to save to
	 * @param  saveAs    the format to save
	 * @param  quality   the quality to save (currently applies only to jpeg quality, pnm us lossless)
	 *
	 * @return  error code. On error the state of the image is cleared
	 *          (all data released (incl. annotations), all dimenstions set to 0)
	 * @retval  YAIT_OK                    operation succeeded
	 * @retval  YAIT_FILE_BAD_ERROR        error occurred: file is bad
	 * @retval  YAIT_FILE_TOO_SMALL_ERROR  error occurred: file is too small
	 * @retval  YAIT_UNSUPPORTED_ERROR     error occurred: unspported number of channels
	 * @retval  YAIT_ALLOCATION_ERROR      error occurred: allocation of data failed
	 * @retval  YAIT_UNKNOWN_HEADER_ERROR  error occurred: unknown header
	 * @retval  YAIT_JPEG_ERROR            error occurred: jpeg error
	 * @retval  YAIT_CONVERSION_ERROR      error occurred: could not convert the data format of the image to the DataType
	 */
	virtual YaitErrorReturn save(FILE *dataFile, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const = 0;

	/**
	 * @brief  changes data ordering in each pixel by swapping two channels. Does nothing if c1 or c2 out of range.
	 */
	void swapChannels(unsigned int c1, unsigned int c2);

	/**
	 * @brief  Activate or deactivate storing of YaitAnnotations into files on save().
	 *
	 * The default behavior is not to store annotations.
	 *
	 * @param  yesNo  true if annotations are to be stored, false otherwise
	 */
	static void setSaveAnnotations(bool yesNo);

	/**
	 * @brief  convert error code to string
	 */
	static const char *getErrorString(YaitErrorReturn ret);

	// Iterators-----------------------------------------------------------------

	template <typename AccessType>
	class const_iterator;

	/**
	 * @brief  Iterator for yait image types.
	 *
	 * The iterator gives random access to a fixed region of the image.
	 * It is not possible to insert elements as this would change the images size.
	 *
	 * The AccessType is used to access the images data and to determine the step size for incerements.
	 * So you could for example use a struct of three DataTypes as AccessType and all indices will
	 * behave accordingly.
	 * AccessType has to be a whole multiple of DataType.
	 *
	 * The Yait image has to live while the Iterator does!
	 */
	template <typename AccessType=DataType>
	class iterator : public std::iterator<std::random_access_iterator_tag, AccessType>
	{
	public:
		typedef typename std::iterator_traits<iterator>::reference reference;
		typedef typename std::iterator_traits<iterator>::pointer pointer;
		typedef typename std::iterator_traits<iterator>::difference_type difference_type;

		/**
		 * @brief  default constructor.
		 *
		 * As there is no image associated all method calls except the destructor and operator=
		 * lead to undefined behaviour.
		 */
		iterator();

		/**
		 * @brief  constructor. Region is the whole image.
		 */
		explicit iterator(YaitBase<DataType> &img);

		/**
		 * @brief  constructor with region inside image bounds given.
		 *
		 * The given region width and height will be clipped to the image bounds if too big.
		 * bbX and bbY have to lie inside the image (no checks are made).
		 *
		 * @param  img       the image to work on
		 * @param  bbX       upper left x coordinate of the given region (in DataType steps)
		 * @param  bbY       upper left y coordinate of the given region (scale is the same for both data types)
		 * @param  bbWidth   width of the given region (in AccessType sized steps)
		 * @param  bbHeight  Height of the given region (scale is the same for both data types)
		 */
		iterator(YaitBase<DataType> &img, size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight);

		/**
		 * @brief  copy constructor
		 */
		iterator(const iterator &toCopy);

		/**
		 * @brief  copy operator
		 */
		iterator &operator=(const iterator &toCopy);

		/**
		 * @brief  destructor
		 */
		~iterator();

		/**
		 * @brief  get begin of range
		 */
		iterator begin() const;

		/**
		 * @brief  get end of range
		 */
		iterator end() const;

		/**
		 * @brief  dereferencing the iterator provides access to the data as a reference.
		 */
		inline reference operator*() const;

		/**
		 * @brief  this provides access to the data as a pointer.
		 */
		pointer operator->() const;

		/**
		 * @brief  prefix ++ operator
		 */
		inline iterator &operator++();

		/**
		 * @brief  postfix ++ operator
		 */
		iterator operator++(int);

		/**
		 * @brief  prefix -- operator
		 */
		iterator &operator--();

		/**
		 * @brief  postfix -- operator
		 */
		iterator operator--(int);

		/**
		 * @brief  access relative to the current position. No checks!
		 */
		reference operator[](difference_type n) const;

		/**
		 * @brief  access relative to the current position. No checks!
		 */
		reference at(difference_type n) const;

		/**
		 * @brief  access relative to the current position. No checks!
		 *
		 * If dx increments the x position out of the region it is wrapped
		 * to the next line.
		 */
		reference at(difference_type dx, difference_type dy) const;

		/**
		 * @brief  increments the iterator n steps
		 */
		iterator &operator+=(difference_type n);

		/**
		 * @brief  increments the iterator to the position (dx,dy) relative to the current position.
		 *
		 * If dx increments the x position out of the region it is wrapped to the next line.
		 */
		iterator &advance(difference_type dx, difference_type dy);

		/**
		 * @brief  returns a new iterator that is n steps advanced.
		 */
		iterator operator+(difference_type n) const;

		/**
		 * @brief  advances with negative index.
		 */
		iterator &operator-=(difference_type n);

		/**
		 * @brief  returns a new iterator that is -n steps advanced.
		 */
		iterator operator-(difference_type n) const;

		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator==(const iterator &toCompare) const;

		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator!=(const iterator &toCompare) const;
		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator<(const iterator &toCompare) const;
		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator>(const iterator &toCompare) const;
		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator<=(const iterator &toCompare) const;
		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator>=(const iterator &toCompare) const;

		/**
		 * @brief  returns the distance between the iterator positions
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		difference_type operator-(const iterator &other) const;

		/**
		 * @brief  returns the position of the iterator relative to the selected region (in sizeof(AccessType) steps).
		 */
		std::pair<difference_type, difference_type> pos() const;

		/**
		 * @brief  Check whether the given position is inside the image (relative to the iterator's current position).
		 */
		bool checkPosition(difference_type n) const;

		/**
		 * @brief  Check whether the given position is inside the image (relative to the iterator's current position).
		 */
		bool checkPosition(difference_type dx, difference_type dy) const;

		// Data Members--------------------------------------------------------------
	private:
		friend class const_iterator<AccessType>;
		DataType *mData;
		size_t mWidth;
		size_t mHeight;
		difference_type mRowOffset;
		static const difference_type mColOffset;

		DataType *mCurrentData;
		difference_type mCurrentX;
		difference_type mCurrentY;
	};

	/**
	 * @brief  Constant iterator for yait image types.
	 *
	 * The const_iterator gives random access to a fixed region of the image.
	 *
	 * The AccessType is used to access the images data and to determine the step size for incerements.
	 * So you could for example use a struct of three DataTypes as AccessType and all indices will
	 * behave accordingly.
	 * AccessType has to be a whole multiple of DataType.
	 *
	 * The Yait image has to live while the Iterator does!
	 */
	template <typename AccessType=DataType>
	class const_iterator : public std::iterator<std::random_access_iterator_tag, const AccessType>
	{
	public:
		typedef typename std::iterator_traits<const_iterator>::reference reference;
		typedef const typename std::iterator_traits<const_iterator>::reference const_reference;
		typedef typename std::iterator_traits<const_iterator>::pointer pointer;
		typedef typename std::iterator_traits<const_iterator>::difference_type difference_type;

		/**
		 * @brief  default constructor.
		 *
		 * As there is no image associated all method calls except the destructor and operator=
		 * lead to undefined behaviour.
		 */
		const_iterator();

		/**
		 * @brief  constructor. Region is the whole image.
		 */
		explicit const_iterator(YaitBase<DataType> const &img);

		/**
		 * @brief  constructor with region inside image bounds given.
		 *
		 * The given region width and height will be clipped to the image bounds if too big.
		 * bbX and bbY have to lie inside the image (no checks are made).
		 *
		 * @param  img       the image to work on
		 * @param  bbX       upper left x coordinate of the given region (in DataType steps)
		 * @param  bbY       upper left y coordinate of the given region (scale is the same for both data types)
		 * @param  bbWidth   width of the given region (in AccessType sized steps)
		 * @param  bbHeight  Height of the given region (scale is the same for both data types)
		 */
		const_iterator(YaitBase<DataType> const &img, size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight);

		/**
		 * @brief  copy constructor
		 */
		const_iterator(const const_iterator &toCopy);

		/**
		 * @brief  Copy constructor from iterator.
		 *
		 * This method allows implicit conversion of iterator to const_iterator.
		 */
		const_iterator(const iterator<AccessType> &toCopy);

		/**
		 * @brief  copy operator
		 */
		const_iterator &operator=(const const_iterator &toCopy);

		/**
		 * @brief  copy operator
		 */
		const_iterator &operator=(const iterator<AccessType> &toCopy);

		/**
		 * @brief  destructor
		 */
		~const_iterator();

		/**
		 * @brief  get begin of range
		 */
		const_iterator begin() const;

		/**
		 * @brief  get end of range
		 */
		const_iterator end() const;

		/**
		 * @brief  dereferencing the iterator provides access to the data as a reference.
		 */
		inline const_reference operator*() const;

		/**
		 * @brief  this provides access to the data as a pointer.
		 */
		const pointer operator->() const;

		/**
		 * @brief  prefix ++ operator
		 */
		inline const_iterator &operator++();

		/**
		 * @brief  postfix ++ operator
		 */
		const_iterator operator++(int);

		/**
		 * @brief  prefix -- operator
		 */
		const_iterator &operator--();

		/**
		 * @brief  postfix -- operator
		 */
		const_iterator operator--(int);

		/**
		 * @brief  access relative to the current position. No checks!
		 */
		const_reference operator[](difference_type n) const;

		/**
		 * @brief  access relative to the current position. No checks!
		 */
		const_reference at(difference_type n) const;

		/**
		 * @brief  access relative to the current position. No checks!
		 *
		 * If dx increments the x position out of the region it is wrapped
		 * to the next line.
		 */
		const_reference at(difference_type dx, difference_type dy) const;

		/**
		 * @brief  increments the iterator n steps
		 */
		const_iterator &operator+=(difference_type n);

		/**
		 * @brief  increments the iterator to the position (dx,dy) relative to the current position.
		 *
		 * If dx increments the x position out of the region it is wrapped to the next line.
		 */
		const_iterator &advance(difference_type dx, difference_type dy);

		/**
		 * @brief  returns a new iterator that is n steps advanced.
		 */
		const_iterator operator+(difference_type n) const;

		/**
		 * @brief  advances with negative index.
		 */
		const_iterator &operator-=(difference_type n);

		/**
		 * @brief  returns a new iterator that is -n steps advanced.
		 */
		const_iterator operator-(difference_type n) const;

		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		inline bool operator==(const const_iterator &toCompare) const;

		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator!=(const const_iterator &toCompare) const;
		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		inline bool operator<(const const_iterator &toCompare) const;

		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator>(const const_iterator &toCompare) const;
		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator<=(const const_iterator &toCompare) const;
		/**
		 * @brief  compares two iterators.
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		bool operator>=(const const_iterator &toCompare) const;

		/**
		 * @brief  returns the distance between the iterator positions
		 *
		 * The result is undefined if the iterators do not relate to the same image with the same selected region.
		 */
		difference_type operator-(const const_iterator &other) const;

		/**
		 * @brief  returns the position of the iterator relative to the selected region (in sizeof(AccessType) steps)
		 */
		std::pair<difference_type, difference_type> pos() const;

		/**
		 * @brief  Check whether the given position is inside the image (relative to the iterator's current position).
		 */
		bool checkPosition(difference_type n) const;

		/**
		 * @brief  Check whether the given position is inside the image (relative to the iterator's current position).
		 */
		bool checkPosition(difference_type dx, difference_type dy) const;

		// Data Members--------------------------------------------------------------
	private:
		const DataType *mData;
		size_t mWidth;
		size_t mHeight;
		difference_type mRowOffset;
		static const difference_type mColOffset;

		const DataType *mCurrentData;
		difference_type mCurrentX;
		difference_type mCurrentY;
	};

	/**
	 * @brief  creates an iterator for the whole image pointing to the beginning of the image.
	 */
	iterator<> begin();

	/**
	 * @brief  creates an iterator for an image region pointing to the beginning of that region.
	 */
	iterator<> begin(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight);

	/**
	 * @brief  creates an iterator for the whole image pointing to the end of the image.
	 */
	iterator<> end();

	/**
	 * @brief creates an iterator for the whole image pointing to the end of the image.
	 */
	iterator<> end(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight);

	/**
	 * @brief  creates an iterator for the whole image pointing to the beginning of the image with own access structure.
	 *
	 * The AccessType has to be a multiple of the DataType. No bounds checks are done!
	 * For example to access a BGR unsigned char image you could use
	 * struct Pixel { unsigned char b; unsigned char g; unsigned char r; };
	 * as AccessType. Index operations like ++ act on the size of the AccessType.
	 */
	template <typename AccessType>
	iterator<AccessType> begin();

	/**
	 * @brief  creates an iterator for an image region pointing to the beginning of that region with own access structure.
	 *
	 * bbX and bbY denote the upper left corner of the selected region in DataType steps.
	 * bbWidth and bbHeight denote the size of the region measured in AccessType steps!
	 */
	template <typename AccessType>
	iterator<AccessType> begin(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight);

	/**
	 * @brief  creates an iterator for the whole image pointing to the end of the image with own access structure.
	 */
	template <typename AccessType>
	iterator<AccessType> end();

	/**
	 * @brief  creates an iterator for an image region pointing to the end of that region with own access structure.
	 */
	template <typename AccessType>
	iterator<AccessType> end(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight);


	/**
	 * @brief  creates an const_iterator for the whole image pointing to the beginning of the image.
	 */
	const_iterator<> begin() const;

	/**
	 * @brief  creates an const_iterator for an image region pointing to the beginning of that region.
	 */
	const_iterator<> begin(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight) const;

	/**
	 * @brief  creates an const_iterator for the whole image pointing to the end of the image.
	 */
	const_iterator<> end() const;

	/**
	 * @brief creates an const_iterator for the whole image pointing to the end of the image.
	 */
	const_iterator<> end(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight) const;

	/**
	 * @brief  creates an const_iterator for the whole image pointing to the beginning of the image with own access structure.
	 *
	 * The AccessType has to be a multiple of the DataType. No bounds checks are done!
	 * For example to access a BGR unsigned char image you could use
	 * struct Pixel { unsigned char b; unsigned char g; unsigned char r; };
	 * as AccessType. Index operations like ++ act on the size of the AccessType.
	 */
	template <typename AccessType>
	const_iterator<AccessType> begin() const;

	/**
	 * @brief  creates an const_iterator for an image region pointing to the beginning of that region with own access structure.
	 *
	 * bbX and bbY denote the upper left corner of the selected region in DataType steps.
	 * bbWidth and bbHeight denote the size of the region measured in AccessType steps!
	 */
	template <typename AccessType>
	const_iterator<AccessType> begin(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight) const;

	/**
	 * @brief  creates an const_iterator for the whole image pointing to the end of the image with own access structure.
	 */
	template <typename AccessType>
	const_iterator<AccessType> end() const;

	/**
	 * @brief  creates an const_iterator for an image region pointing to the end of that region with own access structure.
	 */
	template <typename AccessType>
	const_iterator<AccessType> end(size_t bbX, size_t bbY, size_t bbWidth, size_t bbHeight) const;

	// Data Members--------------------------------------------------------------
protected:
	static bool mSaveAnnotations; ///< save YaitAnnotations upon save()
	static bool mSaveInitialized; ///< preperations for saving YaitAnnotations done
	friend class common::CvYait;
	size_t mWidth;                ///< the image width
	size_t mHeight;               ///< the image height
	size_t mChannels;             ///< channels per pixel
	size_t mWidthStep;            ///< the width of a row in bytes
	DataType *mData;              ///< the interleaved data (of size mWidthStep*mHeight)
	YaitAnnotations mAnnotations; ///< the list of annotations
};

/**
 * @brief  conversion routines between different images (if DataType conversion exists).
 *
 * At the moment the annotations of neither image are touched.
 *
 * @param  inImg   the source image
 * @param  outImg  the destination image. The dimensions will be adapted accordingly.
 */
template<typename T1, typename T2>
bool convertYait(T1 &outImg, const T2 &inImg)
{
	outImg.clearAll();
	if (!outImg.setSize(inImg.getWidth(), inImg.getHeight(), inImg.getChannels(), inImg.getWidthStep()))
		return false;
	size_t w = inImg.getWidth() * inImg.getChannels();
	size_t height = inImg.getHeight();
	size_t oStep = outImg.getStep();
	size_t iStep = inImg.getStep();
	typename T1::DataType_t *r1 = outImg.getData();
	typename T1::DataType_t *d1;
	typename T2::DataType_t const *r2 = inImg.getConstData();
	typename T2::DataType_t const *d2;
	for (size_t y=0; y<height; ++y) {
		d1 = r1;
		d2 = r2;
		for (size_t x=0; x<w; ++x) {
			*d1++ = static_cast<typename T1::DataType_t>(*d2++);
		}
		r1 += oStep;
		r2 += iStep;
	}

	return true;
}

/**
 * @brief image class for unsigned char images
 */
class Yait : public YaitBase<unsigned char>
{
public:
	Yait() {}
	Yait(size_t width, size_t height, size_t channels, size_t widthStep=0)
		: YaitBase<unsigned char>(width, height, channels, widthStep) {}
	Yait(const Yait &toCopy) : YaitBase<unsigned char>() { *this = toCopy; }
	virtual ~Yait() {}

	Yait &operator=(const Yait &toCopy);

	virtual YaitErrorReturn load(const char *filename);
	virtual YaitErrorReturn save(const char *filename, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const;
	virtual YaitErrorReturn save(FILE *dataFile, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const;

private:
	/**
	 * @brief  Save image as PNM image to a stream.
	 *
	 * @param  stream  the stream to write to
	 * @retval YAIT_OK              operation succeeded
	 * @retval YAIT_FILE_BAD_ERROR  error occurred: stream is bad
	 * @retval YAIT_CONVERSION_ERROR  failed to convert to PNM format
	 */
	YaitErrorReturn saveAsPnm(std::ostream &stream) const;
};

/**
 * @brief image class for uint32_t images
 */
class YaitUInt32 : public YaitBase<uint32_t>
{
public:
	YaitUInt32() {}
	YaitUInt32(size_t width, size_t height, size_t channels, size_t widthStep=0)
		: YaitBase<uint32_t>(width, height, channels, widthStep) {}
	YaitUInt32(const YaitUInt32 &toCopy)
		: YaitBase<uint32_t>() { *this = toCopy; }
	virtual ~YaitUInt32() {}

	YaitUInt32 &operator=(const YaitUInt32 &toCopy);

	virtual YaitErrorReturn load(const char *filename);
	virtual YaitErrorReturn save(const char *filename, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const;
	virtual YaitErrorReturn save(FILE *dataFile, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const;
};

/**
 * @brief image class for float images
 */
class YaitFloat : public YaitBase<float>
{
public:
	YaitFloat() {}
	YaitFloat(size_t width, size_t height, size_t channels, size_t widthStep=0)
		: YaitBase<float>(width, height, channels, widthStep) {}
	YaitFloat(const YaitFloat &toCopy)
		: YaitBase<float>() { *this = toCopy; }
	virtual ~YaitFloat() {}

	YaitFloat &operator=(const YaitFloat &toCopy);

	virtual YaitErrorReturn load(const char *filename);
	virtual YaitErrorReturn save(const char *filename, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const;
	virtual YaitErrorReturn save(FILE *dataFile, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const;
};

/**
 * @brief image class for double images
 */
class YaitDouble : public YaitBase<double>
{
public:
	YaitDouble() {}
	YaitDouble(size_t width, size_t height, size_t channels, size_t widthStep=0)
		: YaitBase<double>(width, height, channels, widthStep) {}
	YaitDouble(const YaitDouble &toCopy)
		: YaitBase<double>() { *this = toCopy; }
	virtual ~YaitDouble() {}

	YaitDouble &operator=(const YaitDouble &toCopy);

	virtual YaitErrorReturn load(const char *filename);
	virtual YaitErrorReturn save(const char *filename, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const;
	virtual YaitErrorReturn save(FILE *dataFile, YaitSaveAsType saveAs = YAIT_SAVE_AS_JPG, int quality = 100) const;
};

/* compiler says: sorry, unimplemented: `tree_vec' not supported by dump_expr
template <typename DataType, typename AccessType>
YaitBase<DataType>::iterator<AccessType>
operator+(const typename YaitBase<DataType>::iterator<AccessType>::difference_type &n, const YaitBase<DataType>::iterator<AccessType> &it)
{
	YaitBase<DataType>::iterator<AccessType> retIt(it);
	return (retIt+=n);
}
*/


}  // namespace common
}  // namespace cngicuvc

#ifndef USE_EXPORT_TEMPLATES
#include "yait_iterator.tcc"
#endif


#endif  // CNGICUVC_COMMON_YAIT_H
