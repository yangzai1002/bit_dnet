/**
 * @file
 * @brief  Interface to vector functions.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#ifndef VECTOR_H
#define VECTOR_H


#include <sys/types.h>


#if defined(__cplusplus)
extern "C" {
#endif


/*------------------------------------------------------------------------*
 *  global defines                                                        *
 *------------------------------------------------------------------------*/

/**
 * @brief  A @a vector_t is an opaque data type.
 */
typedef struct vector_s vector_t;

/**
 * @brief  A function that can be specified to vector_new() for properly
 *         releasing entries before their removal from the vector.
 */
typedef void (*vector_free_func)(void *data);

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief   Create new vector with specified parameters.
 *
 * With @a objSize specified as -1, you can choose to let the vector just use the pointers
 * themselves, instead of copying their contents.@n
 * Be careful when inserting NULL pointers then, since certain functions
 * (like eg. vector_at()) return NULL as indication of an out-of-bounds situation.
 *
 * @param   initialNum  initial capacity (or -1 for 'auto')
 * @param   objSize  size of each object that is to be put into vector, or -1 for pointer-only
 * @param   step  number of objects by which to increase capacity if adding to a full vector, or -1 for auto
 * @param   freefunc  function to be called on each vector element on \a vector_free(), or NULL for none
 * @return  a new vector
 */
vector_t *vector_new(int initialNum, int objSize, int step, vector_free_func freefunc);

/**
 * @brief   Return number of used elements in vector.
 * @param   vec  the vector
 * @return  number of used elements
 */
size_t vector_size(const vector_t *vec);

/**
 * @brief   Return current capacity of vector.
 *
 * This means the total number of entries for which space has been
 * reserved.
 *
 * @param   vec  the vector
 * @return  current capacity
 */
size_t vector_capacity(const vector_t *vec);

/**
 * @brief   Return total number of bytes this vector has allocated.
 *
 * This number includes the full capacity of the vector, and also
 * the storage size which is needed for internal bookkeeping.
 *
 * @param   vec  the vector
 * @return  number of bytes
 */
size_t vector_numBytes(const vector_t *vec);

/**
 * @brief   Return pointer to n'th element of vector.
 * @param   vec  the vector
 * @param   num  index to fetch
 * @return  data at index \a num, or NULL if invalid index
 */
void *vector_at(const vector_t *vec, size_t num);

/**
 * @brief   Append specified data to vector.
 * @param   vec  pointer to the vector (which may be modified by realloc())
 * @param   data  pointer to data which is to be appended
 * @return  0 on success, or -1 on error
 */
int vector_append(vector_t **vec, const void *data);

/**
 * @brief   Remote specified element from vector.
 * @param   vec  pointer to the vector (which may be modified)
 * @param   num  number of element to remove
 * @return  0 on success, or -1 on error
 */
int vector_remove_at(vector_t **vec, size_t num);

/**
 * @brief   Remove all elements from vector.
 * @param   vec  pointer to the vector (which may be modified)
 * @return  0 on success, or -1 on error
 */
int vector_remove_all(vector_t **vec);


/**
 * @brief   Release a vector and free its memory.
 * @param   vec  the vector
 */
void vector_free(vector_t *vec);



#if defined(__cplusplus)
}
#endif


#endif  // VECTOR_H
