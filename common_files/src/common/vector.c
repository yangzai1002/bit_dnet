/**
 * @file
 * @brief  Implementation of vector functions.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 */

#include <common/vector.h>
#include <common/util.h>
#include <common/log.h>

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>


#ifdef _MSC_VER
#pragma warning (disable : 4200)        // zero-length array
#endif


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

struct vector_s {
	unsigned num;                   // number of objects currently used in vector
	size_t capacity;                // capacity of vector (ie, number of spaces)
	unsigned step;                  // number of (spaces for) objects to add if current capacity exceeded
	size_t initial_capacity;        // initial capacity, as suggested by user
	size_t objSize;                 // size of one object
	bool ptrOnly;                   // don't copy element contents; just use provided pointer
	size_t totalSize;               // total memory usage of vector in bytes, including this header
	vector_free_func freefunc;      // function to call on vector_free() for each object

	char data[];
};


/* Default initial capacity, if none specified by user. */
#define INITIAL_CAPACITY   0

/* Default initial step size for increasing capacity, if none specified by user. */
#define INITIAL_STEP_SIZE  1

/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/


/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/*
 * Remove all entries from vector, but do not resize.
 */
static int vector_remove_all_internal(vector_t *vec)
{
	if (vec->freefunc) {
		size_t num = vec->num;
		size_t i; for (i = 0; i < num; ++i) {
			void *data = vector_at(vec, i);
			(vec->freefunc)(data);
		}
	}
	vec->num = 0;
	vec->capacity = vec->initial_capacity;

	return 0;
}


/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

vector_t *vector_new(int initialCapacity, int objSize, int stepSize, vector_free_func freefunc)
{
	// If no initial capacity given, provide some sensible default.
	if (initialCapacity < 0)
		initialCapacity = INITIAL_CAPACITY;
	if (stepSize < 0)
		stepSize = INITIAL_STEP_SIZE;

	// Check if the vector shall be a vector of pointers.
	bool ptrOnly = false;
	if (objSize == -1) {
		// Only store the pointers themselves, not their contents.
		ptrOnly = true;
		objSize = sizeof(void *);
	}

	vector_t *vec = (vector_t *)malloc(sizeof(vector_t) + (size_t)initialCapacity * (size_t)objSize);
	if (vec == NULL)
		return NULL;
	vec->ptrOnly = ptrOnly;
	vec->capacity = (size_t)initialCapacity;
	vec->step = (unsigned)stepSize;
	vec->initial_capacity = vec->capacity;
	vec->objSize = (size_t)objSize;
	vec->freefunc = freefunc;
	vec->num = 0;
	vec->totalSize = sizeof(vector_t) + vec->capacity * vec->objSize;

	return vec;
}


size_t vector_capacity(const vector_t *vec)
{
	return vec->capacity;
}


size_t vector_size(const vector_t *vec)
{
	return vec->num;
}


size_t vector_numBytes(const vector_t *vec)
{
	return vec->totalSize;
}


void *vector_at(const vector_t *vec, size_t num)
{
	if (num >= vec->num)
		return NULL;

	char *ptr = (char *)vec->data + (num * vec->objSize);
	if (vec->ptrOnly) {
		// I want the contents of this pointer, which is a pointer itself.
		void **ptrArray = (void **)ptr;
		ptr = (char *)*ptrArray;
	}
	return ptr;
}


/**
 * @brief   Find specified data in vector.
 * @param   vec  the vector
 * @param   data  the data to find
 * @return  index into vector that contains \a data
 */
//int vector_find(const vector_t *vec, void *data);

// minimize capacity of vector
//int vector_reduce(vector_t *vec);


int vector_append(vector_t **vecp, const void *data)
{
	vector_t *vec = *vecp;
	if (vec->num == vec->capacity) {
		size_t newcap = vec->capacity + vec->step;
		//printf("## increasing capacity from %d to %d\n", vec->capacity, newcap);
		vector_t *newvec = (vector_t *)realloc(vec, sizeof(vector_t) + newcap * vec->objSize);
		if (newvec == NULL) {
			log_err("Error reallocating for new (increased) vector size.\n");
			return -1;
		}
		vec = newvec;
		*vecp = vec;
		vec->capacity = newcap;
		vec->totalSize = sizeof(vector_t) + vec->capacity * vec->objSize;
	}
	char *dst_ptr = vec->data + (vec->num * vec->objSize);
	if (vec->ptrOnly) {
		// Store pointer itself, not contents.
		void **ptrArray = (void **)dst_ptr;
		*ptrArray = (void *)data;
	} else {
		memcpy(dst_ptr, data, (unsigned)vec->objSize);
	}
	vec->num += 1;

	return 0;
}
//void vector_append_n(vector_t **vecp, const void *data, int num);


int vector_remove_at(vector_t **vecp, size_t num)
{
	vector_t *vec = *vecp;
	if (num >= vec->num)
		return -1;

	char *ptr = (char *)vec->data + (num * vec->objSize);
	char *realptr = ptr;
	if (vec->ptrOnly) {
		// Use stored pointer for freeing, not pointer to it.
		void **ptrArray = (void **)ptr;
		realptr = (char *)*ptrArray;
	}
	if (vec->freefunc)
		(vec->freefunc)(realptr);

	vec->num -= 1;
	assert(vec->num >= num);
	size_t trailing = vec->num - num;
	if (trailing > 0) {
		// There are more entries after this one that have to be moved.
		size_t tocopy = trailing * vec->objSize;
		memmove(ptr, ptr + vec->objSize, tocopy);
	}
	// Now eventually reduce capacity.
	if ((vec->num <= vec->capacity - vec->step) && (vec->capacity > vec->initial_capacity)) {
		//printf("should reduce capacity from %d to %d\n", vec->capacity, vec->capacity - vec->step);
		size_t newcap = vec->capacity - vec->step;
		vector_t *newvec = (vector_t *)realloc(vec, sizeof(vector_t) + newcap * vec->objSize);
		if (newvec == NULL) {
			log_err("Error reallocating for new (decreased) vector size.\n");
			return -1;
		}
		vec = newvec;
		*vecp = vec;
		vec->capacity = newcap;
		vec->totalSize = sizeof(vector_t) + vec->capacity * vec->objSize;
	}

	return 0;
}
//int vector_remove(vector_t **vec, const void *data);
//void vector_remove_last(vector_t *vec)


int vector_remove_all(vector_t **vecp)
{
	vector_t *vec = *vecp;
	vector_remove_all_internal(vec);
	*vecp = (vector_t *)realloc(vec, sizeof(vector_t) + vec->capacity * vec->objSize);

	return 0;
}


void vector_free(vector_t *vec)
{
	vector_remove_all_internal(vec);
	free(vec);
}
