/**
 * @file
 * @brief  Generic hash table implementation.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 *
 * A simple hash table implementation. Use as follows:
 * <pre>
 *   hash_t *hash = hash_new(0, NULL, NULL);
 *   char *key = "foo";
 *   char *value = "any data; for instance, some text";
 *   hash_insert(hash, key, value);
 *   ...
 *   char *res = hash_lookup(hash, key);
 * </pre>
 */

#ifndef HASH_H
#define HASH_H


#include <stdbool.h>


#if defined(__cplusplus)
extern "C" {
#endif


#ifndef DOXYGEN_SHOULD_SKIP_THIS
// Allow compiler some fancy optimizations.
#ifdef __GNUC__
# ifndef PURE_FUNCTION
#  define PURE_FUNCTION       __attribute__ ((pure))
# endif
#else
# ifndef PURE_FUNCTION
#  define PURE_FUNCTION       /* nothing */
# endif
#endif
#endif


/*------------------------------------------------------------------------*
 *  global definitions                                                    *
 *------------------------------------------------------------------------*/

/** A whole hash table is represented by an (opaque) @a hash_t */
typedef struct _hash_s hash_t;


/** Function for calculating hash of specified key. */
typedef unsigned int (*hash_func_t)(const void *key);


/** Function for comparing keys. */
typedef bool (*hash_equal_func_t)(const void *key1, const void *key2);

/** Function to perform on nodes on hash_foreach() */
typedef void (*user_func)(void *key, void *value, void *data);


/** Function to free memory allocated for a key */
typedef void (*hash_key_destroy_func)(void *key);

/** Function to free memory allocated for a value */
typedef void (*hash_value_destroy_func)(void *value);

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

/**
 * @brief   Create new hash table with specified parameters.
 *
 * This is a shortcut to hash_new_full(). Upon removal of an entry, no action
 * is perfomed on it; users must keep track of memory themselves.
 *
 * @param   minsize  initial (and minimum) hash size
 * @param   hash_func  function for calculating hash of a key
 * @param   key_equal_func  function for comparing two keys for equality
 * @return  a new hash table
 */
hash_t *hash_new(unsigned minsize, hash_func_t hash_func, hash_equal_func_t key_equal_func);

/**
 * @brief   Create new hash table with specified, extensive parameters.
 * @param   minsize  initial (and minimum) hash size
 * @param   hash_func  function for calculating hash of a key
 * @param   key_equal_func  function for comparing two keys for equality
 * @param   key_destroy_func  function to destroy a hash key on removal
 * @param   value_destroy_func  function to destroy a hash value on removal
 * @return  a new hash table
 */
hash_t *hash_new_full(unsigned minsize, hash_func_t hash_func, hash_equal_func_t key_equal_func,
                      hash_key_destroy_func key_destroy_func, hash_value_destroy_func value_destroy_func);

/**
 * @brief   Release hash table and free all associated resources.
 *
 * After this operation, the @a table pointer is no longer valid.
 *
 * @param   table  the hash table
 */
void hash_free(hash_t *table);

/**
 * @brief   Return value for specified key from hash table.
 * @param   table  the hash table
 * @param   key  the key to lookup
 * @return  the value that has been associated with @a key
 * @return  NULL if no value is associated with @a key
 */
void *hash_lookup(const hash_t *table, const void *key) PURE_FUNCTION;

/**
 * @brief   Insert specified key:value pair into hash table.
 * @param   table  the hash table
 * @param   key  some arbitrary key
 * @param   value  the value that is to be associated with @a key
 * @todo    should return whether @a key was already present in @a table
 */
void hash_insert(hash_t *table, void *key, void *value);

/**
 * @brief   Remove entry with specified key from hash table.
 * @param   table  the hash table
 * @param   key  the key to remove
 * @return  1 if key was present, 0 otherwise
 */
int hash_remove(hash_t *table, void *key);

/**
 * @brief   Remove all entries from hash table.
 * @param   table  the hash table
 */
void hash_remove_all(hash_t *table);

/**
 * @brief   Call specified functions with specified data argument on all entries of specified hash table.
 * @param   table  the hash table
 * @param   func  function to apply on each hash table entry
 * @param   data  extra data argument to pass to @a func
 */
void hash_foreach(hash_t *table, user_func func, void *data);

/**
 * @brief   Return number of keys (entries) in hash table.
 * @param   table  the hash table
 * @return  number of keys in hash table
 */
unsigned hash_count(const hash_t *table) PURE_FUNCTION;

/**
 * @brief   Return number of conflicts in hash table.
 * @param   table  the hash table
 * @return  number of conflicts in hash table
 */
unsigned hash_numconflicts(const hash_t *table) PURE_FUNCTION;


#if defined(__cplusplus)
}
#endif


#endif  // HASH_H
