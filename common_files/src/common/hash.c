/**
 * @file
 * @brief  Generic hash table implementation.
 *
 * All rights reserved. Reproduction in whole or in part without the
 * written consent of CNGIC UVC is prohibited.
 *
 * TODO:
 * - allow efficient synchronization by using a mutex for each bucket
 * - use a lock-free concurrency-safe implementation
 */

#include <common/hash.h>

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>


/*------------------------------------------------------------------------*
 *  local definitions                                                     *
 *------------------------------------------------------------------------*/

/* a list of entries in one hash slot */
typedef struct hash_elem_s {
	void *key;
	void *value;
	struct hash_elem_s *next;
} hash_elem_t;


/* a whole hash table is represented by a 'hash_t' */
struct _hash_s {
	unsigned size;                          // hash size, should be a prime number
	unsigned minimum_size;                  // minimum hash size, should be a prime number
	unsigned numnodes;                      // number of nodes in hash
	hash_elem_t **nodes;

	hash_func_t hash_func;
	hash_equal_func_t key_equal_func;
	hash_key_destroy_func key_destroy_func;
	hash_value_destroy_func value_destroy_func;
};


/* absolute minimum and maximum allowed hash sizes (determined by primes[] table) */
#define HASH_MIN_SIZE   11
#define HASH_MAX_SIZE   13845163


/*------------------------------------------------------------------------*
 *  local variables                                                       *
 *------------------------------------------------------------------------*/

/*
 * Some prime numbers to be taken as hash table size.
 * Key to being a good prime number for hashing purposes is that the prime
 * shouldn't be too "near" a power-of-two (in order to minimize collisions).
 * That's why eg. 5, 7, 17 or 31 are not included.
 * (This particular selection of "good" prime numbers is taken from glib-2.0.)
 */
static const unsigned primes[] = {
	11,
	19,
	37,
	73,
//	89,   // recommended for java's 2n+1 expansion
	109,
	163,
	251,
	367,
	557,
	823,
	1237,
	1861,
	2777,
	4177,
	6247,
	9371,
	14057,
	21089,
	31627,
	47431,
	71143,
	106721,
	160073,
	240101,
	360163,
	540217,
	810343,
	1215497,
	1823231,
	2734867,
	4102283,
	6153409,
	9230113,
	13845163,
};

static const unsigned numprimes = (sizeof(primes) / sizeof(primes[0]));


/*------------------------------------------------------------------------*
 *  local functions                                                       *
 *------------------------------------------------------------------------*/

/* default hash function */
static unsigned int hash_func_direct(const void *key)
{
	return (unsigned int)(unsigned long)key;
}

/* default key comparison function */
static bool hash_equal_func_direct(const void *key1, const void *key2)
{
	return (key1 == key2);
}


static unsigned hash_calc_nearest_prime(unsigned num)
{
	unsigned i; for (i = 0; i < numprimes; i++)
		if (primes[i] >= num)
			return primes[i];
	return primes[numprimes - 1];
}


static hash_elem_t *hash_node_new(void *key, void *value)
{
	hash_elem_t *node = (hash_elem_t *)malloc(sizeof(hash_elem_t));
	node->key = key;
	node->value = value;
	node->next = NULL;

	return node;
}

static hash_elem_t **hash_lookup_node(const hash_t *table, const void *key)
{
	hash_elem_t **node = &table->nodes[(*table->hash_func)(key) % table->size];
	while (*node && !(*table->key_equal_func)((*node)->key, key)) {
		node = &(*node)->next;
	}
	return node;
}

static void hash_destroy_node(hash_elem_t *node,
                              hash_key_destroy_func key_destroy_func,
                              hash_value_destroy_func value_destroy_func)
{
	if (key_destroy_func)
		key_destroy_func(node->key);
	if (value_destroy_func)
		value_destroy_func(node->value);

	free(node);
}

static void remove_all_entries(hash_t *table)
{
	unsigned size = table->size;
	unsigned i; for (i = 0; i < size; ++i) {
		hash_elem_t *node = table->nodes[i];
		while (node != NULL) {
			hash_elem_t *curr = node;
			node = node->next;
			hash_destroy_node(curr, table->key_destroy_func, table->value_destroy_func);
			table->numnodes -= 1;
		}
		table->nodes[i] = NULL;
	}
}

static void hash_resize(hash_t *table)
{
	hash_elem_t *it, *next;
	hash_elem_t **new_nodes;
	unsigned int val;

	unsigned new_size = hash_calc_nearest_prime(table->numnodes);    // calc new size with prime number
	//printf("resizing from %d to new nearest prime %d\n", table->size, new_size);
//	new_size = new_size;         // adapt to MIN and MAX
	new_nodes = (hash_elem_t **)malloc(new_size * sizeof(hash_elem_t*));   //  allocate new nodes
	memset(new_nodes, 0, new_size * sizeof(hash_elem_t*));

	// Now transfer all nodes from old table to new one.
	unsigned i; for (i = 0; i < table->size; i++) {
		it = table->nodes[i];
		while (it != NULL) {
			next = it->next;
			val = (*table->hash_func)(it->key) % new_size;
			it->next = new_nodes[val];
			new_nodes[val] = it;
			it = next;
		}
	}
	free(table->nodes);
	table->nodes = new_nodes;
	table->size = new_size;
}

static inline void HASH_TABLE_RESIZE(hash_t *table)
{
	//printf("RESIZE: size is %d, numnodes is %d\n", table->size, table->numnodes);
	if ((table->size >= 3 * table->numnodes && table->size > table->minimum_size)
	  || (3 * table->size <= table->numnodes && table->size < HASH_MAX_SIZE)) {
		hash_resize(table);
	} else {
	//	printf("RESIZE: not resizing\n");
	}
}

/*------------------------------------------------------------------------*
 *  global functions                                                      *
 *------------------------------------------------------------------------*/

void *hash_lookup(const hash_t *table, const void *key)
{
	hash_elem_t **node = hash_lookup_node(table, key);
	if (*node == NULL)
		return NULL;
	return (*node)->value;
}

#if 0
// probably not useful without a user-specified comparison function
void *hash_find(const hash_t *table, const void *value)
{
	const hash_elem_t *it;
	int i;

	for (i=0; i<table->size; i++) {
		for (it = table->nodes[i]; it != NULL; it = it->next)
			if (it->value == value)  // FIXME: don't check for identity, but for equalness!
				return it->value;
	}
	return NULL;
}
#endif

hash_t *hash_new_full(unsigned minimum_size, hash_func_t hash_func, hash_equal_func_t key_equal_func,
                      hash_key_destroy_func key_destroy_func, hash_value_destroy_func value_destroy_func)
{
	if (hash_func == NULL)
		hash_func = hash_func_direct;
	if (key_equal_func == NULL)
		key_equal_func = hash_equal_func_direct;

	hash_t *table = (hash_t *)malloc(sizeof(hash_t));
	if (table == NULL) {
		fprintf(stderr, "Couldn't alloc memory for hash table.\n");
		return NULL;
	}
	table->minimum_size = hash_calc_nearest_prime(minimum_size);
	table->size = table->minimum_size;
	table->numnodes = 0;
	table->hash_func = hash_func;
	table->key_equal_func = key_equal_func;
	table->key_destroy_func = key_destroy_func;
	table->value_destroy_func = value_destroy_func;
	table->nodes = (hash_elem_t **)malloc(table->size * sizeof(hash_t *));
	if (table->nodes == NULL) {
		fprintf(stderr, "Couldn't alloc memory for hash table nodes.\n");
		free(table);
		return NULL;
	}

	unsigned i; for (i = 0; i < table->size; i++)
		table->nodes[i] = NULL;

	return table;
}

hash_t *hash_new(unsigned minimum_size, hash_func_t hash_func, hash_equal_func_t key_equal_func)
{
	return hash_new_full(minimum_size, hash_func, key_equal_func, NULL, NULL);
}

//int hash_set_minimum_size(hash_t *table, int size);

void hash_insert(hash_t *table, void *key, void *value)
{
	hash_elem_t **node = hash_lookup_node(table, key);
	if (*node) {
		// keep old key, just put new value
		if (table->key_destroy_func)
			table->key_destroy_func(key);           // free +passed+ key, keep old one
		if (table->value_destroy_func)
			table->value_destroy_func((*node)->value);
		(*node)->value = value;
	} else {
		*node = hash_node_new(key, value);
		table->numnodes += 1;
		HASH_TABLE_RESIZE(table);
	}
}

//void hash_replace(hash_t *table, void *key, void *value) {
//

unsigned hash_count(const hash_t *table)
{
	if (table == NULL)
		return 0;
	return table->numnodes;
}

int hash_remove(hash_t *table, void *key)
{
	hash_elem_t **node, *dest;

	if (table == NULL)
		return 0;

	node = hash_lookup_node(table, key);
	if (*node) {
		dest = *node;
		*node = dest->next;
		hash_destroy_node(dest, table->key_destroy_func, table->value_destroy_func);
		table->numnodes -= 1;
		HASH_TABLE_RESIZE(table);
		return 1;
	}
	return 0;
}

void hash_remove_all(hash_t *table)
{
	remove_all_entries(table);
	HASH_TABLE_RESIZE(table);
}

void hash_free(hash_t *table)
{
	remove_all_entries(table);
	free(table->nodes);
	free(table);
}

void hash_foreach(hash_t *table, user_func func, void *data)
{
	const hash_elem_t *node;
	unsigned i; for (i = 0; i < table->size; i++)
		for (node = table->nodes[i]; node != NULL; node = node->next)
			(*func)(node->key, node->value, data);
}

unsigned hash_numconflicts(const hash_t *table)
{
	const hash_elem_t *node;
	unsigned cnt = 0;
	unsigned i; for (i = 0; i < table->size; i++) {
		node = table->nodes[i];
		if ((node != NULL) && (node->next != NULL))
			cnt += 1;
	}
	return cnt;
}

void hash_dump(const hash_t *table)
{
	printf("Hash %p with %d nodes (and size %d, minsize %d):\n", (void *)table, table->numnodes, table->size, table->minimum_size);
	const hash_elem_t *node;
	unsigned i; for (i = 0; i < table->size; i++) {
		printf("entry %d = [", i);
		for (node = table->nodes[i]; node; node = node->next)
			printf("%p:%p  ", node->key, node->value);
		printf("]\n");
	}
}
