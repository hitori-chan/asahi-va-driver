/*
 * Object handle table.
 *
 * Copyright (C) 2026 Ondrej Jirman <megi@xff.cz>
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdlib.h>
#include <string.h>

#include "v4l2_request.h"

#define V4L2R_HANDLES_INITIAL	32

int v4l2r_handles_init(struct v4l2r_handles *h, uint32_t id_offset)
{
	h->slots = calloc(V4L2R_HANDLES_INITIAL, sizeof(*h->slots));
	if (!h->slots)
		return -1;

	h->size = V4L2R_HANDLES_INITIAL;
	h->id_offset = id_offset;
	return 0;
}

void v4l2r_handles_destroy(struct v4l2r_handles *h)
{
	for (unsigned int i = 0; i < h->size; i++)
		free(h->slots[i]);
	free(h->slots);
	h->slots = NULL;
	h->size = 0;
}

uint32_t v4l2r_handles_insert(struct v4l2r_handles *h, void *object)
{
	unsigned int i;

	for (i = 0; i < h->size; i++) {
		if (!h->slots[i])
			break;
	}

	if (i == h->size) {
		unsigned int size = h->size * 2;
		void **slots = realloc(h->slots, size * sizeof(*slots));
		if (!slots)
			return VA_INVALID_ID;
		memset(slots + h->size, 0, h->size * sizeof(*slots));
		h->slots = slots;
		h->size = size;
	}

	h->slots[i] = object;
	return h->id_offset + i;
}

uint32_t v4l2r_handles_alloc(struct v4l2r_handles *h, size_t object_size)
{
	void *object = calloc(1, object_size);
	uint32_t id;

	if (!object)
		return VA_INVALID_ID;

	id = v4l2r_handles_insert(h, object);
	if (id == VA_INVALID_ID)
		free(object);

	return id;
}

void *v4l2r_handles_lookup(struct v4l2r_handles *h, uint32_t id)
{
	uint32_t index = id - h->id_offset;

	if (id < h->id_offset || index >= h->size)
		return NULL;

	return h->slots[index];
}

void *v4l2r_handles_take(struct v4l2r_handles *h, uint32_t id)
{
	uint32_t index = id - h->id_offset;
	void *object;

	if (id < h->id_offset || index >= h->size)
		return NULL;

	object = h->slots[index];
	h->slots[index] = NULL;
	return object;
}

void v4l2r_handles_free(struct v4l2r_handles *h, uint32_t id)
{
	free(v4l2r_handles_take(h, id));
}

int v4l2r_array_reserve(void **array, unsigned int *alloc_elements,
			unsigned int needed, size_t element_size)
{
	unsigned int alloc = *alloc_elements;
	void *grown;

	if (needed <= alloc)
		return 0;

	if (!alloc)
		alloc = 8;
	while (alloc < needed)
		alloc *= 2;

	grown = realloc(*array, (size_t)alloc * element_size);
	if (!grown)
		return -1;

	*array = grown;
	*alloc_elements = alloc;
	return 0;
}

void *v4l2r_handles_next(struct v4l2r_handles *h, unsigned int *iter,
			 uint32_t *id)
{
	for (unsigned int i = *iter; i < h->size; i++) {
		if (h->slots[i]) {
			*iter = i + 1;
			if (id)
				*id = h->id_offset + i;
			return h->slots[i];
		}
	}

	*iter = h->size;
	return NULL;
}
