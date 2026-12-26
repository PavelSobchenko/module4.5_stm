/*
 * protocol.c
 *
 *  Created on: 25 груд. 2026 р.
 *      Author: pavelsobchenko
 */

#include "protocol.h"

uint8_t checksum(const void *data, uint32_t len) {
	const uint8_t *b = (const uint8_t *)data;
	uint8_t sum = 0;
	while(len--) sum += *b++;
	return sum;
}


