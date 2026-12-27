/* SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com> */
/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NR_ENCODE_H_
#define NR_ENCODE_H_

#include "nr.h"

/* A bit is an octet, 0 or 1. Pointers to bits at multiples of 4 octets. */

/* k bits, highest first in `in`, to the three streams of k + 4. */
void nr_encode(const uint8_t *in, unsigned int k, uint8_t *streams);
/* The e bits that are sent, of redundancy version rv. */
void nr_match(const uint8_t *streams, unsigned int k, unsigned int rv, uint8_t *to, size_t e);
/* Works on up to 7 octets behind the last bit. */
void nr_scramble(uint8_t *bits, size_t n, uint32_t init);

#endif
