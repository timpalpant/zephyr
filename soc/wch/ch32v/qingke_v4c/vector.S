/*
 * Copyright (c) 2025 MASSDRIVER EI (massdriver.space)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/toolchain.h>

#ifndef CONFIG_VECTOR_TABLE_SIZE
#error "VECTOR_TABLE_SIZE must be defined"
#endif

/* Exports */
GTEXT(__start)

/* Imports */
GTEXT(__initialize)

SECTION_FUNC(vectors, ivt)
	.option norvc
	/*
	 * The core starts in the alias of the flash at address 0. Continue in
	 * the main flash zone, where the image is linked. A bootloader may
	 * have placed it at an offset.
	 */
	lui	x5, %hi(1f)
	jr	%lo(1f)(x5)
1:
	j       __start
	.rept   CONFIG_VECTOR_TABLE_SIZE
	.word	_isr_wrapper
	.endr

SECTION_FUNC(vectors, __start)
	/* The vector table is at the start of the image. */
	lui	a0, %hi(ivt)
	addi	a0, a0, %lo(ivt)
	ori	a0, a0, 0xf
	csrw	mtvec, a0
	j	__initialize
