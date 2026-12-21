/**
 * INTEL CONFIDENTIAL
 *
 * Copyright (C) 2023 Intel Corporation.
 * All Rights Reserved.
 *
 * The source code contained or described herein and all documents
 * related to the source code ("Material") are owned by Intel Corporation
 * or licensors. Title to the Material remains with Intel
 * Corporation or its licensors. The Material contains trade
 * secrets and proprietary and confidential information of Intel or its
 * licensors. The Material is protected by worldwide copyright
 * and trade secret laws and treaty provisions. No part of the Material may
 * be used, copied, reproduced, modified, published, uploaded, posted,
 * transmitted, distributed, or disclosed in any way without Intel's prior
 * express written permission.
 *
 * No License under any patent, copyright, trade secret or other intellectual
 * property right is granted to or conferred upon you by disclosure or
 * delivery of the Materials, either expressly, by implication, inducement,
 * estoppel or otherwise. Any license under such intellectual property rights
 * must be express and approved by Intel in writing.
 */

#ifndef SYSCOM_QUEUE_ABI_H_INCLUDED__
#define SYSCOM_QUEUE_ABI_H_INCLUDED__

#include "ia_gofo_syscom_abi.h"

#pragma pack(push, 1)

/**
 * Queue indices structure to reside in DMEM.
 * This is the shared
 * part of syscom that both host and firmware read/write.
 */
struct syscom_queue_indices_s {
	/**
	 * Index to token in the front of queue
	 * This will be the next token to dequeue. Only consumer can
	 * write to this variable.
	 *
	 * Note: For now, only lowest byte is in use --> max value is 127.
	 * Defining at 32 bit because
	 * that is the smallest atomic read/write that
	 * both host and FW can support together
	 */
	uint32_t read_index;

	/**
	 * Index to the token in the rear of queue
	 * This was the last token queued. The next token will go after this.
	 * Only producer can write to this variable.
	 *
	 * Note: For now, only lowest byte is in use --> max value is 127.
	 * Defining at 32 bit because
	 * that is the smallest atomic read/write that
	 * both host and FW can support together
	 */
	uint32_t write_index;
};

#pragma pack(pop)

/** Compile time checks only - this function is not to be called! */
static inline void syscom_queue_abi_test_func(void)
{
	CHECK_ALIGN64(struct syscom_queue_indices_s);
}

#endif
