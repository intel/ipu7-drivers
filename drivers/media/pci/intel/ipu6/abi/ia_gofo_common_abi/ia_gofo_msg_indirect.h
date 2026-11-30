/*
 * INTEL CONFIDENTIAL
 *
 * Copyright (C) 2020 - 2022 Intel Corporation. All Rights Reserved.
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

#ifndef IA_GOFO_MSG_INDIRECT_H_INCLUDED__
#define IA_GOFO_MSG_INDIRECT_H_INCLUDED__

/**
 * @addtogroup ia_gofo_msg_abi
 * @{
 */

#include "ia_gofo_common_abi.h"
#include "ia_gofo_msg_header.h"
#include "ia_gofo_msg_err_codes.h"

#pragma pack(push, 1)

/**
 * Short generic message to redirect message parsing somewhere else where the real
 * message is located.
 */
struct ia_gofo_msg_indirect {
	/**
	 *  Common ABI message header.  Type will be IA_GOFO_MSG_TYPE_INDIRECT
	 *  Exceptionally for this message type, user_data is reserved and must be set to zero.
	 *  The user_data of the referenced message may be used as usual.
	 */
	struct ia_gofo_msg_header header;

	/**  Copy of the TLV part of the message header that this one refers to. */
	struct ia_gofo_tlv_header ref_header;

	/**
	 *  Pointer to the actual message header that this message refers to.
	 *  Header must be of type TLV_HEADER_TYPE_32BIT.
	 *  and alignment must be to TLV_MSG_ALIGNMENT
	 */
	ia_gofo_addr_t ref_msg_ptr;
};

#pragma pack(pop)

/** @} */

/** Compile time checks only - this function is not to be called! */
static inline void ia_gofo_msg_indirect_test_func(void)
{
	CHECK_ALIGN64(struct ia_gofo_msg_indirect);
}

#endif

