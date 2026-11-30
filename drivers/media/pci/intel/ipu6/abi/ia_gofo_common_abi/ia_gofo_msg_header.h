/*
 * INTEL CONFIDENTIAL
 *
 * Copyright (C) 2019 - 2022 Intel Corporation.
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

#ifndef IA_GOFO_MSG_HEADER_H_INCLUDED__
#define IA_GOFO_MSG_HEADER_H_INCLUDED__

/**
 *  @addtogroup ia_gofo_msg_abi
 *  @{
 */

#include "ia_gofo_tlv.h"
#include "ia_gofo_msg_err.h"

#pragma pack(push, 1)

/**  Type 0 is padding, which is irrelevant here */
#define IA_GOFO_MSG_TYPE_RESERVED 0
/** See ia_gofo_msg_indirect */
#define IA_GOFO_MSG_TYPE_INDIRECT 1
/** See ia_gofo_msg_log */
#define IA_GOFO_MSG_TYPE_LOG 2
/**
 *  This type is for returning general errors,
 *  such as header errors and SYSCOM  failures
 */
#define IA_GOFO_MSG_TYPE_GENERAL_ERR 3


/** Generic header for all message types */
struct ia_gofo_msg_header {
	/**  All messages are top level TLV "items" */
	struct ia_gofo_tlv_header tlv_header;
	/**  Additional information.  Option type ID's are scoped to the message type */
	struct ia_gofo_tlv_list msg_options;
	/**
	 *  Set by SW for commands,
	 *  and same will be returned by FW in that command's response(s)
	 */
	uint64_t user_token;
};

/** Generic header for all the ack message types */
struct ia_gofo_msg_header_ack {
	/**  Common ABI message header.  Type depends on the kind of response message. */
	struct ia_gofo_msg_header header;
	/**
	 *  Generic error structure.  err_header.error_code == 0 means ACK,
	 *  all others are an error
	 */
	struct ia_gofo_msg_err err;

};

/**
 *  Generic error message with its own message type.
 *  Dedicated for reporting general message errors, such as invalid message type in the header.
 */
struct ia_gofo_msg_general_err {
	/**  Common ack header */
	struct ia_gofo_msg_header_ack header;

};

#pragma pack(pop)

/**  @} */

/**  Compile time checks only - this function is not to be called! */
static inline void ia_gofo_msg_header_test_func(void)
{
	CHECK_ALIGN64(struct ia_gofo_msg_header);
	CHECK_ALIGN64(struct ia_gofo_msg_header_ack);
	CHECK_ALIGN64(struct ia_gofo_msg_general_err);
}

#endif
