/**
 * @copyright
 * INTEL CONFIDENTIAL
 * Copyright (C) 2023 - 2025 Intel Corporation.
 * All Rights Reserved.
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
 * No License under any patent, copyright, trade secret or other intellectual
 * property right is granted to or conferred upon you by disclosure or
 * delivery of the Materials, either expressly, by implication, inducement,
 * estoppel or otherwise. Any license under such intellectual property rights
 * must be express and approved by Intel in writing.
 */

#ifndef IA_GOFO_FUSA_ABI_H_INCLUDED__
#define IA_GOFO_FUSA_ABI_H_INCLUDED__

#include <stdint.h>

#include "ia_gofo_msg_err.h"
#include "ia_gofo_msg_err_codes.h"

/** Message opcode, @see ia_gofo_fusa_message_header */
enum ia_gofo_fusa_req_opcode {
	/** FATAL test. FW will enter a critical state and will not return a response. */
	IA_GOFO_FUSA_REQ_OPCODE_RUN_ECC_FATAL_TEST = 1U,
	/** FATAL test. FW will enter a critical state and will not return a response. */
	IA_GOFO_FUSA_REQ_OPCODE_RUN_MPU_FATAL_TEST = 2U,
	/** This test should run at startup after both safety FW and safety SW are ready. */
	IA_GOFO_FUSA_REQ_OPCODE_RUN_STARTUP_TEST = 3U,
	/** This test should run periodically during standard operation. */
	IA_GOFO_FUSA_REQ_OPCODE_RUN_PERIODIC_TEST = 4U,
	IA_GOFO_FUSA_REQ_OPCODE_N,
};

/**
  * Message opcode, @see ia_gofo_fusa_message_header
  * The response opcodes should be the same as the request opcodes (@see ia_gofo_fusa_req_opcode)
  */
enum ia_gofo_fusa_resp_opcode {
	IA_GOFO_FUSA_RESP_OPCODE_RUN_ECC_FATAL_TEST = 1U,
	IA_GOFO_FUSA_RESP_OPCODE_RUN_MPU_FATAL_TEST = 2U,
	IA_GOFO_FUSA_RESP_OPCODE_RUN_STARTUP_TEST = 3U,
	IA_GOFO_FUSA_RESP_OPCODE_RUN_PERIODIC_TEST = 4U,
	IA_GOFO_FUSA_RESP_OTHER_ACK = 5U,
	IA_GOFO_FUSA_RESP_OPCODE_N,
};

/**
 *  fusa msg error groups
 */
enum ia_gofo_fusa_msg_err_groups {
	/** Reserved value.  Used only with IA_GOFO_MSG_ERR_OK & IA_GOFO_MSG_ERR_UNSPECIFED */
	IA_GOFO_FUSA_MSG_ERR_GROUP_RESERVED = IA_GOFO_MSG_ERR_GROUP_RESERVED,
	/** Generic message general errors that aren't specific to another group */
	IA_GOFO_FUSA_MSG_ERR_GROUP_GENERAL = IA_GOFO_MSG_ERR_GROUP_GENERAL,
	/** fusa messages errors */
	IA_GOFO_FUSA_MSG_ERR_GROUP_BIST = 2,
	/**
	 *  Number of items in this enumeration.
	 */
	IA_GOFO_FUSA_MSG_ERR_GROUP_N,
};

/**
 *  Error detail enumeration for error group IA_GOFO_FUSA_MSG_ERR_GROUP_BIST used exclusively
 *  in the bist tests messages
 */
enum ia_gofo_fusa_msg_err_bist {
	/** No error */
	IA_GOFO_FUSA_MSG_ERR_BIST_OK = IA_GOFO_MSG_ERR_OK,
	/** error occurred during a test that checks a hw monitor works
	 *  as expected, also known as check the chekcer test. e.g. ECC, MPU, etc.
	 *  err_detail contains debug information for postmortem of failing tests,
	 *  SW should store this struct in the trace memory.
	 */
	IA_GOFO_FUSA_MSG_ERR_BIST_HW_MONITOR_FAILURE = 1,
	/** error occurred during a test that checks for existing hw faults.
	 *  e.g. registers bitflips, uC core pipe integrity, etc.
	 *  err_detail contains debug information for postmortem of failing tests,
	 *  SW should store this struct in the trace memory.
	 */
	IA_GOFO_FUSA_MSG_ERR_BIST_HW_FAILURE = 2,
	/**
	 * Invalid fragment index.
	 * err_detail[0] is the offending fragment index
	 */
	IA_GOFO_FUSA_MSG_ERR_INVALID_FRAGMENT_INDEX = 3,
	/** number of message errors for fusa type */
	IA_GOFO_FUSA_MSG_ERR_BIST_N,
};

/** ecc fatal fragments enumeration */
enum ia_gofo_fusa_ecc_fatal_fragment {
	IA_GOFO_FUSA_ECC_FATAL_FRAGMENT_0 = 0U,
	IA_GOFO_FUSA_ECC_FATAL_FRAGMENT_1 = 1U,
	IA_GOFO_FUSA_ECC_FATAL_FRAGMENT_2 = 2U,
	IA_GOFO_FUSA_ECC_FATAL_FRAGMENT_3 = 3U,
	IA_GOFO_FUSA_ECC_FATAL_FRAGMENT_4 = 4U,
	IA_GOFO_FUSA_ECC_FATAL_FRAGMENT_5 = 5U,
	IA_GOFO_FUSA_ECC_FATAL_FRAGMENT_6 = 6U,
	IA_GOFO_FUSA_ECC_FATAL_FRAGMENT_N,
};

/** MPU fatal fragments enumeration */
enum ia_gofo_fusa_mpu_fatal_fragment {
	IA_GOFO_FUSA_MPU_FATAL_FRAGMENT_0 = 0U,
	IA_GOFO_FUSA_MPU_FATAL_FRAGMENT_N,
};

/** startup fragments enumeration */
enum ia_gofo_fusa_startup_fragment {
	IA_GOFO_FUSA_STARTUP_FRAGMENT_0 = 0U,
	IA_GOFO_FUSA_STARTUP_FRAGMENT_N,
};

/**periodic fragments enumeration */
enum ia_gofo_fusa_periodic_fragment {
	IA_GOFO_FUSA_PERIODIC_FRAGMENT_0 = 0U,
	IA_GOFO_FUSA_PERIODIC_FRAGMENT_N,
};

/* Syscom parameters. */
/* Note that there is a single input and a single output queue in the safety system */
#define IA_GOFO_FUSA_SYSCOM_OUTPUT_QUEUE_ID 0U
#define IA_GOFO_FUSA_SYSCOM_INPUT_QUEUE_ID 1U
#define IA_GOFO_FUSA_SYSCOM_NOF_QUEUES (IA_GOFO_FUSA_SYSCOM_INPUT_QUEUE_ID + 1U)

/* Message structs */
/** Shared header for all safety messages */
struct ia_gofo_fusa_message_header {
	/** See ia_gofo_fusa_req_opcode */
	uint8_t opcode;
	/** A parameter for more granular control over tests inside a single opcode. Currently unused, place 0. */
	uint8_t fragment_index;
	/**
	 * Message length not including the trailer.
	 * OPEN: The primary use of this field is to locate the position of the trailer (ia_gofo_fusa_message_trailer)
	 * in a generic way.
	 * If the trailer will not be used, consider removing this field.
	 */
	uint8_t length;
	/** padding */
	uint8_t padding[5];
};

/**
 * Trailer for all safety messages, in the future might be added to non safety messages as well.
 * OPEN: Trailer is currently unused until decision is made on whether it's needed. Currently place 0 in all fields.
 */
struct ia_gofo_fusa_message_trailer {
	/** Syscom queue ID */
	uint8_t queue_id;
	/** Message numbering.
	 * Note: starts from 1 for the first message!
	 */
	uint8_t sequence_number;
	/** checksum calculation for the message before the trailer, not including the trailer.
	 * NOTE! Padding and unused fields inside messages are included in checksum calculations and must be zeroed!
	 */
	uint16_t checksum;
	/** padding */
	uint8_t padding[4];
};

/** Request message - sent from SW to FW */
struct ia_gofo_fusa_request_message {
	/** msg header */
	struct ia_gofo_fusa_message_header msg_header;
	/** message fusa trailer */
	struct ia_gofo_fusa_message_trailer fusa_trailer;
};

/** Number of elements in ia_gofo_fusa_msg_err::err_detail_ex */
#define IA_GOFO_FUSA_MSG_ERR_MAX_EXTRA_DETAILS (4U)

/**
 * This structure is used inorder to add extra error detail elements in addition
 * to the error details inside ia_gofo_msg_err:err_detail.
 */
struct ia_gofo_fusa_msg_err {
	/**
	 * msg_err field will contain an error if the test failed.
	 * SW must store these values in trace buffer whenever error occurs.
	 */
	struct ia_gofo_msg_err msg_err;
	/**
	 * This is an extension to the msg_err struct, some tests will use the extra details fields.
	 * SW must store these values in trace buffer whenever error occurs.
	 */
	uint32_t err_detail_ex[IA_GOFO_FUSA_MSG_ERR_MAX_EXTRA_DETAILS];
};

/** Response message - sent from FW to SW */
struct ia_gofo_fusa_response_message {
	/** msg header */
	struct ia_gofo_fusa_message_header msg_header;
	/** fusa error message */
	struct ia_gofo_fusa_msg_err fusa_msg_err;
	/** message fusa trailer */
	struct ia_gofo_fusa_message_trailer fusa_trailer;
};

/** Compile time checks only - this function is not to be called! */
static inline void ia_gofo_fusa_abi_test_func(void)
{
	CHECK_ALIGN64(struct ia_gofo_fusa_message_header);
	CHECK_ALIGN64(struct ia_gofo_fusa_message_trailer);
	CHECK_ALIGN64(struct ia_gofo_fusa_request_message);
	CHECK_ALIGN64(struct ia_gofo_fusa_response_message);

	CHECK_EQUAL((uint32_t)IA_GOFO_FUSA_REQ_OPCODE_RUN_ECC_FATAL_TEST,
		(uint32_t)IA_GOFO_FUSA_RESP_OPCODE_RUN_ECC_FATAL_TEST);
	CHECK_EQUAL((uint32_t)IA_GOFO_FUSA_REQ_OPCODE_RUN_MPU_FATAL_TEST,
		(uint32_t)IA_GOFO_FUSA_RESP_OPCODE_RUN_MPU_FATAL_TEST);
	CHECK_EQUAL((uint32_t)IA_GOFO_FUSA_REQ_OPCODE_RUN_STARTUP_TEST,
		(uint32_t)IA_GOFO_FUSA_RESP_OPCODE_RUN_STARTUP_TEST);
	CHECK_EQUAL((uint32_t)IA_GOFO_FUSA_REQ_OPCODE_RUN_PERIODIC_TEST,
		(uint32_t)IA_GOFO_FUSA_REQ_OPCODE_RUN_PERIODIC_TEST);
}

#endif /* IA_GOFO_FUSA_ABI_H_INCLUDED__ */
