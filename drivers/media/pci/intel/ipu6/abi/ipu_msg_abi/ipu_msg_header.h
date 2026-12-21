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

#ifndef IPU_MSG_HEADER_H_INCLUDED__
#define IPU_MSG_HEADER_H_INCLUDED__

#include "ia_gofo_msg_header.h"
/**
 *  @addtogroup ipu7_msg_abi
 *  @{
 */

#pragma pack(push, 1)

/**  Message type enumeration for the message headers */
enum ipu7_msg_type {
	/**  Type 0 is padding, which is irrelevant here. */
	IPU_MSG_TYPE_RESERVED = IA_GOFO_MSG_TYPE_RESERVED,

	/** See ia_gofo_msg_indirect */
	IPU_MSG_TYPE_INDIRECT = IA_GOFO_MSG_TYPE_INDIRECT,

	/** See ia_gofo_msg_log */
	IPU_MSG_TYPE_DEV_LOG = IA_GOFO_MSG_TYPE_LOG,

	/** See ia_gofo_msg_general_err */
	IPU_MSG_TYPE_GENERAL_ERR = IA_GOFO_MSG_TYPE_GENERAL_ERR,

	IPU_MSG_TYPE_DEV_OPEN = 4,
	IPU_MSG_TYPE_DEV_OPEN_ACK = 5,
	IPU_MSG_TYPE_GRAPH_OPEN = 6,
	IPU_MSG_TYPE_GRAPH_OPEN_ACK = 7,
	IPU_MSG_TYPE_TASK_REQ = 8,
	IPU_MSG_TYPE_TASK_DONE = 9,
	IPU_MSG_TYPE_GRAPH_CLOSE = 10,
	IPU_MSG_TYPE_GRAPH_CLOSE_ACK = 11,
	IPU_MSG_TYPE_DEV_CLOSE = 12,
	IPU_MSG_TYPE_DEV_CLOSE_ACK = 13,
	IPU_MSG_TYPE_TERM_EVENT = 14,
	IPU_MSG_TYPE_N,
};

#pragma pack(pop)
/**  @} */
#endif
