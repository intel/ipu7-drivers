/*
 * INTEL CONFIDENTIAL
 *
 * Copyright (C) 2020 - 2021 Intel Corporation.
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

#ifndef IPU_MSG_ERR_CODES_H_INCLUDED__
#define IPU_MSG_ERR_CODES_H_INCLUDED__

/**
 * @addtogroup ipu7_msg_abi
 * @{
 */

#include "ia_gofo_msg_err_codes.h"

/**
 *  Error groups define broad categories of errors in ack messages
 *  @todo log messages too?
 *  These are the basic groups common to all applications based on
 *  this messaging protocol.
 *  Some groups ID are reserved for application specific extensions.
 *  See IPU_MSG_ERR_GROUP_APP_EXT_START
 */
enum ipu7_msg_err_groups {
	/** Reserved value.  Used only with IPU_MSG_ERR_OK & IPU_MSG_ERR_UNSPECIFED */
	IPU_MSG_ERR_GROUP_RESERVED = IA_GOFO_MSG_ERR_GROUP_RESERVED,
	/** Generic message general errors that aren't specific to another group */
	IPU_MSG_ERR_GROUP_GENERAL = IA_GOFO_MSG_ERR_GROUP_GENERAL,
	/** Device open/close errors */
	IPU_MSG_ERR_GROUP_DEVICE = 2,
	/** Graph open/close errors */
	IPU_MSG_ERR_GROUP_GRAPH = 3,
	/** Task request errors */
	IPU_MSG_ERR_GROUP_TASK = 4,

	/**
	 *  Number of items in this enumeration.
	 *  Cannot be larger than IPU_MSG_ERR_GROUP_APP_EXT_START
	 */
	IPU_MSG_ERR_GROUP_N,
};

/** @} */

#endif
