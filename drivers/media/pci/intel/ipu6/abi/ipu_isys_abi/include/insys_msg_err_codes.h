/*
 * INTEL CONFIDENTIAL
 *
 * Copyright (C) 2021 - 2025 Intel Corporation.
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

#ifndef INSYS_MSG_ERR_CODES_H_INCLUDED__
#define INSYS_MSG_ERR_CODES_H_INCLUDED__

/**
 * @addtogroup insys_msg_abi
 * @{
 */

#include "ia_gofo_msg_err_codes.h"

/**
 *  Error groups define broad categories of errors in ack messages.
 *  This enumeration defines the error groups for INSYS.
 */
enum insys_msg_err_groups {
	/** Reserved value.  Used only with IA_GOFO_MSG_ERR_OK & IA_GOFO_MSG_ERR_UNSPECIFED */
	INSYS_MSG_ERR_GROUP_RESERVED = IA_GOFO_MSG_ERR_GROUP_RESERVED,
	/**
	 *  Generic message general errors that aren't specific to another group.  See ia_gofo_msg_err_general for
	 *  individual errors.
	 */
	INSYS_MSG_ERR_GROUP_GENERAL = IA_GOFO_MSG_ERR_GROUP_GENERAL,
	/** Stream open/start/flush/abort/stop messages errors.  See insys_msg_err_stream for individual errors. */
	INSYS_MSG_ERR_GROUP_STREAM = 2,
	/** Capture messages errors.  See insys_msg_err_capture for individual errors. */
	INSYS_MSG_ERR_GROUP_CAPTURE = 3,

	/**
	 *  Number of items in this enumeration.
	 */
	INSYS_MSG_ERR_GROUP_N,
};

/** @} */

#endif
