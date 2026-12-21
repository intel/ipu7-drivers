/*
 * INTEL CONFIDENTIAL
 *
 * Copyright (C) 2021 - 2022 Intel Corporation.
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

#ifndef IA_GOFO_MSG_LINK_H_INCLUDED__
#define IA_GOFO_MSG_LINK_H_INCLUDED__

/**
 * @addtogroup ia_gofo_msg_abi
 * @{
 */

#pragma pack(push, 1)

/** Data movement mechanisms between producer and consumer */
enum ia_gofo_msg_link_streaming_mode {
	/**
	 * Static Offline.
	 * This value is required to be set when FW is responsible to manage the data flow
	 * accros a link without streaming hardware support.
	 *
	 * If SW manages the timing of this data flow by holding back task requests, it
	 * should not define as a link on this interface.
	 */
	IA_GOFO_MSG_LINK_STREAMING_MODE_SOFF = 0,
	/** Dynamic Offline */
	IA_GOFO_MSG_LINK_STREAMING_MODE_DOFF = 1,
	/** Buffer chasing large memory */
	IA_GOFO_MSG_LINK_STREAMING_MODE_BCLM = 2,
	/** Buffer chasing small memory with fix starting point */
	IA_GOFO_MSG_LINK_STREAMING_MODE_BCSM_FIX = 3,
	/** Number of items in this enumeration */
	IA_GOFO_MSG_LINK_STREAMING_MODE_N
};

/**
 * SOC PBKs.
 * Enumeration of all HW PBKs instances which are external to specifics IPs.
 * Those PBK used for cross IPs connection.
 */
enum ia_gofo_soc_pbk_instance_id {
	IA_GOFO_SOC_PBK_ID0 = 0,
	IA_GOFO_SOC_PBK_ID1 = 1,
	IA_GOFO_SOC_PBK_ID_N
};

/** Maxinum number of PBK slots that may be allocated per link  */
#define IA_GOFO_MSG_LINK_PBK_MAX_SLOTS (2U)

#pragma pack(pop)

/**  @} */

#endif
