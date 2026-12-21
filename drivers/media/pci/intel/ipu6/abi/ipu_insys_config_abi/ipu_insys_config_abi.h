/* INTEL CONFIDENTIAL
 *
 * Copyright (C) 2021 - 2023 Intel Corporation.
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


#ifndef IPU_INSYS_CONFIG_ABI_H_INCLUDED__
#define IPU_INSYS_CONFIG_ABI_H_INCLUDED__

#include "ipu7_insys_types.h"
#include "ia_gofo_logger_config_struct_abi.h"

#include "ipu7_config_abi.h"


/**
 * INSYS specific config.
 */
struct ipu7_insys_config {
	/**
	 * timeout val in millisecond.
	 */
	uint32_t timeout_val_ms;
	/**  @see ia_gofo_boot_config.subsys_config */
	struct ia_gofo_logger_config logger_config;

	/** HW watchdog configuration */
	struct ipu7_wdt_abi wdt_config;
};


#endif
