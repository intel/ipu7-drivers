/* INTEL CONFIDENTIAL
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


#ifndef IPU_CONFIG_ABI_H_INCLUDED__
#define IPU_CONFIG_ABI_H_INCLUDED__

#include <linux/types.h>

#define IPU_CONFIG_ABI_WDT_TIMER_DISABLED 0U
#define IPU_CONFIG_ABI_CMD_TIMER_DISABLED 0U

/** HW watchdog configuration */
struct ipu7_wdt_abi {
	/**
	 * HW WDT timer#1 timeout value, provided in uSec.
	 * If value of zero used WDT will be disabled.
	 */
	uint32_t wdt_timer1_us;

	/**
	 * HW WDT timer#2 timeout value, provided in uSec.
	 * If value of zero used WDT will be disabled.
	 */
	uint32_t wdt_timer2_us;
};


#endif
