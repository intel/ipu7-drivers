/*
 * INTEL CONFIDENTIAL
 *
 * Copyright (C) 2019 - 2021 Intel Corporation.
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

#ifndef IPU_MSG_ABI_H_INCLUDED__
#define IPU_MSG_ABI_H_INCLUDED__

/**
 * @defgroup ipu7_msg_abi IPU Processing System (PS) Messaging Application Binary Interface
 * See @ref ipu7_sw_fw_states "IPU SW FW ABI State Machine"
 * and
 * @ref ipu7_sw_fw_msgs "IPU SW FW ABI Messaging Format and FGraph Model"
 * @{
 */

/**
 * @file ipu7_msg_abi.h
 * Convenience header to include all sub-headers describing the
 * messaging protocol between IPU software and firmware
 *
 * @ref ipu7_sw_fw_states "IPU SW FW ABI State Machine"
 */

/**
 * Tool not yet available
 * @mscfile ipu7_sw_fw.signalling "SW-FW Interface Sequence
 * (Place holder - MSCGEN tool integration not yet available"
 */

#include "ia_gofo_msg_indirect.h"
#include "ipu7_msg_device.h"
#include "ipu7_msg_graph.h"

/** @} */

#endif

