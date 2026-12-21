/*
* INTEL CONFIDENTIAL
*
* Copyright (C) 2013 - 2025 Intel Corporation.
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


#ifndef IPU_INSYS_Q_DEFS_H_INCLUDED__
#define IPU_INSYS_Q_DEFS_H_INCLUDED__

/** INYSYS queue defs - general */
/** MSG, LOG, RESERVED output queues */
#define IPU_INSYS_MAX_OUTPUT_QUEUES (3U)
/** Max number of supported virtual streams */
#ifdef INSYS_32_STREAMS_SUPPORT
#define IPU_INSYS_STREAM_ID_MAX (32U)
#else
#define IPU_INSYS_STREAM_ID_MAX (16U)
#endif
/** DEV + MSG (for each stream) */
#define IPU_INSYS_MAX_INPUT_QUEUES (IPU_INSYS_STREAM_ID_MAX + 1U)
/** INSYS queue defs - output queues */
#define IPU_INSYS_OUTPUT_FIRST_QUEUE	(0U)
#define IPU_INSYS_OUTPUT_LAST_QUEUE	(IPU_INSYS_MAX_OUTPUT_QUEUES - 1U)
/** OUT queues */
#define IPU_INSYS_OUTPUT_MSG_QUEUE		(IPU_INSYS_OUTPUT_FIRST_QUEUE)
#define IPU_INSYS_OUTPUT_LOG_QUEUE		(IPU_INSYS_OUTPUT_FIRST_QUEUE + 1U)
#define IPU_INSYS_OUTPUT_RESERVED_QUEUE	(IPU_INSYS_OUTPUT_LAST_QUEUE)
/** INSYS queue defs - input queues */
#define IPU_INSYS_INPUT_FIRST_QUEUE	(IPU_INSYS_MAX_OUTPUT_QUEUES)
#define IPU_INSYS_INPUT_LAST_QUEUE	(IPU_INSYS_INPUT_FIRST_QUEUE + IPU_INSYS_MAX_INPUT_QUEUES - 1U)
/** IN queues */
#define IPU_INSYS_INPUT_DEV_QUEUE		(IPU_INSYS_INPUT_FIRST_QUEUE)
#define IPU_INSYS_INPUT_MSG_QUEUE		(IPU_INSYS_INPUT_FIRST_QUEUE + 1U)
#define IPU_INSYS_INPUT_MSG_MAX_QUEUE	(IPU_INSYS_MAX_INPUT_QUEUES - 1U)

#endif /* IPU_INSYS_Q_DEFS_H_INCLUDED__ */
