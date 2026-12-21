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

#ifndef IA_GOFO_ABI_PLATFORM_H_INCLUDED__
#define IA_GOFO_ABI_PLATFORM_H_INCLUDED__

#ifndef NO_IA_GOFO_ABI_PLATFORM_DEPS
#include "ia_gofo_abi_platform_deps.h"
#endif

#ifndef IA_GOFO_MODULO
/**
 *  Simple modulo.  Required due to way some assert macro's work where the expression
 *  is string-ified and then the percent sign could be erroneously interpreted as part of a
 *  format string.
 */
#define IA_GOFO_MODULO(dividend, divisor) ((dividend) % (divisor))
#endif

#ifndef IA_GOFO_ASSERT
/** Empty definition to allow headers to compile if NO_IA_GOFO_ABI_PLATFORM_DEPS is defined */
#define IA_GOFO_ASSERT(expr)
#endif

#endif /* __IA_GOFO_ABI_PLATFORM_H_INCLUDED__ */
