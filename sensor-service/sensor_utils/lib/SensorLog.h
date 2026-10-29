/* Copyright (c) 2021, The Linux Foundation. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above
 *       copyright notice, this list of conditions and the following
 *       disclaimer in the documentation and/or other materials provided
 *       with the distribution.
 *     * Neither the name of The Linux Foundation, nor the names of its
 *       contributors may be used to endorse or promote products derived
 *       from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED "AS IS" AND ANY EXPRESS OR IMPLIED
 * WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
 * OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
 * IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Changes from Qualcomm Innovation Center, Inc. are provided under the following license:
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#ifndef __SENSOR_LOG__
#define __SENSOR_LOG__

#include <ctype.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <pthread.h>
#include <utils/Log.h>
#ifdef __cplusplus
#include <vector>
#endif

extern int DEBUG_LEVEL;

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SENSOR_LOG_FATAL = 0,
    SENSOR_LOG_ERROR,
    SENSOR_LOG_WARN,
    SENSOR_LOG_INFO,
    SENSOR_LOG_DEBUG,
    SENSOR_LOG_VERBOSE
} SensorLogLevel;

typedef enum {
    SENSOR_LOG_ID_HAL_DAEMON = 0,
    SENSOR_LOG_ID_CLIENT_LIB
} SensorLogComponent;

int SensorLogRegister(SensorLogComponent component);
void SensorLogUnregister(void);
int SensorLogWrite(SensorLogLevel level, const char *fmt, ...)
#ifdef __GNUC__
    __attribute__((format(printf, 2, 3)))
#endif
    ;
int SensorLogBackendActive(void);
int SensorLogDefaultEnabled(SensorLogLevel level);

#ifdef __cplusplus
}
#endif

#define SENSOR_LOG_DEFAULT_E(...) \
    do { if (SensorLogDefaultEnabled(SENSOR_LOG_ERROR)) ALOGE(__VA_ARGS__); } while (0)
#define SENSOR_LOG_DEFAULT_W(...) \
    do { if (SensorLogDefaultEnabled(SENSOR_LOG_WARN)) ALOGW(__VA_ARGS__); } while (0)
#define SENSOR_LOG_DEFAULT_I(...) \
    do { if (SensorLogDefaultEnabled(SENSOR_LOG_INFO)) ALOGI(__VA_ARGS__); } while (0)
#define SENSOR_LOG_DEFAULT_D(...) \
    do { if (SensorLogDefaultEnabled(SENSOR_LOG_DEBUG)) ALOGD(__VA_ARGS__); } while (0)
#define SENSOR_LOG_DEFAULT_V(...) \
    do { if (SensorLogDefaultEnabled(SENSOR_LOG_VERBOSE)) ALOGV(__VA_ARGS__); } while (0)

#define SENSOR_LOGE(...) \
    do { if (!SensorLogWrite(SENSOR_LOG_ERROR, __VA_ARGS__)) SENSOR_LOG_DEFAULT_E(__VA_ARGS__); } while (0)
#define SENSOR_LOGW(...) \
    do { if (!SensorLogWrite(SENSOR_LOG_WARN, __VA_ARGS__)) SENSOR_LOG_DEFAULT_W(__VA_ARGS__); } while (0)
#define SENSOR_LOGI(...) \
    do { if (!SensorLogWrite(SENSOR_LOG_INFO, __VA_ARGS__)) SENSOR_LOG_DEFAULT_I(__VA_ARGS__); } while (0)
#define SENSOR_LOGD(...) \
    do { if (!SensorLogWrite(SENSOR_LOG_DEBUG, __VA_ARGS__)) SENSOR_LOG_DEFAULT_D(__VA_ARGS__); } while (0)
#define SENSOR_LOGV(...) \
    do { if (!SensorLogWrite(SENSOR_LOG_VERBOSE, __VA_ARGS__)) SENSOR_LOG_DEFAULT_V(__VA_ARGS__); } while (0)

#define MAX_FIR_COEF_ORDER          20

void SetSensorDebugLevel(int debug_level);

int SensorReadDebugLevel();

/**
 * CheckDiagEnabled : Checks if diag for a client is enabled
 * @param client_name: Client name to check if diag is enabled
 * @return Returns 1 if the diag is enabled for the client, else returns 0.
 */
int CheckDiagEnabled(const char *client_name);


/**
 * GetFIRCoefficient: Get the FIR coefficients
 * @param coef: array to store coefficients
 * @param suffix: suffix for sensor conf key (eg:suffix=ACC_400 means look for FIR_COEFFICIENT_ACC_400 and so on)
 * @return Returns size of coefficient array on success else returns -1
 */
#ifdef __cplusplus
int GetFIRCoefficient(std::vector<float> &coef, char *suffix);
#endif

#endif //__SENSOR_LOG__
