/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure C++ helper for PMK8550 hardware RTC (PPID 0x061) and guarded
 * SDAM@7100 offset persistence (cell 0xbc).
 *
 * Zero kernel/IOKit dependencies so host unit tests exercise the exact logic
 * compiled into Tb710fuInputProbe.cpp.
 */
#ifndef TB710FU_RTC_H
#define TB710FU_RTC_H

#include <stdint.h>
#include "Opd2515AuxProto.h"

namespace tb710fu_rtc {

using Tb710fuRtcRead8Fn = int (*)(void *ctx, uint8_t reg, uint8_t *val);
using Tb710fuRtcWrite8Fn = int (*)(void *ctx, uint8_t reg, uint8_t val);

struct Tb710fuRtcState {
    bool initialized;
    bool hasOffset;
    uint64_t offsetSec;
    bool sdamWritable;
    uint32_t lastSdamCell;
};

static inline int tb710fu_rtc_read_u32_le(Tb710fuRtcRead8Fn read8, void *ctx,
                                          uint8_t baseReg, uint32_t *out)
{
    if (!read8 || !out) {
        return -1;
    }
    uint32_t val = 0u;
    for (uint8_t i = 0u; i < 4u; ++i) {
        uint8_t b = 0u;
        const int rc = read8(ctx, static_cast<uint8_t>(baseReg + i), &b);
        if (rc != 0) {
            return rc;
        }
        val |= static_cast<uint32_t>(b) << (8u * i);
    }
    *out = val;
    return 0;
}

static inline int tb710fu_rtc_write_u32_le(Tb710fuRtcWrite8Fn write8, void *ctx,
                                           uint8_t baseReg, uint32_t val)
{
    if (!write8) {
        return -1;
    }
    for (uint8_t i = 0u; i < 4u; ++i) {
        const uint8_t b = static_cast<uint8_t>((val >> (8u * i)) & 0xffu);
        const int rc = write8(ctx, static_cast<uint8_t>(baseReg + i), b);
        if (rc != 0) {
            return rc;
        }
    }
    return 0;
}

static inline int tb710fu_rtc_read_counter(Tb710fuRtcRead8Fn read8, void *ctx,
                                           uint32_t *outSec)
{
    if (!read8 || !outSec) {
        return -1;
    }
    uint8_t ctrl = 0u;
    int rc = read8(ctx, opd2515_aux::kRtcRegCtrl, &ctrl);
    if (rc != 0) {
        return rc;
    }
    if ((ctrl & opd2515_aux::kRtcCtrlEnable) == 0u) {
        return -2;
    }
    for (unsigned attempt = 0u; attempt < 4u; ++attempt) {
        uint32_t prev = 0u;
        uint32_t next = 0u;
        rc = tb710fu_rtc_read_u32_le(read8, ctx, opd2515_aux::kRtcRegReadData, &prev);
        if (rc != 0) {
            return rc;
        }
        rc = tb710fu_rtc_read_u32_le(read8, ctx, opd2515_aux::kRtcRegReadData, &next);
        if (rc != 0) {
            return rc;
        }
        if (opd2515_aux::rtcDualReadStable(prev, next)) {
            *outSec = next;
            return 0;
        }
    }
    return -3;
}

static inline void tb710fu_rtc_init_state(Tb710fuRtcState &state, uint32_t rtcSec,
                                          bool sdamReadable, uint32_t sdamCell,
                                          bool sdamWritable)
{
    state.initialized = true;
    state.hasOffset = false;
    state.offsetSec = 0ULL;
    state.sdamWritable = sdamWritable;
    state.lastSdamCell = sdamReadable ? sdamCell : 0u;

    if (sdamReadable &&
        opd2515_aux::rtcClassifyCell(sdamCell, rtcSec) == opd2515_aux::kRtcCellValid) {
        state.hasOffset = true;
        state.offsetSec = static_cast<uint64_t>(sdamCell);
        state.lastSdamCell = sdamCell;
    }
}

static inline bool tb710fu_rtc_wall_seconds(const Tb710fuRtcState &state,
                                            uint32_t rtcSec, uint64_t *outUnix)
{
    if (!state.initialized || !state.hasOffset || !outUnix) {
        return false;
    }
    const uint64_t wall = static_cast<uint64_t>(rtcSec) + state.offsetSec;
    if (wall < opd2515_aux::kRtcMinValidUnix || wall > opd2515_aux::kRtcMaxValidUnix) {
        return false;
    }
    *outUnix = wall;
    return true;
}

static inline bool tb710fu_rtc_plan_set(Tb710fuRtcState &state, uint32_t rtcSec,
                                        uint64_t targetUnix, bool sdamReadable,
                                        uint32_t existingSdamCell,
                                        bool *shouldWriteSdam, uint32_t *newSdamCell)
{
    if (shouldWriteSdam) {
        *shouldWriteSdam = false;
    }
    if (newSdamCell) {
        *newSdamCell = 0u;
    }
    if (!state.initialized) {
        return false;
    }
    if (targetUnix < opd2515_aux::kRtcMinValidUnix ||
        targetUnix > opd2515_aux::kRtcMaxValidUnix ||
        targetUnix <= static_cast<uint64_t>(rtcSec)) {
        return false;
    }

    state.hasOffset = true;
    state.offsetSec = targetUnix - static_cast<uint64_t>(rtcSec);

    if (state.sdamWritable && sdamReadable && shouldWriteSdam && newSdamCell) {
        uint32_t cell = 0u;
        if (opd2515_aux::rtcComputeNewCell(rtcSec, targetUnix, existingSdamCell, &cell)) {
            const uint32_t diff = (existingSdamCell >= cell)
                                ? (existingSdamCell - cell)
                                : (cell - existingSdamCell);
            if (existingSdamCell == 0u || diff > 2u) {
                *shouldWriteSdam = true;
                *newSdamCell = cell;
                state.lastSdamCell = cell;
            }
        }
    }
    return true;
}

} /* namespace tb710fu_rtc */

#endif /* TB710FU_RTC_H */
