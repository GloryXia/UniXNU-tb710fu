/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host unit tests for Tb710fuRtc.h (PMK8550 RTC + guarded SDAM@7100 offset). */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "Tb710fuRtc.h"

namespace {

struct FakeRtc {
    uint8_t ctrl;
    uint32_t seq[16];
    size_t seqCount;
    size_t seqIdx;
    int forceError;
};

int fakeRead8(void *ctx, uint8_t reg, uint8_t *val)
{
    FakeRtc *f = static_cast<FakeRtc *>(ctx);
    if (f->forceError != 0) {
        return f->forceError;
    }
    if (reg == opd2515_aux::kRtcRegCtrl) {
        *val = f->ctrl;
        return 0;
    }
    if (reg >= opd2515_aux::kRtcRegReadData && reg < opd2515_aux::kRtcRegReadData + 4u) {
        const size_t idx = (f->seqIdx < f->seqCount) ? f->seqIdx : (f->seqCount - 1u);
        const uint32_t sample = f->seq[idx];
        const uint8_t shift = static_cast<uint8_t>((reg - opd2515_aux::kRtcRegReadData) * 8u);
        *val = static_cast<uint8_t>((sample >> shift) & 0xffu);
        if (reg == opd2515_aux::kRtcRegReadData + 3u && f->seqIdx + 1u < f->seqCount) {
            f->seqIdx++;
        }
        return 0;
    }
    return -1;
}

struct FakeSdam {
    uint8_t regs[256];
    unsigned writes;
};

int fakeSdamWrite8(void *ctx, uint8_t reg, uint8_t val)
{
    FakeSdam *s = static_cast<FakeSdam *>(ctx);
    s->regs[reg] = val;
    s->writes++;
    return 0;
}

void testDisabledRtcRejected()
{
    FakeRtc f{};
    f.ctrl = 0x00u; /* enable bit clear */
    f.seq[0] = 100u;
    f.seqCount = 1u;
    uint32_t out = 0u;
    assert(tb710fu_rtc::tb710fu_rtc_read_counter(fakeRead8, &f, &out) == -2);
}

void testDualReadStabilityAndRollover()
{
    /* Stable exact match */
    FakeRtc exact{};
    exact.ctrl = opd2515_aux::kRtcCtrlEnable;
    exact.seq[0] = 12345u;
    exact.seq[1] = 12345u;
    exact.seqCount = 2u;
    uint32_t out = 0u;
    assert(tb710fu_rtc::tb710fu_rtc_read_counter(fakeRead8, &exact, &out) == 0);
    assert(out == 12345u);

    /* 1-second boundary rollover */
    FakeRtc roll{};
    roll.ctrl = opd2515_aux::kRtcCtrlEnable;
    roll.seq[0] = 100u;
    roll.seq[1] = 101u;
    roll.seqCount = 2u;
    assert(tb710fu_rtc::tb710fu_rtc_read_counter(fakeRead8, &roll, &out) == 0);
    assert(out == 101u);

    /* Torn read followed by retry success */
    FakeRtc retry{};
    retry.ctrl = opd2515_aux::kRtcCtrlEnable;
    retry.seq[0] = 100u;
    retry.seq[1] = 500u;
    retry.seq[2] = 500u;
    retry.seq[3] = 501u;
    retry.seqCount = 4u;
    assert(tb710fu_rtc::tb710fu_rtc_read_counter(fakeRead8, &retry, &out) == 0);
    assert(out == 501u);

    /* Persistent torn reads rejected */
    FakeRtc torn{};
    torn.ctrl = opd2515_aux::kRtcCtrlEnable;
    torn.seq[0] = 100u;
    torn.seq[1] = 500u;
    torn.seq[2] = 900u;
    torn.seq[3] = 1300u;
    torn.seq[4] = 1700u;
    torn.seq[5] = 2100u;
    torn.seq[6] = 2500u;
    torn.seq[7] = 2900u;
    torn.seqCount = 8u;
    assert(tb710fu_rtc::tb710fu_rtc_read_counter(fakeRead8, &torn, &out) == -3);
}

void testValidSdamCellAtInit()
{
    const uint32_t rtcSec = 100000u;
    const uint64_t expectedWall = 1798598400ULL; /* 2026-12-30T00:00:00Z */
    const uint32_t cell = static_cast<uint32_t>(expectedWall - rtcSec);

    tb710fu_rtc::Tb710fuRtcState st{};
    tb710fu_rtc::tb710fu_rtc_init_state(st, rtcSec, true, cell, true);
    assert(st.initialized);
    assert(st.hasOffset);

    uint64_t wall = 0ULL;
    assert(tb710fu_rtc::tb710fu_rtc_wall_seconds(st, rtcSec + 3600u, &wall));
    assert(wall == expectedWall + 3600ULL);
}

void testForeignSdamCellNeverOverwritten()
{
    const uint32_t rtcSec = 1000u;
    const uint32_t foreignCell = 0x123456u; /* puts unix far below 2024 */
    tb710fu_rtc::Tb710fuRtcState st{};
    tb710fu_rtc::tb710fu_rtc_init_state(st, rtcSec, true, foreignCell, true);
    assert(!st.hasOffset);

    uint64_t wall = 0ULL;
    assert(!tb710fu_rtc::tb710fu_rtc_wall_seconds(st, rtcSec, &wall));

    const uint64_t target = 1798598400ULL;
    bool shouldWrite = true;
    uint32_t newCell = 0u;
    assert(tb710fu_rtc::tb710fu_rtc_plan_set(st, rtcSec, target, true, foreignCell,
                                             &shouldWrite, &newCell));
    assert(!shouldWrite); /* must never overwrite foreign SDAM cell */
    assert(tb710fu_rtc::tb710fu_rtc_wall_seconds(st, rtcSec + 60u, &wall));
    assert(wall == target + 60ULL);
}

void testEmptySdamWriteAndDedup()
{
    const uint32_t rtcSec = 50000u;
    const uint64_t target = 1798598400ULL;
    tb710fu_rtc::Tb710fuRtcState st{};
    tb710fu_rtc::tb710fu_rtc_init_state(st, rtcSec, true, 0u, true);
    assert(!st.hasOffset);

    bool shouldWrite = false;
    uint32_t newCell = 0u;
    assert(tb710fu_rtc::tb710fu_rtc_plan_set(st, rtcSec, target, true, 0u,
                                             &shouldWrite, &newCell));
    assert(shouldWrite);
    assert(newCell == static_cast<uint32_t>(target - rtcSec));

    FakeSdam sdam{};
    assert(tb710fu_rtc::tb710fu_rtc_write_u32_le(fakeSdamWrite8, &sdam,
                                                opd2515_aux::kSdamRtcOffCell, newCell) == 0);
    assert(sdam.writes == 4u);

    /* Setting within +/- 2s skips SDAM write to avoid wear / rewrite loops */
    bool shouldWriteAgain = true;
    uint32_t newCellAgain = 0u;
    assert(tb710fu_rtc::tb710fu_rtc_plan_set(st, rtcSec, target + 2ULL, true, newCell,
                                             &shouldWriteAgain, &newCellAgain));
    assert(!shouldWriteAgain);

    /* Setting beyond 2s delta writes updated cell */
    assert(tb710fu_rtc::tb710fu_rtc_plan_set(st, rtcSec, target + 10ULL, true, newCell,
                                             &shouldWriteAgain, &newCellAgain));
    assert(shouldWriteAgain);
    assert(newCellAgain == newCell + 10u);
}

void testReadOnlySdamUsesMemoryOffset()
{
    const uint32_t rtcSec = 2000u;
    const uint64_t target = 1798598400ULL;
    tb710fu_rtc::Tb710fuRtcState st{};
    tb710fu_rtc::tb710fu_rtc_init_state(st, rtcSec, false, 0u, false);

    bool shouldWrite = true;
    uint32_t newCell = 0u;
    assert(tb710fu_rtc::tb710fu_rtc_plan_set(st, rtcSec, target, false, 0u,
                                             &shouldWrite, &newCell));
    assert(!shouldWrite);

    uint64_t wall = 0ULL;
    assert(tb710fu_rtc::tb710fu_rtc_wall_seconds(st, rtcSec + 300u, &wall));
    assert(wall == target + 300ULL);
}

} /* namespace */

int main()
{
    testDisabledRtcRejected();
    testDualReadStabilityAndRollover();
    testValidSdamCellAtInit();
    testForeignSdamCellNeverOverwritten();
    testEmptySdamWriteAndDedup();
    testReadOnlySdamUsesMemoryOffset();
    printf("PASS: Tb710fuRtc host unit tests\n");
    return 0;
}
