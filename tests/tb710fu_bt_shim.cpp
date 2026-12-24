// Build with -idirafter tests/stubs -Ipackage/Tb710fuBluetooth.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>
#include "Tb710fuBluetoothHciShim.h"

static std::vector<uint8_t> wire;
static size_t pos, limit;
static uint32_t take(uint8_t *out, uint32_t n) {
    if (n > limit - pos) n = uint32_t(limit - pos);
    memcpy(out, wire.data() + pos, n);
    pos += n;
    return n;
}

int main() {
    Tb710fuBtVscShim shim = {};
    shim.reset();
    auto complete = [&](uint16_t op, uint8_t status) {
        uint8_t ev[] = {4, 14, 4, 1, uint8_t(op), uint8_t(op >> 8), status};
        for (auto b : ev) assert(shim.filterRxByte(shim.rxFramer, b, true) == b);
    };
    auto checkScan = [&](bool random) {
        uint8_t legacy[7] = {1, 16, 0, 16, 0, 1, 0};
        uint8_t extended[8] = {3, 0, 1, 1, 16, 0, 16, 0};
        shim.sanitizeStandardCmd(0x200b, legacy, sizeof(legacy));
        shim.sanitizeStandardCmd(0x2041, extended, sizeof(extended));
        assert(legacy[5] == (random ? 1 : 0));
        assert(extended[0] == (random ? 3 : 2));
    };
    uint8_t addr[7] = {};
    shim.sanitizeStandardCmd(0x2035, addr, 7);
    complete(0x2035, 0);
    checkScan(false);
    shim.sanitizeStandardCmd(0x2005, addr, 6);
    complete(0x2005, 12);
    checkScan(false);
    complete(0x2005, 0);
    checkScan(true);
    complete(0x0c03, 0);
    checkScan(false);
    for (uint8_t type : {2, 5}) {
        for (size_t chunk : {1, 64, 511, 512, 2048, 4096}) {
            shim.reset();
            wire = {type, 1, 0, 0x20, 0x10};
            for (unsigned i = 0; i < 0x1020; ++i) wire.push_back(uint8_t(i));
            wire.insert(wire.end(), {1, 3, 12, 0});
            pos = limit = 0;
            std::vector<uint8_t> out;
            while (limit < wire.size()) {
                limit += chunk;
                if (limit > wire.size()) limit = wire.size();
                while (shim.pullFrame(take)) {
                    assert(shim.txReady);
                    out.insert(out.end(), shim.txBuf, shim.txBuf + shim.txHave);
                    shim.consumeForwarded();
                }
            }
            assert(out == wire && shim.txHave == 0 && shim.txStreamRemain == 0);
        }
    }

    // LE 2M PHY masking (default) vs opt-out (allowLe2mPhy = true).
    shim.reset();
    shim.allowLe2mPhy = false;
    {
        const uint8_t featEv[] = {
            0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00,
            0xff, 0xdf, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        };
        uint8_t got[sizeof(featEv)] = {};
        for (size_t i = 0; i < sizeof(featEv); ++i)
            got[i] = shim.filterRxByte(shim.rxFramer, featEv[i], true);
        assert(got[7] == 0xff);
        assert(got[8] == 0xde);
        assert(got[9] == 0x01);
        assert(shim.leFeatPatched);
    }
    {
        // Failed LE_Read_Local_Supported_Features must not be altered.
        const uint8_t errEv[] = {
            0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x0c,
            0xff, 0xdf, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        };
        for (size_t i = 0; i < sizeof(errEv); ++i)
            assert(shim.filterRxByte(shim.rxFramer, errEv[i], true) == errEv[i]);
    }
    {
        uint8_t defPhy[3] = {0x00, 0x03, 0x02};
        shim.sanitizeStandardCmd(0x2031, defPhy, sizeof(defPhy));
        assert(defPhy[1] == 0x01 && defPhy[2] == 0x01);

        uint8_t setPhy[7] = {0x02, 0x00, 0x00, 0x02, 0x03, 0x00, 0x00};
        shim.sanitizeStandardCmd(0x2032, setPhy, sizeof(setPhy));
        assert(setPhy[3] == 0x01 && setPhy[4] == 0x01);
    }
    {
        // Remote Features Complete (0x3e/0x04) and PHY Update Complete (0x3e/0x0c) pass through intact.
        const uint8_t remFeat[] = {
            0x04, 0x3e, 0x0c, 0x04, 0x00, 0x02, 0x00,
            0xeb, 0xd1, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        };
        for (auto b : remFeat) assert(shim.filterRxByte(shim.rxFramer, b, true) == b);

        const uint8_t phyUpd[] = {0x04, 0x3e, 0x06, 0x0c, 0x00, 0x02, 0x00, 0x01, 0x01};
        for (auto b : phyUpd) assert(shim.filterRxByte(shim.rxFramer, b, true) == b);
    }
    shim.reset();
    shim.allowLe2mPhy = true;
    {
        const uint8_t featEv[] = {
            0x04, 0x0e, 0x0c, 0x01, 0x03, 0x20, 0x00,
            0xff, 0xdf, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        };
        for (size_t i = 0; i < sizeof(featEv); ++i)
            assert(shim.filterRxByte(shim.rxFramer, featEv[i], true) == featEv[i]);
        assert(!shim.leFeatPatched);

        uint8_t setPhy[7] = {0x02, 0x00, 0x00, 0x02, 0x03, 0x00, 0x00};
        shim.sanitizeStandardCmd(0x2032, setPhy, sizeof(setPhy));
        assert(setPhy[3] == 0x02 && setPhy[4] == 0x03);
    }
    puts("BT shim PASS");
}
