#!/usr/bin/env python3
"""Host ASan/UBSan checks for the puck's FairPlay-only identity gates and digest encoding."""
import hashlib
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "package"
ALPHABET = "0123456789ABCDEFGHJKLMNPQRSTUVWXYZ"

TEST = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "AxrpuckFairPlayIdentity.h"

static const char kBundle[] = "com.apple.driver.FairPlayIOKit";

int main(void) {
    assert(axrpuck_fp_key_wanted("serial-number"));
    assert(axrpuck_fp_key_wanted("mlb-serial-number"));
    assert(axrpuck_fp_key_wanted("unique-device-id"));
    assert(!axrpuck_fp_key_wanted("product-id"));
    assert(!axrpuck_fp_key_wanted("board-id"));
    assert(!axrpuck_fp_key_wanted("serial-number "));
    assert(!axrpuck_fp_key_wanted(""));
    assert(!axrpuck_fp_key_wanted(NULL));

    char name[64];
    memset(name, 0, sizeof name);
    memcpy(name, kBundle, sizeof kBundle);
    assert(axrpuck_fp_answer_for("serial-number", 1, name, sizeof name) == AXRPUCK_FP_SERIAL);
    assert(axrpuck_fp_answer_for("serial-number", 0, name, sizeof name) == AXRPUCK_FP_NONE);
    assert(axrpuck_fp_answer_for("mlb-serial-number", 1, name, sizeof name) == AXRPUCK_FP_MLB);
    assert(axrpuck_fp_answer_for("mlb-serial-number", 0, name, sizeof name) == AXRPUCK_FP_NONE);
    assert(axrpuck_fp_answer_for("unique-device-id", 0, name, sizeof name) == AXRPUCK_FP_DEVICE_ID);
    assert(axrpuck_fp_answer_for("unique-device-id", 1, name, sizeof name) == AXRPUCK_FP_DEVICE_ID);
    assert(axrpuck_fp_answer_for("product-id", 1, name, sizeof name) == AXRPUCK_FP_NONE);
    assert(axrpuck_fp_answer_for("serial-number", 1, NULL, 64) == AXRPUCK_FP_NONE);
    assert(axrpuck_fp_answer_for(NULL, 1, name, sizeof name) == AXRPUCK_FP_NONE);

    const char *others[] = {"com.apple.driver.FairPlayIOKitX", "com.apple.driver.FairPlayIOKi",
                            "com.apple.kernel", "com.apple.driver.AppleARMPlatform", ""};
    for (unsigned i = 0; i < sizeof others / sizeof others[0]; ++i) {
        memset(name, 0, sizeof name);
        strcpy(name, others[i]);
        assert(axrpuck_fp_answer_for("serial-number", 1, name, sizeof name) == AXRPUCK_FP_NONE);
        assert(axrpuck_fp_answer_for("unique-device-id", 0, name, sizeof name) == AXRPUCK_FP_NONE);
    }
    char full[64];
    memset(full, 'a', sizeof full);
    assert(axrpuck_fp_answer_for("serial-number", 1, full, sizeof full) == AXRPUCK_FP_NONE);
    memset(full, 'x', sizeof full);
    memcpy(full, kBundle, sizeof kBundle - 1);
    assert(axrpuck_fp_answer_for("serial-number", 1, full, sizeof full) == AXRPUCK_FP_NONE);
    assert(axrpuck_fp_answer_for("serial-number", 1, full, sizeof kBundle - 1) == AXRPUCK_FP_NONE);

    uint8_t digest[32];
    for (unsigned i = 0; i < 32; ++i) digest[i] = (uint8_t)(i * 37u + 11u);
    uint8_t serial[AXRPUCK_FP_SERIAL_BYTES], mlb[AXRPUCK_FP_MLB_BYTES], id[AXRPUCK_FP_DEVICE_ID_BYTES];
    memset(serial, 0xee, sizeof serial);
    memset(mlb, 0xee, sizeof mlb);
    memset(id, 0xee, sizeof id);
    axrpuck_fp_serial_from_digest(digest, serial);
    axrpuck_fp_mlb_from_digest(digest, mlb);
    axrpuck_fp_device_id_from_digest(digest, id);
    for (unsigned i = 0; i < sizeof serial; ++i) printf("%02x", serial[i]);
    printf(" ");
    for (unsigned i = 0; i < sizeof id; ++i) printf("%02x", id[i]);
    printf(" ");
    for (unsigned i = 0; i < sizeof mlb; ++i) printf("%02x", mlb[i]);
    printf("\n");
    return 0;
}
'''


def require(condition: bool, message: str) -> None:
    if not condition:
        raise SystemExit(f"FAIL: {message}")


def main() -> None:
    source = (PACKAGE / "AxrpuckFairPlayIdentity.cpp").read_text()
    for marker in ('"fp-identity"', "OSKextGetLoadedKextSummaryForAddress(caller, &summary)",
                   "OSDynamicCast(IOPlatformExpertDevice, entry)", "SecureDTLookupEntry(",
                   '"unique-chip-id"', "OSCompareAndSwapPtr(", "SHA256_Final("):
        require(marker in source, f"AxrpuckFairPlayIdentity.cpp lacks {marker!r}")
    require("platform-serial" not in source, "public platform serial publication must stay disabled")
    require("sheng_fp_publish_platform_properties" not in source, "sheng publication must not be copied")

    build = (ROOT / "scripts/build-axrpuck-gpu.py").read_text()
    require("AxrpuckFairPlayIdentity.cpp" in build, "identity source is not compiled")
    board = (ROOT / "board.toml").read_text()
    require('"com.apple.driver.FairPlayIOKit"' in board, "FairPlayIOKit is not a prelink root")
    require('product-id = "67fecda6c216272cccefab6ac0ca56d2df04a7a1"' in board,
            "the existing N301 product-id changed")
    series = (ROOT / "patches/xnu-12377/series").read_text()
    require("niobe-fairplay-property-fallback.patch" in series, "property fallback patch is not ordered")
    require("niobe-vmm-present-proc-filter.patch" in series, "vmm-hide patch is not ordered")

    with tempfile.TemporaryDirectory(prefix="axrpuck-fp-identity-") as temporary:
        tmp = Path(temporary)
        src, binary = tmp / "identity_test.c", tmp / "identity_test"
        src.write_text(TEST)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-fno-sanitize-recover=all", f"-I{PACKAGE}", str(src), "-o", str(binary)], check=True)
        out = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout.split()

    digest = bytes((i * 37 + 11) & 0xFF for i in range(32))
    serial = bytes(ALPHABET[b % len(ALPHABET)].encode()[0] for b in digest[:10]) + bytes(22)
    mlb = bytes(ALPHABET[b % len(ALPHABET)].encode()[0] for b in digest[:17]) + bytes(15)
    require(out[0] == serial.hex(), "serial digest encoding mismatch")
    require(out[1] == digest[:16].hex(), "device ID digest encoding mismatch")
    require(out[2] == mlb.hex(), "MLB digest encoding mismatch")
    sample = hashlib.sha256(b"UniXNU FairPlay serial-number" + (0x1122334455667788).to_bytes(8, "little")).digest()
    require(len(sample) == 32, "SHA-256 length")
    print("PASS: FairPlay-only caller/root gates, bounded bundle names, digest encoding under ASan/UBSan, N301 product-id preserved")


if __name__ == "__main__":
    main()
