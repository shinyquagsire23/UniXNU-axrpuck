#!/usr/bin/env python3
"""Host checks for built-in Apple Services arguments and the vmm-hide process matcher."""
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REQUIRED = ("adid", "fairplayd", "fairplaydeviceidentityd", "akd", "corebrightnessd", "apsd",
            "identityservicesd", "imagent", "AirPlayXPCHelper", "AirPlayUIAgent", "sharingd",
            "rapportd", "ControlCenter", "wifip2pd", "Weather", "WeatherWidget")
NOT_HIDDEN = ("WindowServer", "watchdogd", "launchd", "ControlCenterHelper", "Control",
              "AirPlay Receiver", "wifip2p", "WeatherApp", "WeatherIntents")


def require(condition: bool, message: str) -> None:
    if not condition:
        raise SystemExit(f"FAIL: {message}")


def c_strings(names) -> str:
    return ", ".join('"' + name + '"' for name in names)


def main() -> None:
    source = (ROOT / "package/AxrpuckAppleServicesArgs.c").read_text()
    declaration = source[source.index("char PE_builtin_boot_args[]"):source.index(";") + 1]
    joined = "".join(re.findall(r'"((?:[^"\\]|\\.)*)"', declaration))
    require(len(joined) < 512, f"built-in argument block is unexpectedly large: {len(joined)}")
    for argument in ("aks=1", "aks-sls=3", "aks-refkey=1", "aks-keybag=1", "aks-data-identity=1", "fp-identity=1"):
        require(argument in joined.split(), f"missing {argument}")
    value = re.search(r"(?:^| )vmm-hide=(\S*)", joined).group(1)
    names = value.split(",")
    require(len(value) < 256, f"vmm-hide is {len(value)} bytes")
    require(len(names) == len(set(names)), "duplicate vmm-hide names")
    require(all(0 < len(name) <= 32 for name in names), "empty or overlong process name")
    require(not set(REQUIRED) - set(names), f"missing processes: {sorted(set(REQUIRED) - set(names))}")

    patch = (ROOT / "patches/xnu-12377/niobe-builtin-boot-args.patch").read_text()
    require(patch.index("PE_parse_boot_argn_internal(PE_boot_args()") < patch.index("PE_parse_boot_argn_internal(PE_builtin_boot_args"),
            "command-line arguments must be checked before built-ins")
    require('__attribute__((weak)) char PE_builtin_boot_args[] = "";' in patch, "missing weak empty default")

    lines = (ROOT / "patches/xnu-12377/niobe-vmm-present-proc-filter.patch").read_text().splitlines()
    start = next(i for i, line in enumerate(lines) if line == "+native_vmm_present_hidden_in_list(const char *list, const char *pname)")
    require(lines[start - 1] == "+static bool", "matcher signature moved")
    end = next(i for i in range(start, len(lines)) if lines[i] == "+}")
    matcher = "\n".join(line[1:] for line in lines[start - 1:end + 1]) + "\n"

    with tempfile.TemporaryDirectory(prefix="axrpuck-apple-services-args-") as temporary:
        tmp = Path(temporary)
        src, binary = tmp / "args_test.c", tmp / "args_test"
        body = ["#include <assert.h>", "#include <stdbool.h>", "#include <stdio.h>", "#include <string.h>", declaration, matcher]
        body.append(r'''
static const char *const required[] = {REQUIRED};
static const char *const not_hidden[] = {NOT_HIDDEN};
int main(void) {
    const char *arg = strstr(PE_builtin_boot_args, "vmm-hide=");
    assert(arg != NULL);
    arg += strlen("vmm-hide=");
    size_t length = strcspn(arg, " ");
    assert(length > 0 && length < 256);
    char kept[256];
    memcpy(kept, arg, length);
    kept[length] = '\0';
    for (size_t i = 0; i < sizeof(required) / sizeof(required[0]); ++i) {
        assert(native_vmm_present_hidden_in_list(kept, required[i]));
    }
    for (size_t i = 0; i < sizeof(not_hidden) / sizeof(not_hidden[0]); ++i) {
        assert(!native_vmm_present_hidden_in_list(kept, not_hidden[i]));
    }
    assert(!native_vmm_present_hidden_in_list(kept, ""));
    assert(!native_vmm_present_hidden_in_list("0", "ControlCenter"));
    assert(!native_vmm_present_hidden_in_list("none", "ControlCenter"));
    assert(!native_vmm_present_hidden_in_list(NULL, "ControlCenter"));
    printf("vmm-hide: %zu of 255 bytes; built-ins: %zu bytes\n", length, sizeof(PE_builtin_boot_args) - 1);
    return 0;
}
'''.replace("{REQUIRED}", "{" + c_strings(REQUIRED) + "}").replace("{NOT_HIDDEN}", "{" + c_strings(NOT_HIDDEN) + "}"))
        src.write_text("\n".join(body))
        subprocess.run(["clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                        str(src), "-o", str(binary)], check=True, timeout=60)
        subprocess.run([str(binary)], check=True, timeout=15)
    print(f"PASS: {len(names)} vmm-hide names in {len(value)} of 255 bytes; command-line override order and matcher under ASan/UBSan")


if __name__ == "__main__":
    main()
