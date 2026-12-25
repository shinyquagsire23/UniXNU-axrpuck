#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Compares niobe-emulate-fjcvtzs.patch with the real instruction, value and Z flag. Needs a Mac with Apple silicon."""
import pathlib, re, subprocess, sys, tempfile

PATCH = pathlib.Path(__file__).resolve().parent.parent / 'patches/xnu-12377/niobe-emulate-fjcvtzs.patch'
MAIN = r'''
static unsigned long long checks;
static void one(uint64_t bits) {
    double d; uint64_t flags; uint32_t real; bool exact;
    __builtin_memcpy(&d, &bits, 8);
    __asm__("fjcvtzs %w0, %d2\n mrs %1, nzcv" : "=r"(real), "=r"(flags) : "w"(d) : "cc");
    const uint32_t mine = niobe_js_int32(bits, &exact);
    if (mine != real || (exact ? 0x40000000u : 0) != flags) {
        printf("%016llx: %08x %d, instruction %08x flags %llx\n", (unsigned long long)bits, mine, exact, real, (unsigned long long)flags);
        exit(1);
    }
    ++checks;
}
int main(void) {
    uint64_t r = 88172645463325252ull;
    for (int e = 0; e < 2048; ++e) for (int s = 0; s < 2; ++s) for (int k = 0; k <= 53; ++k) {   /* each exponent with runs of ones */
        const uint64_t head = (uint64_t)s << 63 | (uint64_t)e << 52, ones = k ? ((1ull << (k - 1)) - 1) : 0;
        one(head | ones); one(head | (((1ull << 52) - 1) & ~ones)); one(head | (k && k < 53 ? 1ull << (k - 1) : 0));
    }
    for (long long i = -70000; i <= 70000; ++i) for (int b = 0; b < 4; ++b) {   /* integers and halves around 0, 2^31, 2^32, -2^31 */
        static const double base[] = {0, 2147483648.0, 4294967296.0, -2147483648.0};
        const double v[] = {base[b] + (double)i, base[b] + (double)i + 0.5};
        for (int h = 0; h < 2; ++h) {uint64_t u; __builtin_memcpy(&u, &v[h], 8); one(u);}
    }
    for (int i = 0; i < 40000000; ++i) {
        r ^= r << 13; r ^= r >> 7; r ^= r << 17;
        one(i & 1 ? r : (r & ~(0x7ffull << 52)) | (uint64_t)(1010 + (r >> 52) % 100) << 52);   /* any bits; exponents that matter */
    }
    printf("PASS fjcvtzs: %llu values, result and flags as the instruction's\n", checks);
}
'''
text = ''.join(line[1:] + '\n' for line in PATCH.read_text().split('\n') if line.startswith('+') and not line.startswith('+++'))
body = re.search(r'/\* niobe-fjcvtzs-begin.*?/\* niobe-fjcvtzs-end \*/', text, re.S)
if not body:
    sys.exit('the patch has no marked part')
with tempfile.TemporaryDirectory() as directory:
    source, binary = pathlib.Path(directory) / 'fj.c', pathlib.Path(directory) / 'fj'
    source.write_text('#include <stdbool.h>\n#include <stdint.h>\n#include <stdio.h>\n#include <stdlib.h>\n' + body[0] + MAIN)
    subprocess.run(['cc', '-O2', '-Wall', '-Wextra', '-Werror', '-arch', 'arm64', '-march=armv8.3-a', str(source), '-o', str(binary)], check=True)
    sys.exit(subprocess.run([str(binary)]).returncode)
