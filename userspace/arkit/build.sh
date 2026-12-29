#!/bin/sh
# Test the hand conversion, the head at any moment and the answers, then build out/tools/arkitd (the stand-in; the add-on puts it over /usr/libexec) and out/cdhashes.txt.
set -eu
cd "$(dirname "$0")"
rm -rf out/tools; mkdir -p out/tools
clang -std=gnu11 -O1 -fsanitize=address,undefined -Wall -Wextra -Werror tests/arhand_test.c -o out/arhand_test
out/arhand_test
clang -std=gnu2x -O1 -fsanitize=address,undefined -Wall -Wextra -Werror tests/headspace_test.c -o out/headspace_test
out/headspace_test
clang -fobjc-arc -g -Wall -Wextra -Werror -Wno-unused-parameter tests/answer_test.m -framework Foundation -o out/answer_test
out/answer_test
xcrun --sdk xros clang -target arm64-apple-xros27.0 -std=gnu11 -O2 -fobjc-arc -Wall -Wextra -Werror arkitd.m -framework Foundation -o out/tools/arkitd
codesign --force --sign - --pagesize 4096 --identifier com.unixnu.puck.arkitd --entitlements arkitd.entitlements out/tools/arkitd
codesign --verify --strict out/tools/arkitd
codesign -dvvv out/tools/arkitd 2>&1 | sed -n 's/^CDHash=//p' > out/cdhashes.txt
echo "built arkitd cdhash $(cat out/cdhashes.txt)"
