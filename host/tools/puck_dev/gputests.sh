#!/bin/zsh
# gputests.sh [test_a830smmu ...]: the GPU driver's tests on the Mac (default: all, four at a time), against the versions of the IOMMU and
# command libraries that the kernel is built with (.cache/community), not those in ports/UniXNU/kits.
R=${0:A:h:h:h}; V=$(mktemp -d); mkdir $V/kits; ln -s $R/ports/UniXNU/drivers $V/drivers
for k in ArmSmmu4K AdrenoPM4; do ln -s $R/.cache/community/$k $V/kits/$k; done
# Known since 2026-12-26, not results about the driver: regs (Adreno 831 names missing in the Mesa list), trace and start (stubs missing), votes (a
# path to UniXNU beside the driver).
known=(test_a830regs test_a830trace test_a830votes test_start)
cd $R/ports/UniXNU-niobe-common/drivers/Adreno830 || exit 1
t=($@); [ $# -gt 0 ] || t=($(ls tests/test_*.c tests/test_*.cpp | sed 's#.*/##; s#\.[a-z]*$##' | sort -u))
one() {
  python3 tests/run-host-tests.py $1 --unixnu $V --out $V/o-$1 > $V/$1.txt 2>&1; r=$?
  if grep -q '^0 passed, 0 failed, 0 expected failures, 0 skipped' $V/$1.txt; then echo "UNKNOWN $1"
  elif [ $r = 0 ]; then echo "ok $1"; elif (( $known[(Ie)$1] )); then echo "known $1"; else echo "FAILED $1: $V/$1.txt"; fi
}
for w in 1 2 3 4; do (for ((i = w; i <= $#t; i += 4)); do one $t[i]; done) > $V/part$w & done; wait
cat $V/part? | grep '^FAILED\|^UNKNOWN' | sort; n=$(cat $V/part? | grep -c '^ok'); k=$(cat $V/part? | grep -c '^known')
echo "$n of $#t ok, $k known failures"; [ $((n + k)) = $#t ]
