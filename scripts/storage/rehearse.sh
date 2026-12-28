# SPDX-License-Identifier: BSD-2-Clause-Patent
# rehearse.sh ROUNDS, on the puck as root: shrink.c on throwaway filesystems with data in the part that goes away, then what Android does at a start: its check, then a
# normal mount. Needs /data/local/tmp/shrink. Touches only its own folder.
W=/data/local/tmp/shrink_test; O=noatime,discard,reserve_root=32768,fsync_mode=nobarrier,inlinecrypt,mode=adaptive
clean() { umount $W/m 2>/dev/null; for l in $(losetup -a | grep "$W/" | cut -d: -f1); do losetup -d $l; done; rm -rf $W; }
i=0; while [ $i -lt $1 ]; do i=$((i+1)); clean 2>/dev/null; mkdir -p $W/m; cd $W; echo "round $i"
  truncate -s 6442766336 fs.img; chcon u:object_r:vold_data_file:s0 fs.img; make_f2fs -f -O encrypt,extra_attr,project_quota,quota,verity,casefold -C utf8 fs.img >/dev/null 2>&1
  L=$(losetup -f); losetup $L fs.img; mount -t f2fs -o $O $L m || exit 1; B=$((6442766336/4096)); [ $B -gt 0 ] || B=1572941
  n=0; while [ $n -lt 150 ]; do dd if=/dev/urandom of=m/f$n bs=1048576 count=$((1+(n+i)%5)) 2>/dev/null; n=$((n+1)); done; n=0; while [ $n -lt 150 ]; do rm m/f$n; n=$((n+3)); done; mkdir m/d; n=0; while [ $n -lt 500 ]; do echo $n > m/d/s$n; n=$((n+1)); done; sync
  A=$(df -k m | tail -1 | awk '{print $4}'); dd if=/dev/zero of=m/filler bs=1048576 count=$((A/1024-500)) 2>/dev/null; dd if=/dev/urandom of=m/tail bs=1048576 count=$((150+i*10)) 2>/dev/null; sync; rm m/filler; sync
  (cd m; find . -type f | sort | xargs sha256sum) > sums
  /data/local/tmp/shrink $W/m $L $((B-1)) 393216 write 2>&1 | sed 's/^/  wrong size given: /'
  /data/local/tmp/shrink $W/m $L $B 393216 | sed 's/^/  /'; /data/local/tmp/shrink $W/m $L $B 393216 write | sed 's/^/  /'
  cd /; umount $W/m; losetup -d $L 2>/dev/null; cd $W
  fsck.f2fs -a -c 10000 --debug-cache fs.img > one 2>&1; echo "  the check at the start: $(grep -c ASSERT one) complaints"
  fsck.f2fs -f --dry-run fs.img > two 2>&1; echo "  a second one: exit $?, $(grep -cE 'ASSERT|\[Fail' two) complaints"
  L=$(losetup -f); losetup $L fs.img; if mount -t f2fs -o $O $L m; then echo "  mounts, files $(wc -l < sums), wrong $(cd m; sha256sum -c ../sums 2>&1 | grep -vc ': OK')"; else echo "  DOES NOT MOUNT"; fi
  cd /; clean 2>/dev/null; done
