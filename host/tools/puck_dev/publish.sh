#!/bin/zsh
# publish.sh: copies the Mac's side of the work (this repository is private) into UniXNU-axrpuck's host/, for others who build an image.
# Only what is committed here, only the folders below; look at the change there before you commit it. Its README.md is written by hand and stays.
cd ${0:A:h:h:h} || exit 1; H=$PWD/ports/UniXNU-axrpuck/host
W=(puck.sh tools/puck_dev tools/puck_uefi tools/puck_nativemetal tools/puck_usbdisk tools/puck_capture tools/puck_port_reset tools/puck_flash tools/puck_clock)
[ -f $H/README.md ] || { echo "no $H/README.md"; exit 1; }
rm -rf $H/tools $H/puck.sh
git archive HEAD -- $W ':!tools/puck_port_reset/puck_port_reset' | tar -x -C $H || exit 1     # without the built program
n=$(git diff --name-only HEAD -- $W | tr '\n' ' '); [ -z "$n" ] || echo "not committed here, so not in the copy: $n"
SN=$(cat .puck-serial 2>/dev/null); grep -rnIE "/Users/|/home/[a-z]|([0-9a-f]{2}:){5}[0-9a-f]{2}${SN:+|$SN}" --exclude=publish.sh $H && { echo "private paths, addresses or the serial number: do not commit"; exit 1; }
echo "$(find $H -type f | wc -l | tr -d ' ') files in $H"
