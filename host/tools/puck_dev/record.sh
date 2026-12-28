#!/bin/zsh
# record.sh: the check that GitHub's CI makes of UniXNU-axrpuck's porting record, with UniXNU's main as last fetched. record.sh [BASE]: changes since BASE (origin/main).
# Mind its exit status: with `| tail` behind it, a failure passes unseen (2026-12-27: pushed that way)
R=${0:A:h:h:h}/ports; W=$(mktemp -d)/main; git -C $R/UniXNU worktree add -q --detach $W origin/main || exit 1
python3 $W/scripts/porting-record.py check --device $R/UniXNU-axrpuck --base ${1:-origin/main} 2>&1 | tail -8 | cut -c1-300; r=$pipestatus[1]
git -C $R/UniXNU worktree remove --force $W; exit $r
