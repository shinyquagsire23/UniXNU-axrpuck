# puck_dev

Scripts for working on the puck; `GETTING_STARTED.md` in the workspace explains when to use which. Their output goes to `tmp/dev/`.

| Script | Does |
|---|---|
| `kernel.sh`, `checkkernel.py` | build the kernel with all drivers; check its start-up code and the room left |
| `image.sh`, `package.sh` | pack an image into `tmp/NAME.img`; the default image stays (`package.sh` is its inner part) |
| `try.sh` | boot an image and wait for visionOS, unless somebody wears the glasses |
| `worn.py` | does somebody wear the glasses? |
| `nav.sh`, `blur.py` | pointer, clicks and a picture; hide names in that picture |
| `kplaces.py`, `stacks.py` | names for the kernel's profile lines, and for a program's stacks |
| `gputests.sh`, `record.sh` | the GPU driver's tests; CI's check of the porting record |
| `github-cache/` | lets the kernel build use local copies of GitHub's raw files (`tmp/github-cache`) |
