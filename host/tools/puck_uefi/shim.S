// Android XR Puck boot shim: the "kernel" ABL loads, in front of the Silicium FD and the stock Linux Image.
//
// ABL hand-off (measured by tools/puck_probe): EL1 under Gunyah, MMU/D-cache/I-cache off, DAIF masked, loaded at
// 0xA8000000, x0 = FDT. The shim records the hand-off in the RAM mailbox header (axrpuckPkg/Include/PuckMailbox.h),
// copies the FD to FD_BASE and enters it. PuckBootManagerLib later chainloads the Linux Image recorded here.
//
// Image layout written by pack.py:
//   0x000000  this shim (arm64 Image header: text_offset 0, flags 0xa) + the shim record at 0x40
//   0x001000  SILICIUM_UEFI.fd (FD_SIZE)
//   +2 MiB-aligned  the stock Linux arm64 Image (text_offset 0), run in place by the chainload
#define MAILBOX     0xC1500000
#define FD_BASE     0xA7100000
#define MBX_MAGIC   0x3158424D4B435550      // "PUCKMBX1"

  .text
  .globl _start
_start:
  b     entry                   // 0x00
  .long 0                       // 0x04
  .quad 0                       // 0x08 text_offset
  .quad 0                       // 0x10 image_size (pack.py: through the end of Linux .bss)
  .quad 0xa                     // 0x18 flags: LE, 4K pages, anywhere in RAM
  .quad 0, 0, 0                 // 0x20
  .ascii "ARM\x64"              // 0x38
  .long 0                       // 0x3c
  // shim record, filled in by pack.py
  .ascii "PUCKSHM1"             // 0x40
  .quad 0                       // 0x48 fd_offset
  .quad 0                       // 0x50 fd_size (multiple of 16)
  .quad 0                       // 0x58 linux_offset (2 MiB aligned, 0 = none)
  .quad 0                       // 0x60 linux_size (file size)
  .quad FD_BASE                 // 0x68 fd_base this shim copies to
  .quad 0                       // 0x70 spin_ms before the chainload (watchdog test; 0 = none)
  .quad 0                       // 0x78 test_flags (PUCK_TEST_*)
  .quad 0                       // 0x80 payload_offset (UniXNU FAT payload; 0 = none)
  .quad 0                       // 0x88 payload_size

entry:
  msr   daifset, #0xf
  mov   x19, x0                 // ABL's FDT
  adr   x20, _start             // where ABL put us
  mrs   x21, cntvct_el0
  mrs   x22, cntfrq_el0

  // Mailbox header: clear 0x100 bytes (the log restarts with this boot), then fill it in, magic last.
  ldr   x9, =MAILBOX
  mov   x10, x9
  mov   x11, #0x100
1:
  stp   xzr, xzr, [x10], #16
  subs  x11, x11, #16
  b.ne  1b

  str   x19, [x9, #0x08]        // AblX0
  str   x20, [x9, #0x10]        // ImageBase
  ldr   x12, [x20, #0x58]
  str   x12, [x9, #0x18]        // LinuxOffset
  ldr   x12, [x20, #0x60]
  str   x12, [x9, #0x20]        // LinuxSize
  str   x21, [x9, #0x28]        // ShimCntvct
  mov   x12, #1
  str   x12, [x9, #0x30]        // Stage = PUCK_STAGE_SHIM
  str   x22, [x9, #0x50]        // CntFrq
  ldr   x12, [x20, #0x70]
  str   x12, [x9, #0x58]        // SpinMs
  ldr   x12, [x20, #0x78]
  str   x12, [x9, #0x68]        // TestFlags
  ldr   x12, [x20, #0x80]
  str   x12, [x9, #0x70]        // PayloadOffset
  ldr   x12, [x20, #0x88]
  str   x12, [x9, #0x78]        // PayloadSize
  ldr   x12, =MBX_MAGIC
  str   x12, [x9]

  // Copy the FD to FD_BASE. Caches are off, so this goes straight to DRAM.
  ldr   x1, [x20, #0x48]
  add   x1, x20, x1
  ldr   x2, =FD_BASE
  ldr   x3, [x20, #0x50]
  cbz   x3, hang
2:
  ldp   x4, x5, [x1], #16
  stp   x4, x5, [x2], #16
  subs  x3, x3, #16
  b.ne  2b

  dsb   sy
  ic    iallu
  dsb   sy
  isb

  mov   x0, x19
  ldr   x9, =FD_BASE
  br    x9

hang:
  wfi
  b     hang

  .ltorg
