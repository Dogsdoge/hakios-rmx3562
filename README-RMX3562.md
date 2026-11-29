# hakios-rmx3562 — iOS 16.5 on the realme GT Neo3 (RMX3562 / MT6895)

XNU `xnu-8796.121.2` (Darwin 22.5) with HakiOS drivers, for the RMX3562.
Boots from the DSU system image on `/data` (record in expdb, loader in `boot_a`);
no Android partition is repartitioned.

## Where this comes from

- Base: [`Swaggyxren/hackios-lh8n` @ `mtk`](https://github.com/Swaggyxren/hackios-lh8n)
  (Tecno Pova 5 Pro / MT6833). Its `Makefile` blob is
  `686124df73c92922e659cd9bb3a59c8ce20fdb07` — the exact preimage of the patch in
  [`lizi600jin/hakios-xaga`](https://github.com/lizi600jin/hakios-xaga).
  That is the "hakios-mtk" base lizi builds against; it is public after all.
- Overlay: lizi's `tree/` (MT6895 SoC layer, xaga device, XNU files) and
  `patches/0001-upstream-changes.patch`, applied to that base.
- RMX3562 adjustments on top:
  - `mtk/mt6895/configs/mt6895.config`: `MTK6895_*` → `MT6895_*` symbol typos fixed.
  - `configs/symbols.tsv`, `configs/boot-args.lst`, `docs/boot-args.md` regenerated
    with `tools/boot-args.py` (the shipped table was stale; `make xaga_defconfig` refused it).
  - `devices/manifest.conf`: `soc mt6895` + `device xaga` registered.

## Status (2026-11-29)

- DSU: `/data/ios.img` 2,476,732,416 B, 443 extents, record v2 at expdb+6 MiB; `check` PASS.
- Real hardware: the system volume mounts, `launchd` / `backboardd` / `lsd` run.
- **Only wall: display.** The panel is a Tianma ILI7838A 1080×2412 DSI **command-mode**
  panel (`oplus21641,tianma,ili7838a,cmd`, Android driver in
  `realme-kernel-opensource/realme_GTneo3-AndroidS-kernel-source`). LK leaves the
  photo of the realme logo in the panel's GRAM; the display engine is not pushing new
  frames, and the kernel's first composite ends in an SError panic in
  `IOMobileFramebuffer::drawRows` (memmove return point).
- The XNU display driver does not program DSI/OVL/DSC at all: it inherits LK's state and
  only re-points the live OVL plane at the kernel framebuffer. That works on xaga
  (video-mode panel) but not on a command-mode panel that must be fed frame by frame.

## Next: command-mode display

The Android driver says normal operation is `CMD_MODE` (`dsi->mode_flags` has no
`MIPI_DSI_MODE_VIDEO`), DSC single-port, 1080×2412, 4 lanes, 480 MHz PLL.
The main DDP path is `OVL1_2L → OVL0 → RDMA0 → … → DSI0`; the mutex SOF source is
software in command mode, and the vendor driver submits a frame through the GCE
trigger loop. The work here is to

1. find/replace the live logo layer (OVL0 layer 1 @ `0xfebc7000`) so the kernel
   framebuffer (`0xfe1af000`) is the picture, and
2. submit one frame per present (mutex `SOF` write, or an equivalent DSI kick), with
   the register state read back and logged.

## Build

Push to `rmxtest`/`main`, or run the `build-kernel` workflow. It installs clang/lld and
Theos' Linux cctools + iPhoneOS 16.5 SDK (cached), fetches the Apple XNU tag, builds
`xnu-deps`, then `make xaga_defconfig && make kernel DEVICE=xaga`, and uploads
`hakios-kernel`.

Local (x86-64 Linux) is the same: `xnu/apply.sh`, `xnu-deps/setup.sh`,
`make xaga_defconfig`, `make kernel DEVICE=xaga`.

## Red lines

- No writes to `userdata`, GPT, `tee_a`, `lk_a` or `preloader` from any script here.
  The only partition ever touched is `boot_a`, and only by the user, after a backup.
- The DSU record lives at expdb+6 MiB; do not move it back to `/metadata` (ext4 owns it).
- `/data/ios.img` and `/data/dsu-backup.raw` stay until the display work is done.
