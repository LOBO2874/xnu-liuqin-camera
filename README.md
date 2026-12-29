# XNU-liuqin-camera

Xiaomi Pad 6 Pro (`liuqin`, Qualcomm SM8475 / Snapdragon 8+ Gen 1) native camera, VCM autofocus, and PM8350C flash/torch driver for **XNU (macOS / iPadOS / Darwin)**, ported based on **HakiOS**.

小米平板 6 Pro（`liuqin`，骁龙 8+ Gen 1 / SM8475）在 **XNU（macOS / iPadOS / Darwin 通用）** 下的原生前后双摄、硬件自动对焦（VCM）与闪光灯/手电筒驱动（基于 **HakiOS** 移植）。

---

## Hardware Support / 硬件支持

| Component / 组件 | Hardware / 硬件 | Status / 状态 |
| :--- | :--- | :--- |
| Rear Camera / 后置主摄 | Samsung S5KJN1 (`4080×3060` RAW10) | Preview, Photo, Video, AE/AWB, Zoom |
| Front Camera / 前置自拍 | Sony IMX596 (`2592×1952` RAW10, 30 fps) | Preview (selfie mirror), Photo & Video (non-mirrored) |
| Autofocus / 自动对焦 | Giantec GT9764 VCM (`I2C 0x18`, `ldoc7` 3.1V) | Hardware contrast-AF + tap-to-focus, serialized with AE I2C |
| Flash & Torch / 闪光灯与手电筒 | PM8350C Flash LED (`0x2ee`, temp alarm `0x20a`) | Photo flash (AE-settled), Video torch, Control Center 4-level torch |
| SMMU & DMA / 内存映射 | SM8475 APPS SMMU CB7 + IFE/WM0 + CSIPHY/CSID | Clean Stage-3 DMA, CB7 retire/restore, WM0 double-SOF recovery |

---

## Repository Structure / 目录结构

- `kernel/bsd/dev/board/`
  - `camera.c` — `/dev/hakios-camera` character device and ring buffer (`cam=1..5`)
  - `camera_sm8475.h` — SM8475 CCI/I2C, S5KJN1 + IMX596 sensor tables, GT9764 VCM (`cape_vaf` / `cape_af_write`)
  - `camera_cape_rx.h` — CSIPHY/CSID bring-up and SMMU CB7 attach/retire/restore
  - `camera_cape_dma.h` — IFE/WM0 RAW10 DMA loop, serialized AF/AE I2C, `cape_af_last` preservation
  - `camera_mode1.h` — Sensor probe & register diagnostics
  - `torch.c` — PM8350C `/dev/hakios-torch` flash LED & thermal guard (`torch=3`)
- `userspace/camera/`
  - `camera_device.c` — `CMCapture` / `BWFigCaptureDeviceVendor` virtual device & stream bridge (`libhakios-capture.dylib`)
  - `camera_isp.c` — Software RAW10 demosaic, AE, AWB, contrast-AF search, YUV420 output
  - `inject_capture.c` — `cameracaptured` hooks (`FigFlashlightLocal`, `BWPreviewStitcherNode`, `BWPixelTransferNode`, effect gating)
  - `inject_camera_app.c` — `Camera.app` UI hooks (unsupported mode/FPS gating) (`libhakios-camapp.dylib`)
  - `inject_flashmg.c` — `MobileGestalt` `camera-flash` helper (`libhakios-flashmg.dylib`)
  - `cam5_trace.h` — Lightweight serial tracing helper
- `tools/`
  - `camera_adt.py` — Injects `/arm-io/isp/camera-rear` and `/product/camera/flash` into an Apple Device Tree (`.adt`)
  - `check_stream.py` — Serial log verifier for `cam=4` (60-frame dual DMA) and `cam=5` (live preview/reopen)

---

## Usage / 使用说明

### 1. Kernel & Userspace Integration
1. Drop `kernel/bsd/dev/board/*` into your HakiOS XNU `bsd/dev/board/` tree and rebuild the kernel.
2. Build `libhakios-capture.dylib`, `libhakios-camapp.dylib`, and `libhakios-flashmg.dylib` from `userspace/camera/` and install them under `/hakios/lib/`.
3. Add to `/hakios/etc/inject.conf`:
   ```text
   /hakios/lib/libhakios-capture.dylib cameracaptured
   /hakios/lib/libhakios-camapp.dylib Camera
   /hakios/lib/libhakios-flashmg.dylib SpringBoard Camera cameracaptured
   ```

### 2. Device Tree (ADT)
Inject the required camera & flash properties into your `.adt`:
```bash
python3 tools/camera_adt.py input.adt --output camera.adt
```

### 3. Boot Arguments
Append the following to your `boot-args` (and include `Camera,cameracaptured` in `metal_procs`):
```text
cam=5 cam_after=45 torch=3 metal_procs=com.apple.WebKit.GPU,Camera,cameracaptured
```

---

### Movie recording / 视频录像

Camera.app uses real-time H.264 Baseline for movie recording. The capture
library caps movie settings at 640×480, requests a keyframe every frame
and disables frame reordering. This keeps the software encoder from
holding the scaler buffers until recording times out. Intra-only encoding
can increase file size. The RAW10 sensor modes are unchanged.

在小米平板 6 Pro 的 iPadOS 27 上，后摄录制约 7 秒和 15 秒后均可保存，
并在「照片」中回放画面和声音。此设置只影响新录像。较高分辨率、长时间录像
和前摄长录像尚未验证。高负载下偶发双 SOF，可能短暂停顿。

For a smoke test, record speech for at least 10 seconds, stop recording,
then open the new clip in Photos. Check motion and audio through the end.

## Disclaimer / 免责声明

This repository contains **only** clean-room / open-source driver code and tooling. No Apple or Qualcomm proprietary firmware, binaries, or device trees are included.
