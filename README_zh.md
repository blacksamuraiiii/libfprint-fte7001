# FocalTech FTE7001 / FT9338 Linux 驱动（libfprint 下游树）

> 本文件是 [README.md](README.md) 的中文对照，只覆盖**下游部分**（改动清单、版本记录、构建与测试步骤）。
> 上游 libfprint 的原始 README（许可、历史、徽章）在英文文件里位于 `---` 分隔线以下，这里不重复。

## 这棵树是什么

基于官方 libfprint `v1.94.10` 的下游树，为 FocalTech **FT9338** 指纹传感器
（ACPI `_HID`：**FTE7001**，见于 One Mix 3 等 Cherry Trail / Braswell 平板）添加支持。

上游 libfprint 基线**未改动**，`meson.build` 仍报 `1.94.10`：本仓库自己的版本号只体现在
`README.md` / 本文件与 git tag 上（当前 **v2.2**）。

## 相对上游的改动（尽量小、可审）

- `libfprint/drivers/fte7001.c` / `fte7001.h` — FpDevice 驱动：冷启动固件上传（易失 RAM 固件）、
  纯 5B 轮询 + 挂起软唤醒看门狗 + 双帧手指确认。
- `libfprint/drivers/fte7001-matcher.c` / `.h` — 自研关键点匹配器（DoG + 描述子 + RANSAC，
  纯 C99，不依赖 GLib）。传感器 88×88、每帧约 1 个 NBIS 细节点，故 FpImageDevice + NBIS
  路线不可用，驱动自行实现录入/比对。匹配器只读每帧第 7–87 行（前 616 B 是 SPI 回显带，
  不是图像，即 88×81），阈值 `FT9338_MATCH_THRESHOLD` = 5.0：32 张真指探针离线过 22/32
  （模拟质量闸门后 30/32），7 张异指最高 4.24、无一通过。
- `libfprint/drivers/ft9338-firmware.inc` — 厂商固件 blob（许可说明见文件头）。
- SPI 核心补充（从 fte3600 下游 fork 回移）：`fpi_spi_transfer_set_full_duplex()`（单 CS 全双工）、
  `fpi_spi_transfer_set_sensitive()`（把生物特征从调试日志里脱敏）、`fpi_print_get_type()`。
- 设备核心：允许对已挂起的设备执行 `fp_device_close()`。挂起时已取消所有在跑动作，旧逻辑仍拒绝关闭，
  会让设备永久卡在打开态（现象：一次验证被挂起打断后，锁屏指纹静默失效，直到重启 fprintd）；
  恢复逻辑改为幂等。
- meson 注册 `fte7001` SPI 驱动（需要 libgpiod ≥ 2.0，用于复位 GPIO）。
- `tests/fte7001/` — 独立匹配器回归测试（只有合成夹具，不含任何真实指纹数据）。

本树取代早期的 `fte7001-linux-driver` 仓库（至其 v2.0，基于第三方 fork）；版本线在这里延续
（从 v2.1 起），同时直接跟进官方 libfprint 版本。

## 版本与变更记录

下游版本号只指本仓库。libfprint 基线保持官方 `v1.94.10` 不动，`meson.build` 也照旧报
`1.94.10` —— 版本号只写在本文件和 git tag 里。

### v2.2 — 2026-10-15

匹配精度（裁行 + 阈值重标）加一处崩溃修复。

- `fte7001-matcher.{c,h}`：**输入裁到第 7–87 行**（88×81）。每帧开头 616 B 是 SPI 回显、
  不是图像，旧版却把它当第 0–6 行读。新增 `FT9338_IMG_STRIDE` / `FT9338_IMG_CROP_ROWS` /
  `FT9338_IMG_W` / `FT9338_IMG_H`；模糊、质量检查、关键点检测、方向估计、描述子全部改按
  裁行几何运行。帧缓冲与线上格式仍是 7744 B，**已录入的模板继续有效**。
- **匹配阈值 7.0 → 5.0**（`FT9338_MATCH_THRESHOLD`，按裁行几何重标）：32 张真指探针离线
  过 22/32、模拟质量闸门后 30/32；7 张异指最高 4.24、无一通过。边际只有 0.76，是传感器
  精度所限，属有意为之。
- `fte7001.c`：**修掉录入重试路径的 double free**。框架会接管交给
  `fpi_device_enroll_progress()` / `fpi_device_enroll_complete()` 的 `GError`
  （`fpi-device.c` 末尾就调 `g_clear_error()`），旧写法交出去又自己释放一次 ——
  录入时连续三次质量闸门拒绝后，fprintd 会在 `g_error_free` 里 SIGABRT。现在只交
  `g_error_copy()`，自己只释放本地引用。
- 诊断：`FTE7001_PROBE_DUMP` 环境变量下可选把原始探针图落盘；verify 线程打印逐帧特征数；
  关键点输出缓冲改为按 bucket 阶段的实际尺寸分配。
- 实机（重新录入模板后）：**8/8 验证通过**（分数 5.3–62.2），单帧判分 0.13–0.32 s。
  此前的低通过率已定位为旧模板（帧重复、死帧）所致，不是驱动问题。

### v2.1 — 2026-10-08

本树在官方 `v1.94.10` 基线之上的首个发布：FT9338 驱动、自研匹配器、SPI 核心补充
（`fpi_spi_transfer_set_full_duplex()`、`..._set_sensitive()`、`fpi_print_get_type()`）、
设备核心挂起/关闭修复、meson 注册与 `tests/fte7001/`。

## 构建

```bash
meson setup build -Ddrivers=fte7001 -Dudev_rules=disabled \
    -Dintrospection=false -Ddoc=false --prefix=/usr
ninja -C build
```

依赖：libgpiod ≥ 2.0 以及 libfprint 的常规依赖。把构建出的 `libfprint-2.so` 配发行版自带的
fprintd（1.94.x）使用 —— fprintd 本身**不需要**打补丁。

7.5 KB 的图像传输需要放大 spidev 缓冲（例如 `/etc/modprobe.d/spidev.conf` 里写
`spidev bufsiz=65536`）。

## 匹配器测试

```bash
gcc -O2 -Wall -I libfprint/drivers -o /tmp/matcher-test \
    tests/fte7001/matcher-test.c libfprint/drivers/fte7001-matcher.c -lm
/tmp/matcher-test
```

---

上游 libfprint 的许可说明与项目历史见 `README.md` 与 `COPYING`。
