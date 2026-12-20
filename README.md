# FocalTech FTE7001 / FT9338 Linux Driver (downstream libfprint)

> **Downstream tree** based on official libfprint master `e7d5dff0`
> (2026-12-03, 14 commits after tag `v1.94.100`), adding support for the
> FocalTech **FT9338** fingerprint sensor
> (ACPI `_HID`: **FTE7001**, found in the One Mix 3 and similar
> Cherry Trail / Braswell tablets).
>
> The delta against upstream is intentionally small and reviewable:
>
> - `libfprint/drivers/fte7001.c` / `fte7001.h` — FpDevice driver:
>   cold-boot firmware upload (volatile RAM firmware), pure-5B polling
>   with suspend soft-wake watchdog and double-frame finger confirmation.
> - `libfprint/drivers/fte7001-matcher.c` / `.h` — self-contained
>   keypoint matcher (DoG + descriptors + RANSAC, pure C99, no GLib).
>   It scores only rows 7–87 of each 88×88 frame (the leading 616 B are
>   SPI echo, not image) and accepts at `FT9338_MATCH_THRESHOLD` 5.0,
>   calibrated on the real sensor: out of 228 genuine probe images
>   collected in Oct–Dec 2026, 188 pass (82.5%; 86.6% per press after
>   collapsing repeat captures) and the worst of 7 impostor images
>   reaches 4.3. Scoring is symmetric (max of both argument orders),
>   which lifts genuine passes to 197/228 (90.4% per press) without
>   raising any impostor score. The sensor yields ~1 NBIS minutia per
>   frame, so the FpImageDevice+NBIS path cannot work; the driver
>   therefore implements enroll/verify itself.
> - `libfprint/drivers/ft9338-firmware.inc` — vendor firmware blob
>   (see licensing note in the file header).
> - SPI core additions (backported from the fte3600 downstream fork):
>   `fpi_spi_transfer_set_full_duplex()` for single-CS full-duplex
>   transfers and `fpi_spi_transfer_set_sensitive()` to redact biometric
>   data from debug logs. (`fpi_print_get_type()` is provided by
>   upstream since 73f6413; the local copy was dropped on rebase.)
> - Device core: allow `fp_device_close()` on a suspended device. Suspend
>   has already cancelled every running action, so refusing the close
>   left the device permanently stuck open after a suspend that
>   interrupted a verify (observed: lock-screen fingerprint became
>   silently dead until fprintd was restarted). Resume is now idempotent.
> - Meson registration of the `fte7001` SPI driver in upstream's
>   `drivers_info` table (needs libgpiod ≥ 2.0 for the reset GPIO).
> - `tests/fte7001/` — standalone matcher regression test (synthetic
>     fixtures only, no biometric data).
>
> Everything else is pristine upstream libfprint; see the upstream
> README below. This tree supersedes the earlier
> `fte7001-linux-driver` repository (up to its v2.0), which built
> against a third-party fork; releases here continue that version
> line (starting at v2.1) while tracking official libfprint releases
> directly.
>
> **中文说明：[README_zh.md](README_zh.md)**（改动清单、版本记录、构建步骤）。
>
> **Current downstream release: v2.3** — see [Downstream releases](#downstream-releases).
> The libfprint base is the official upstream tree at `e7d5dff0`;
> `meson.build` reports the upstream version (`1.94.100`).

## Downstream releases

Versions of *this* repository only. The libfprint base is upstream
master as of `e7d5dff0` (2026-12-03); `meson.build` reports upstream's
`1.94.100` — the downstream version lives in this file and in the git
tags.

### v2.3 — 2026-12-20

Data-driven tuning from the probe images collected Oct–Dec 2026, plus a
rebase onto upstream master.

- **Symmetric match score** (`fte7001_match_score_symmetric()`): the
  single-direction score is asymmetric (Lowe ratio test and RANSAC
  sampling are anchored on the first argument), and swapping the
  arguments moves a score by up to several points. The verify worker now
  takes `max(score(template, probe), score(probe, template))`. On the
  real probe set (228 genuine probes after the 2026-10-15 enrolment,
  7 impostor probes): probe pass 82.5% → 86.4%, per-press pass
  86.6% → 90.4%, impostor maximum stays 4.3, threshold stays 5.0.
  `fte7001_match_score()` is unchanged so the Python prototype parity
  contract still holds. Matching cost per pair doubles (~2 ms → ~4 ms; a 9-frame verify
  measured ~56 ms → ~75 ms, still negligible next to capture polling).
- **Shorter suspend blind window**: `FT9338_SUSPEND_WAKE_FRAMES`
  20 → 5 (1 s → 250 ms). The chip enters the all-zero suspend state
  almost immediately after ARM; 15 days of logs showed 770 soft wakes at
  a median 2.0 s interval, leaving a ~1 s window in which a touch is
  missed until the next wake.
- **Quieter logs**: the wait loop no longer logs all-zero 5B polls (24k
  lines in 15 days) or repeats the soft-wake line (once per capture
  session); non-zero/ready frames are still logged. `FP_COMPONENT` is
  now defined before including `drivers_api.h` so the driver really logs
  under `libfprint-fte7001` (it used to fall back to the generic
  `libfprint` domain). Narrowing `G_MESSAGES_DEBUG=all` to
  `libfprint-fte7001` therefore keeps driver logs and stops the
  per-state SSM lines (60k lines/15 days).
- **Rebased onto upstream master `e7d5dff0`** (239 commits after
  v1.94.10): adapted driver registration to the new `drivers_info`
  meson layout, ported the sensitive redaction to the new
  `fp_dbg_hex_dump_data()` logging helper, dropped the local
  `fpi_print_get_type()` (upstream 73f6413). The `fp-device.c`
  suspend/close fix is still not upstream and is kept.
- No template format change; existing enrolments remain valid.

### v2.2 — 2026-10-15

Matcher accuracy work (crop + threshold) plus one crash fix.

- `fte7001-matcher.{c,h}`: **input cropped to rows 7–87** (88×81). The
  first 616 B of every frame are SPI echo, not image, but the matcher
  used to read them as rows 0–6. New `FT9338_IMG_STRIDE` /
  `FT9338_IMG_CROP_ROWS` / `FT9338_IMG_W` / `FT9338_IMG_H` constants;
  blur, quality check, keypoint detection, patch orientation and
  descriptor stages now all run on the cropped geometry. The frame
  buffer and the wire format stay 7744 B, so existing enrolments remain
  valid.
- **Match threshold retuned 7.0 → 5.0** (`FT9338_MATCH_THRESHOLD`) on
  the cropped geometry: 32 genuine probe images pass 22/32 offline and
  30/32 with the quality gate simulated; 7 impostor images top out at
  4.24 and none pass. The margin is thin (0.76) by design — this sensor
  is that coarse.
- `fte7001.c`: **fix a double free on the enroll retry path.** The
  framework takes ownership of the `GError` handed to
  `fpi_device_enroll_progress()` / `fpi_device_enroll_complete()`
  (`g_clear_error()` inside `fpi-device.c`), so handing the error over
  and then freeing it again aborted fprintd with SIGABRT in
  `g_error_free` after three consecutive quality-gate rejects during
  enroll. A copy is handed over now; only local references are freed.
- Diagnostics: optional raw probe-image dump behind the
  `FTE7001_PROBE_DUMP` environment variable; per-frame feature counts
  logged in the verify worker; the keypoint output buffer is now sized
  from the actual bucket stage.
- On-device, after re-enrolling the finger: 8/8 verifies pass (scores
  5.3–62.2), single-frame scoring takes 0.13–0.32 s. The misses seen
  before that were traced to the old template (repeated and dead
  captures), not to the driver.

### v2.1 — 2026-10-08

First release of this tree on the official `v1.94.10` base: the FT9338
driver, the self-contained matcher, the SPI core additions
(`fpi_spi_transfer_set_full_duplex()`, `..._set_sensitive()`,
`fpi_print_get_type()`), the device-core suspend/close fix, meson
registration and `tests/fte7001/`.

## Build

```bash
meson setup build -Ddrivers=fte7001 -Dudev_rules=disabled \
    -Dintrospection=false -Ddoc=false --prefix=/usr
ninja -C build
```

Requirements: libgpiod ≥ 2.0 plus the usual libfprint dependencies.
Install the built `libfprint-2.so` with your distribution's stock
fprintd (1.94.x) — fprintd itself is not patched.

The spidev buffer size must be raised (e.g. `spidev bufsiz=65536`
in `/etc/modprobe.d/spidev.conf`) for the 7.5 KB image transfers.

## Matcher test

```bash
gcc -O2 -Wall -I libfprint/drivers -o /tmp/matcher-test \
    tests/fte7001/matcher-test.c libfprint/drivers/fte7001-matcher.c -lm
/tmp/matcher-test
```

---

<div align="center">

# LibFPrint

*LibFPrint is part of the **[FPrint][Website]** project.*

<br/>
<div align="center">

# LibFPrint

*LibFPrint is part of the **[FPrint][Website]** project.*

<br/>

[![Button Website]][Website]
[![Button Documentation]][Documentation]

[![Button Supported]][Supported]
[![Button Unsupported]][Unsupported]

[![Button Contribute]][Contribute]
[![Button Contributors]][Contributors]

</div>

## History

**LibFPrint** was originally developed as part of an
academic project at the **[University Of Manchester]**.

It aimed to hide the differences between consumer
fingerprint scanners and provide a single uniform
API to application developers.

## Goal

The ultimate goal of the **FPrint** project is to make
fingerprint scanners widely and easily usable under
common Linux environments.

## License

`Section 6` of the license states that for compiled works that use
this library, such works must include **LibFPrint** copyright notices
alongside the copyright notices for the other parts of the work.

**LibFPrint** includes code from **NIST's** **[NBIS]** software distribution.

We include **Bozorth3** from the **[US Export Controlled]**
distribution, which we have determined to be fine
being shipped in an open source project.

## Get in *touch*

 - [IRC] - `#fprint` @ `irc.oftc.net`
 - [Matrix] - `#fprint:matrix.org` bridged to the IRC channel
 - [MailingList] - low traffic, not much used these days

<br/>

<div align="right">

[![Badge License]][License]

</div>


<!----------------------------------------------------------------------------->

[Documentation]: https://fprint.freedesktop.org/libfprint-dev/
[Contributors]: https://gitlab.freedesktop.org/libfprint/libfprint/-/graphs/master
[Unsupported]: https://gitlab.freedesktop.org/libfprint/wiki/-/wikis/Unsupported-Devices
[Supported]: https://fprint.freedesktop.org/supported-devices.html
[Website]: https://fprint.freedesktop.org/
[MailingList]: https://lists.freedesktop.org/mailman/listinfo/fprint
[IRC]: ircs://irc.oftc.net:6697/#fprint
[Matrix]: https://matrix.to/#/#fprint:matrix.org

[Contribute]: ./HACKING.md
[License]: ./COPYING

[University Of Manchester]: https://www.manchester.ac.uk/
[US Export Controlled]: https://fprint.freedesktop.org/us-export-control.html
[NBIS]: http://fingerprint.nist.gov/NBIS/index.html


<!---------------------------------[ Badges ]---------------------------------->

[Badge License]: https://img.shields.io/badge/License-LGPL2.1-015d93.svg?style=for-the-badge&labelColor=blue


<!---------------------------------[ Buttons ]--------------------------------->

[Button Documentation]: https://img.shields.io/badge/Documentation-04ACE6?style=for-the-badge&logoColor=white&logo=BookStack
[Button Contributors]: https://img.shields.io/badge/Contributors-FF4F8B?style=for-the-badge&logoColor=white&logo=ActiGraph
[Button Unsupported]: https://img.shields.io/badge/Unsupported_Devices-EF2D5E?style=for-the-badge&logoColor=white&logo=AdBlock
[Button Contribute]: https://img.shields.io/badge/Contribute-66459B?style=for-the-badge&logoColor=white&logo=Git
[Button Supported]: https://img.shields.io/badge/Supported_Devices-428813?style=for-the-badge&logoColor=white&logo=AdGuard
[Button Website]: https://img.shields.io/badge/Homepage-3B80AE?style=for-the-badge&logoColor=white&logo=freedesktopDotOrg
