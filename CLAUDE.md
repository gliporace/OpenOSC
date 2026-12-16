# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

OpenOSC is replacement firmware for the ZT703S and ZT706S handheld oscilloscope/multimeters
(STM32H7B0, 320x240 LVGL UI). ZT703S is the main development device; ZT706S builds are largely
untested on hardware. An optional ESP32-C3/S3 Wi-Fi/BLE companion lives in `src/esp32/` (separate
ESP-IDF/PlatformIO project with its own `platformio.ini` and README).

## Commands

Build (PlatformIO; toolchain is pinned in `platformio.ini`):

```sh
pio run                               # all four envs: recovery, firmware, zt706s_recovery, zt706s_firmware
pio run -e recovery -e firmware       # ZT703S only
OPENOSC_RELEASE_LANGUAGE=it pio run   # English + one language, as releases are built (see below)
python3 scripts/build_firmware.py     # stage release assets in build/releases/vX.Y.Z/ (version from VERSION)
```

Tests (all run in CI, `.github/workflows/build.yml`):

```sh
pio test -e native                    # host unit tests (Unity), excludes test_ui_*
pio test -e native -f test_decode_spi # a single suite
pio test -e native_zt706s             # subset of suites rebuilt with OPENOSC_BOARD=706
pio test -e native_ui                 # test_ui_* suites: LVGL text layout / settings pages in every language
python3 scripts/test_ui_screens.py    # main screens in every language under ASan/UBSan; --screenshots writes BMPs
python3 -m unittest discover -s scripts/tests   # Python build-tool tests
python3 scripts/i18n.py check         # validate locales, fail on stale generated tables
python3 scripts/build_fonts.py --check
```

Desktop emulator (Linux/X11, uses the real views): `python3 scripts/emulator.py` (also headless
`--script ... --shot out.png`).

Adding a host test suite: create `test/test_<name>/` and add every source it needs to
`build_src_filter` in `[env:native]` (or `[env:native_ui]`) — host envs start from `-<*>` and only
compile what is listed. Host UI harnesses (test_ui_screens, emulator) take their source lists from
`scripts/ui_sources.py`.

## Architecture

**Two images on top of the untouched factory bootloader** (internal Flash):

| Region | Address | Built by | Entry |
| --- | --- | --- | --- |
| Factory bootloader + calibration | `0x08000000` | — never write here (`0x08000000`–`0x0801FFFF`) | |
| OpenOSC Recovery | `0x08020000` | `env:recovery`, `ld/recovery.ld`, packed as `.ZTK` | `src/main.cpp` |
| OpenOSC firmware | `0x08040400` | `env:firmware`, `ld/application.ld`, packed as `.OSC` | `src/application/main.cpp` |

`custom_openosc_image` (`recovery` / `application`) selects which image a PIO env builds. The base
`[env]` is Recovery: it excludes most of `src/`; `env:firmware` re-adds the instrument directories
and defines `OPENOSC_APPLICATION=1`. When adding a new source directory, check both filters (and the
ZT706S overrides). Recovery provides USB mass storage, package install/verification, FAT tools and
factory-block backup; the app hands off to Recovery via `platform/recovery_request`.

**Build pipeline** — `scripts/build.py` (PIO pre-script) refuses to build if generated files are
stale, generates the boot splash, sets `OPENOSC_BOARD` (703/706) from the board config, adds
compile flags (`-fno-exceptions -fno-rtti`), builds vendor HAL/USB/FatFs, and for the application
splits localized font bitmaps into a font pack shipped inside the `.OSC` (`scripts/font_pack.py`).

**Generated, checked-in files — never edit by hand; edit the source and regenerate:**
- `config/boards/*.json` → `python3 scripts/generate_board_config.py` (writes
  `include/openosc/board/generated/*.hpp` and root `boards/*.json`).
- `locales/*.json` → `python3 scripts/i18n.py generate` (writes `include/openosc/i18n/text_id.hpp`,
  `src/i18n/catalog.cpp`). See `docs/TRANSLATING.md` for locale rules (named placeholders,
  `full`/`short`/`compact` variants, `args` order in `en.json`). New UI strings go in `en.json`.
- `src/ui/fonts/*.c` → `python3 scripts/build_fonts.py` (sources pinned in `config/fonts.json`).

**Source layout** — headers in `include/openosc/<module>/`, implementation in `src/<module>/`,
all in `namespace openosc`. Rough layering: `platform/`, `display/`, `storage/`, `usb/` (hardware)
→ `acquisition/`, `measurement/` (DMM), `generator/`, `dsp/`, `decode/` (protocol decoders, one per
file in `decode/protocols/`), `scpi/` → `instrument/` (shared instrument runtime) → `application/`
(controller, actions, remote control) → `ui/` (LVGL views). `settings/` holds JSON preferences/themes
(ArduinoJson). Hardware-independent code (decoders, DMM packets, SCPI parser, update packages,
i18n) is what the host tests compile — keep it free of HAL dependencies.

## Conventions

- C++17, no exceptions, no RTTI, no heap allocation outside LVGL.
- Device code is built with `-Os -flto`; do not switch to `-O2` (it caused USB EP0 reconnects on ZT703S).
- The firmware links newlib-nano (`--specs=nano.specs`): `printf`/`snprintf` have no `%f`/`%e`/`%g` and print
  nothing for them. Format floating-point values with `Decimal::fixed` / `Decimal::number`
  (`include/openosc/data/decimal.hpp`). Host tests and `scripts/test_ui_screens.py` use glibc, so they won't catch it.
- Builds must succeed for all four environments without new warnings. Since upstream's 13 languages, the
  default image (every language) overflows Flash even on upstream: build the application with
  `OPENOSC_RELEASE_LANGUAGE=<code>` (or `OPENOSC_LANGUAGES=<codes>`), as `scripts/build_firmware.py` does.
- ITCM is full (the analysis slot shared by Bode and the wow and flutter meter, the decoder workspace, Glow,
  the DMM session recorder): new static buffers belong in DTCM `.bss` (keep 48 KiB of stack) or AXI.
- Do not modify `vendor/` except to update a third-party component as a whole.
- Update README when behaviour or installation changes; user docs also live in the GitHub wiki and `docs/`.
- `private/` (and `private/private.ini`, an optional extra PIO config) is gitignored.
