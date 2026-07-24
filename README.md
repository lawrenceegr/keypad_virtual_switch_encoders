# zmk-config-keypad

Custom ZMK firmware for a 2x4 keypad with two EC11 encoders. The config also
registers an out-of-tree `zmk,kscan-encoder` driver that converts encoder
rotation into matrix key events, so ZMK Studio can remap encoder rotation at
runtime.

## Build (local)

Assumes:

- ZMK source tree at `$HOME/zmk` (or ~/zmk) with a west workspace initialized
   (`.west/` directory present).
- Zephyr SDK 0.16.x installed and discoverable.
- Python venv at `$HOME/zmk/.venv` (or ~/zmk/.venv) with `west` available.

```bash
source ~/zmk/.venv/bin/activate
cd ~/zmk/app

west build -p -b rpi_pico -d build/keypad -- \
   -DSHIELD=keypad \
   -DZMK_CONFIG="$HOME/path-to/zmk-config-keypad/config" \
   -DZMK_EXTRA_MODULES="$HOME/path-to/zmk-config-keypad" \
    -DCONFIG_ZMK_STUDIO=y \
    -DDTS_EXTRA_CPPFLAGS=-DZMK_BEHAVIORS_KEEP_ALL
```

Artifacts land in `$HOME/zmk/app/build/keypad/zephyr/` (or ~/zmk/app/build/keypad/zephyr/):

- `zmk.elf` — for debugging
- `zmk.uf2` — flash this

> Use `-DZMK_EXTRA_MODULES`, **not** `-DZEPHYR_EXTRA_MODULES`. The latter
> clobbers the ZMK-managed module list defined in
> [zmk/app/CMakeLists.txt](../zmk/app/CMakeLists.txt) and silently drops
> `app/module` (EC11, kscan drivers) and `app/keymap-module` (board-root /
> keymap discovery).

## Flash

1. Hold BOOTSEL on the rpi_pico while plugging it in. It enumerates as the
   `RPI-RP2` mass-storage device.
2. Copy `build/keypad/zephyr/zmk.uf2` onto that volume. The board reboots into
   the new firmware automatically.

```bash
cp $HOME/zmk/app/build/keypad/zephyr/zmk.uf2 /media/$USER/RPI-RP2/
```

## CI build

GitHub Actions builds via `.github/workflows/build.yml` using
[build.yaml](build.yaml). CI doesn't need `ZMK_EXTRA_MODULES` because west's
manifest-driven discovery picks up `zephyr/module.yml` automatically through
`self: path: config` in [config/west.yml](config/west.yml).
