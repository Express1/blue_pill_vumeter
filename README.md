# Blue Pill STM32F103 VU Meter and Peak Meter

Stereo audio VU and peak meter firmware for an STM32F103C8T6 "Blue Pill" board and a 320×240 ILI9341 SPI TFT. The firmware samples two audio inputs with the STM32 ADCs and DMA, then displays smoothed VU levels and peak readings. It also includes optional sum/difference meters and a millivoltmeter debug mode.

![3D view of the VU meter PCB](hardware/vu_stm_3d_pcb.jpg)

## Features

- Stereo audio metering with VU ballistics and a raw-sample peak envelope updated per 120-sample DMA block, followed by IEC Type I decay.
- Selectable `-40..+14 dB` and `-30..+14 dB` scales.
- Optional audio-frequency stereo millivoltmeter mode for practical RMS voltage measurements:
  - Every 400 ms, reports L/R RMS voltage, dB relative to 300 mV RMS, peak, peak-to-peak, and linear crest factor (`Vp/RMS`).Shows Sum/Difference meter dB values also.
  - Press `PB12` to capture a REL reference and show the relative L/R values; press again to hide them.
  - The useful measurement range is -35 dB to +13 dB; the display warns when either channel is outside this range. A Red warning indicate input above +13 dB or below -35 dB. Set the input signal beween these limits to use the millivoltmeter readings.
- Display backlight turns off after five minutes of silence.
- PCB manufacturing files, a schematic, and prebuilt firmware are in [`hardware/`](hardware/).

## Hardware

The project is configured for:

- STM32F103C8T6 Blue Pill.
- 320×240 ILI9341 SPI TFT.
- Left and right audio inputs at `PA0` and `PA1`.
- Startup display selection inputs at `PB5` and `PB4` (both use internal pull-ups).
- Debug-mode relative button input at `PB12` (internal pull-up; button connects to ground).

The TFT connections used by the firmware are:

| TFT signal | Blue Pill pin |
|---|---|
| CS | `PA4` |
| DC | `PB14` |
| RESET | `PB13` |
| Backlight | `PA8` |
| SPI | Arduino core's default SPI pins |

Use the project schematic in [`hardware/vu_stm_sch.pdf`](hardware/vu_stm_sch.pdf) for the complete circuit and wiring. Do not connect audio signals directly to the MCU unless they are conditioned to remain within the STM32 ADC input range; follow the schematic.

### Startup modes

The firmware reads the two selector pins once during startup. `1` means the pin is high (normally left open); `0` means it is pulled low.

| `PB5` | `PB4` | Mode |
|---:|---:|---|
| 1 | 1 | Legacy `-40..+14 dB` scale with sum and difference meters |
| 1 | 0 | New `-30..+14 dB` scale |
| 0 | 1 | New scale with simplified linear-value labels |
| 0 | 0 | Legacy scale with sum and difference meters, plus debug information |

Set the selector levels before powering or resetting the board to change modes.

## Build and upload

Install [Visual Studio Code](https://code.visualstudio.com/) and the
[PlatformIO IDE extension](https://marketplace.visualstudio.com/items?itemName=platformio.platformio-ide).
Open this repository folder in VS Code and allow PlatformIO to initialize the
project. Connect the board using an ST-Link programmer.

In the PlatformIO sidebar, expand **Project Tasks → bluepill_f103c8 → General**,
then select **Build** or **Upload**. For debug serial output, select
**Monitor**; the project configures it for 115200 baud.

The prebuilt `firmware.bin` and `firmware.elf` files are provided in [`hardware/`](hardware/). Rebuilding from source is necessary when changing the source code.

## Hardware files

- [`hardware/vu_stm_sch.pdf`](hardware/vu_stm_sch.pdf) — circuit schematic
- [`hardware/vu_stm_3d_pcb.jpg`](hardware/vu_stm_3d_pcb.jpg) — PCB 3D view
- [`hardware/vu_stm_gerber.zip`](hardware/vu_stm_gerber.zip) — PCB manufacturing files

## Repository layout

```text
src/         Firmware source and display driver
hardware/    Schematic, PCB files, and prebuilt firmware
include/     PlatformIO project headers
lib/         Project-specific libraries
test/        PlatformIO test directory
```

## Contributing and support

Bug reports and questions can be filed in the [GitHub Issues](https://github.com/Express1/blue_pill_vudisp_git/issues). Contributions are welcome; please include the board/display setup and the build or test results with changes.

## License

This project, including its firmware and hardware design files, is licensed under the GNU General Public License v3.0 or any later version. See [LICENSE](LICENSE) for the full license text.

Created by Radu C with the help of Copilot.
