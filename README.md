# Blue Pill STM32F103 VU Meter and Peak Meter

Stereo audio VU and peak meter firmware for an STM32F103C8T6 "Blue Pill" board and a 320×240 ILI9341 SPI TFT. The firmware samples two audio inputs with the STM32 ADCs and DMA, then displays smoothed VU levels and peak readings. It also includes optional sum/difference meters and a millivoltmeter debug mode.

The VU-meter section emulates a standard mechanical VU meter.
The peak-meter section follows IEC 60268-10 Type I ballistics.

VU-meter accuracy is approximately 1 dB from -35 dB to +13 dB and is limited by the 12-bit ADC. RMS readings are averaged over 400 ms.

Noise can couple from the digital 3.3 V supply into the analog supply and may be visible on the peak indication below -30 dB with a steady signal. The WeAct Studio STM32F103CBT6 board provides some separation; on other Blue Pill versions, the digital and analog supplies may be connected directly.

The latest PCB revision (0.03) adds a separate regulator for the analog section to reduce this noise. Depending on the Blue Pill version, connecting a separate regulator may require lifting the analog supply pin. On the WeAct board, removing the ferrite bead can isolate the analog supply instead. Both options require surface-mount rework.

The analog section uses a rail-to-rail op amp with a gain of 2 and a 47 kΩ input impedance. With no signal, its output should be near half the analog supply (1.65 V); the ADC reference is the analog 3.3 V rail.

The display uses a 36 MHz SPI clock. The clock (SCK) and data (MOSI/SDI) lines can couple noise into the analog section. To reduce this, consider adding series damping resistors near the MCU, route the signals over a continuous ground plane, and keep them away from the analog section.

# Calibration

For VU-meter use, adjust the two multiturn trimmers to set the desired level.
For millivoltmeter use, adjust the trimmers so 0 dB corresponds to 300 mV RMS; this is the only required calibration.
If the same signal is applied to both channels, calibrate one channel, then adjust the other until the difference meter reads zero.

![3D view of the VU meter PCB](hardware/vu_stm_3d_pcb.jpg)

## Features

- Stereo audio metering with VU ballistics and a raw-sample peak envelope updated per 120-sample DMA block, followed by IEC Type I decay.
- Selectable `-40..+14 dB` and `-30..+14 dB` scales.
- Optional audio-frequency stereo millivoltmeter mode for practical RMS voltage measurements:
  - Every 400 ms, reports left/right RMS voltage, dB relative to 300 mV RMS, peak, peak-to-peak, and crest factor (`Vp/RMS`). Sum and difference meter levels are also displayed.
  - Displays left/right frequency by counting positive-going zero crossings and measuring the 192 kHz sample ticks between them: `frequency = (crossings - 1) × 192000 / elapsed ticks`. It averages multiple cycles over at least a one-second window. Readings near or above the 96 kHz Nyquist frequency may be unreliable.
  - Press `PB12` button to ground to capture a REL reference and show the relative L/R values; press again to hide them.
  - The useful measurement range is -35 dB to +13 dB; the display warns when either channel is outside this range. Keep the input within these limits for millivoltmeter readings.
- Display backlight turns off after five minutes of silence.
- Simplified scale labeled in watts for power-amplifier measurements. Add a series resistor at each input to form a divider with the 47 kΩ input impedance; do not connect an amplifier output directly. Example resistor values: 82 kΩ for 4 Ω/100 W, 100 kΩ for 6 Ω/100 W, and 110 kΩ for 8 Ω/100 W. Verify the divider keeps the signal within the conditioned ADC input range, and use appropriately rated components. Calibrate with the two trimmers.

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

Use the project schematic in [`hardware/vu_stm_sch_003.pdf`](hardware/vu_stm_sch_003.pdf) for the complete circuit and wiring. Do not connect audio signals directly to the MCU unless they are conditioned to remain within the STM32 ADC input range; follow the schematic.

### Startup modes

The firmware reads the two selector pins once during startup. `1` means the pin is high (normally left open); `0` means it is pulled low.

| `PB5` | `PB4` | Mode |
|---:|---:|---|
| 0 | 0 | Legacy `-40..+14 dB` scale with sum and difference meters |
| 0 | 1 | New `-30..+14 dB` scale |
| 1 | 0 | New scale with simplified linear-value labels |
| 1 | 1 | Legacy scale with sum and difference meters, millivoltmeter and debug info |

Set the selector levels before powering or resetting the board to change modes.

## Build and upload

Install [Visual Studio Code](https://code.visualstudio.com/) and the
[PlatformIO IDE extension](https://marketplace.visualstudio.com/items?itemName=platformio.platformio-ide).
Open this repository folder in VS Code and allow PlatformIO to initialize the
project. Connect the board using an ST-Link programmer.

In the PlatformIO sidebar, expand **Project Tasks → bluepill_f103c8 → General**,
then select **Build** or **Upload**. For debug serial output, select
**Monitor**; the project configures it for 115200 baud.

The prebuilt `firmware.bin` and `firmware.elf` files are provided in [`hardware/`](hardware/). Rebuild from source to include any source-code changes.

## Hardware files

- [`hardware/vu_stm_sch_003.pdf`](hardware/vu_stm_sch_003.pdf) — circuit schematic, PCB revision 0.03
- [`hardware/vu_stm_gerber_pcb_003.zip`](hardware/vu_stm_gerber_pcb_003.zip) — PCB manufacturing Gerber files, revision 0.03
- [`hardware/vu_stm_gerber_pcb_003.zip`](hardware/vu_stm_gerber_pcb_003.zip) — PCB manufacturing Gerber files, revision 0.03
- [`hardware/vu_stm_3d_pcb.jpg`](hardware/vu_stm_3d_pcb.jpg) — PCB 3D view

### Display examples

The following photos show the display mode selected by each PB5/PB4 combination:

| PB5 | PB4 | Display |
|---:|---:|---|
| 0 | 0 | ![Legacy scale with sum and difference meters, PB5=0 and PB4=0](hardware/vu_0_0.jpg) |
| 0 | 1 | ![-30 +14 bigger bars with labels in DB PB5=0 and PB4=1](hardware/vu_0_1.jpg) |
| 1 | 0 | ![-30 +14  bigger bars with labels in W, PB5=1 and PB4=0](hardware/vu_1_0.jpg) |
| 1 | 1 | ![Legacy scale with millivoltmeter and debug info, PB5=1 and PB4=1](hardware/vu_1_1.jpg) |

## Repository layout

```text
src/         Firmware source and display driver
hardware/    Schematic, PCB files, display examples, and prebuilt firmware
include/     PlatformIO project headers
lib/         Project-specific libraries
test/        PlatformIO test directory
```

## Contributing and support

Bug reports and questions can be filed in the [GitHub Issues](https://github.com/Express1/blue_pill_vumeter/issues). Contributions are welcome; please include the board/display setup and the build or test results with changes.

## License

This project, including its firmware and hardware design files, is licensed under the GNU General Public License v3.0 or any later version. See [LICENSE](LICENSE) for the full license text.

Created by Radu C with the help of Copilot.
