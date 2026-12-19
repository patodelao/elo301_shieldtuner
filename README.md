# ShieldTuner — digital tuner shield for STM32

[![build](https://github.com/patodelao/elo301_shieldtuner/actions/workflows/build.yml/badge.svg)](https://github.com/patodelao/elo301_shieldtuner/actions/workflows/build.yml)
![STM32](https://img.shields.io/badge/MCU-STM32L452RE-03234B)
![PCB](https://img.shields.io/badge/PCB-2_layers,_70×59_mm-2E7D32)
![CMSIS-DSP](https://img.shields.io/badge/DSP-CMSIS--DSP_FFT-blue)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)

*[Leer en español](README.es.md)*

A guitar tuner built as a **custom shield for the NUCLEO-L452RE** board: a
digital MEMS microphone captures the sound, the STM32 decimates it with its
DFSDM filter, runs a **1024-point FFT** (CMSIS-DSP), finds the fundamental
frequency and lights two LEDs to say whether the string is flat, sharp or in
tune. A button cycles through the six standard-tuning strings.

My first PCB: schematic, layout and fabrication files designed in Fusion 360
(Eagle), as a team project for the ELO301 course at UTFSM (2024).

| Top | Bottom |
|---|---|
| ![PCB top](docs/images/pcb-top.png) | ![PCB bottom](docs/images/pcb-bottom.png) |

*Rendered from the Gerber files in [`hardware/gerbers/`](hardware/gerbers).*

## How it works

```mermaid
flowchart LR
    mic[MP34DT05 MEMS mic<br/>PDM] -- 2 MHz clock / data --> dfsdm[DFSDM<br/>sinc filter, OSR 500]
    dfsdm -- DMA --> buf[1024 samples]
    buf --> fft[CMSIS-DSP<br/>CFFT 1024 + magnitude]
    fft --> peak[Peak bin<br/>→ frequency]
    peak --> cmp{Compare with<br/>reference ± tolerance}
    cmp --> leds[LED1 / LED2]
    btn[Button] -- EXTI --> ref[Reference:<br/>E2 A2 D3 G3 B3 E4]
    ref --> cmp
    peak --> uart[UART log]
```

- **Capture**: the MP34DT05 outputs a 1-bit PDM stream. The DFSDM peripheral
  drives its clock (80 MHz / 40 = 2 MHz) and decimates it with a fast-sinc
  filter (oversampling 500), and DMA fills the sample buffer without CPU work.
- **Analysis**: complex FFT of 1024 points (`arm_cfft_f32`), magnitude
  (`arm_cmplx_mag_f32`) and peak search (`arm_max_f32`) skipping the DC bin.
- **Feedback**: LED1 = too low, LED2 = too high, both = in tune. The detected
  and reference frequencies are also printed over the ST-LINK virtual COM port.
- **Reference**: the button steps through 82, 110, 146, 196, 246 and 329 Hz
  (standard guitar tuning).

## Hardware

| Ref | Part | Role |
|---|---|---|
| MK1 | ST MP34DT05TR-A | Digital MEMS microphone (PDM) |
| D1, D2 + R1, R2 | Green 0805 LEDs, 80 Ω | Flat / sharp indicators |
| S1 + R3 | PTS815 push button, 10 kΩ | Reference selection |
| C1, C2 | 1 µF, 100 nF | Microphone decoupling |
| J | 2.54 mm headers | Morpho/Arduino connectors to the NUCLEO-64 |

Full bill of materials: [`hardware/bom/bom.csv`](hardware/bom/bom.csv).

| Signal | MCU pin |
|---|---|
| Mic clock (DFSDM CKOUT) | PC2 |
| Mic data (DFSDM DATIN1) | PA9 |
| LED1 / LED2 | PA8 / PB10 |
| Button | PC13 (EXTI) |
| UART log (115200) | PA2 / PA3 (USART2, ST-LINK VCP) |

## Repository layout

```
firmware/            STM32CubeIDE project (CubeMX .ioc, Core/, HAL and CMSIS drivers)
hardware/
  fusion360/         Fusion 360 electronics design (.f3z): schematic + board
  gerbers/           Fabrication files (RS-274X + Excellon drill + job file)
  bom/               Bill of materials (CSV and original XLSX)
  libraries/         Custom Eagle libraries (mic, LED, button)
docs/images/         PCB renders and NUCLEO pinout
.github/workflows/   CI: firmware build + release files
```

This layout is the template I now use for hardware projects: see
[`docs/ESTRUCTURA.md`](docs/ESTRUCTURA.md).

## Build

**Command line** (Arm GNU toolchain, e.g. `apt install gcc-arm-none-eabi libnewlib-arm-none-eabi`):

```bash
make -C firmware        # -> firmware/build/shieldtuner.elf / .hex / .bin
```

```
FLASH:  35416 B / 512 KB  (6.8 %)
RAM:    18920 B / 160 KB (11.6 %)
```

**STM32CubeIDE**: File → Import → Existing project → `firmware/`. CMSIS-DSP is
vendored in `firmware/Drivers/CMSIS/DSP`, so no extra package is needed.

Flash `shieldtuner.bin` by copying it to the NUCLEO's USB drive, or with
STM32CubeProgrammer. CI builds the firmware on every push; the `.hex`, `.bin`
and a zip of the Gerbers are attached to each release.

To order the board, upload the Gerber zip to any PCB fab (2 layers, 1.6 mm,
70 × 59 mm).

## What I would do in a second revision

- Check the bin-to-Hz conversion in `main.c` against the DFSDM output rate
  (2 MHz / 500 = 4 kHz); with 1024 points the resolution is about 3.9 Hz, so
  the 1 Hz tolerance needs interpolation between bins or a longer window.
- Use a window function (Hann) and parabolic peak interpolation, and detect the
  fundamental with harmonic product spectrum to avoid locking on harmonics.
- Show the cents offset on an LED bar or small display instead of two LEDs.

## License

[MIT](LICENSE). The STM32 HAL and CMSIS files under `firmware/Drivers/` keep
their original licenses from STMicroelectronics and Arm.
