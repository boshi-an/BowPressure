# BowPressure — Bow Sensor Recording and Force Calibration

## On-bow electronics: usage and connections

The **Tsinghua hardware version** uses **Bow-v2** bows fitted with **Board-v3**
and **Firmware-v3**: two cello bows (**Bow-v2-1**, **Bow-v2-2**) and two violin
bows (**Bow-v2-3**, **Bow-v2-4**). The supplied J1 data cable and USB-TTL adapter
are used for recording. The supplied J3 programming cable and **Waveshare mini
ST-LINK/V2** are used for programming. Use the Board-v3 documentation and
Firmware-v3 build targets for these bows.

**Both cables are provided:** the J1 data cable and the J3 programming cable.
At the **USB-TTL and ST-LINK adapter ends**, insert each plug with its
**small arrow facing up**.

See the [board design reference](Bow-v2/README.md#design-archive)
and the supplied [calibration files](recordings/calibrations.zip).

### Power and data connections

The following J1 wiring applies to Board-v2, Board-v3, and Board-v3.5:

| Board connector | Signal | Connection |
| --- | --- | --- |
| J1.1 | LTC | 25 fps LTC audio source; share ground with the board |
| J1.2 | GND | USB-TTL GND |
| J1.3 | DATA | USB-TTL RX, using 3.3 V logic |
| J1.4 | 5V | USB 5 V power supply |

Leave USB-TTL TX disconnected. Power the board through J1 during both recording
and programming. Board-v4 uses differential communication
and does not use this USB-TTL data connection.

### Programming and reset

For the Tsinghua hardware, use the supplied Waveshare mini ST-LINK/V2 and J3 cable:

| Board connector | Waveshare mini ST-LINK/V2 signal |
| --- | --- |
| J3.1 — GND | GND |
| J3.3 — NRST | RST / NRST |
| J3.4 — SWCLK | SWCLK |
| J3.5 — SWDIO | SWDIO |

**Connect both cables during programming:** connect J1 to the USB-TTL adapter
for board power, and J3 to the ST-LINK adapter for programming. Connect both
adapters to the computer and keep both cables connected throughout programming.

Build the matching HEX file, then open STM32CubeProgrammer, select ST-LINK and
SWD, connect, and program it. Verify the download, then reset the MCU. To reset
manually, briefly connect NRST to GND and release it, or cycle power.

| Hardware | Make target | HEX file, relative to `Bow-v2/firmware/` |
| --- | --- | --- |
| Board-v2 | `v2` | `build/v2.hex` |
| Board-v2, LTC disabled | `v2_no_ltc` | `build/v2_no_ltc.hex` |
| Board-v3 or Board-v3.5 | `v3` | `build/v3.hex` |
| Board-v3 or Board-v3.5, LTC disabled | `v3_no_ltc` | `build/v3_no_ltc.hex` |

For Tsinghua hardware, use Firmware-v3 when receiving LTC, or Firmware-v3_no_ltc
when LTC is not needed. A floating LTC input can generate unwanted interrupts;
the LTC-disabled build avoids processing these interrupts.

The nominal IMU rate is 3200 Hz, with each ADC bridge sampled at 1000 samples/s.
Firmware-v3 uses batched IMU FIFO DMA and schedules LTC ahead of IMU work when
the ADC deadline permits. The default serial speed is **3,000,000 baud, 8N1**.

To build the selected target, install Make and `arm-none-eabi-gcc`. From
`Bow-v2/firmware/`, run `make` followed by the target name, for example `make v3`.

## Recording console and host scripts

### Environment and console startup

Start from the **BowPressure root directory**:

```sh
# Create the environment once; skip this line if stm32 already exists.
conda env create -f Bow-v2/firmware/environment.yml
conda activate stm32
python -m pip install -r requirements.txt
cd Bow-v2/firmware
python host/recorder_gui.py
```

The requirements install the direct USB dependencies on macOS. The local
webpage automatically previews the preferred USB serial device. To open the
page manually, use `--no-browser` and follow the URL printed in the terminal.
`--port 8080` sets the local HTTP port.

### Direct FTDI USB on macOS

On macOS, select the adapter's usual serial device. The recorder uses direct
USB automatically for FT232R adapters (`0403:6001`) at 3,000,000 or 1,500,000
baud. Other setups use the serial backend. The console, command-line recorder,
and raw capture tool accept `--transport serial` or `--transport ftdi-usb` to
select the transport explicitly.

We use direct USB because brief host stalls caused receive overruns through the
macOS serial driver. The direct reader keeps 128 reads of 512 bytes queued so
data arrives in smaller batches while brief stalls can be buffered.

### Preview and recording

1. Select the serial device and baud rate while previewing. The default is
   3,000,000 baud; this selection does not reconfigure the MCU.
2. Choose a parent output directory and a new recording folder name.
3. Click **Start recording** to begin saving.
4. Click **Pause** to suspend saving while preview continues. **Resume** saves
   new samples from that point.
5. Click **Stop and save** to generate `merged.csv` and return to preview.

The live bow view rotates around the frog, where the IMU is mounted. Hold the
bow still briefly at startup or after **Reset View** to set the reference. The
tip starts left and the view's +Z axis points down along gravity. Use
`--bow-length-m` to set the usable hair length (default 0.61 m).

Four plot rows display ACC and GYRO with three axes each, followed by half-bridge
H and full-bridge F in millivolts. Gray background marks recorded intervals.
Plots use reduced display data, while CSV files retain the received samples
without host-side smoothing. Each plot uses a vertical span of 120% of its
minimum-to-maximum range. The latest-readings panel updates once per second.

Serial settings are locked during recording and pausing. Use one receiver per
adapter at a time. Closing the webpage does not stop the service;
press **Ctrl+C in its terminal** to stop it and finalize an active recording.

### Command-line recording

Run these commands from **BowPressure/Bow-v2/firmware**:

```sh
python host/read.py --list
python host/read.py --port /dev/cu.usbserial-BG03EL9E --output out/run1 --diagnostics
```

Replace the example serial path with your device. The output directory must not
already exist. Press Ctrl+C to finish, or add `--duration 120` for a timed run.
Omit `--output` for monitoring without saving. The default baud rate is 3,000,000;
use `--baud` only when it matches the firmware configuration.
Stop the console service before running this reader on the same serial device.

### Receive buffering and diagnostics

Both the console and command-line reader use a dedicated serial-receive thread
with a 1 MiB byte queue (roughly six seconds at the current data rate).
The `# RX` line updates once per second with current occupancy, peak occupancy,
overflow events, and dropped bytes. It is shown below the GUI readings and in
the terminal, and saved as structured `LOG` rows in `mcu.csv` during recording.
A final snapshot is logged on shutdown. Counters cover the serial connection,
including preview, and reset when that connection is reopened.

For direct USB, `ftdi_overrun_packets` counts USB packets whose FT232R status
reports a UART receive overrun. It is recorded in the `# RX` diagnostics and in
`mcu.csv` alongside the recorder's queue counters.

An overflow means an incoming chunk could not fit: that chunk is discarded,
the event/byte counters increase, and packet decoding resynchronizes at the gap.
The receiver continues draining the device. This queue protects against consumer
processing stalls, but cannot recover bytes lost in the adapter or driver.
Stop/pause decisions apply when packets are processed; with a backlog, displayed
samples lag reception. A nonempty final queue records unread backlog at shutdown.

### Saved data and time mapping

| File | Contents |
| --- | --- |
| `adc.csv` | Half-bridge and full-bridge raw counts, millivolts, status, and MCU timestamps |
| `imu.csv` | Acceleration, angular velocity, sensor timestamps, and mapped MCU timestamps |
| `ltc.csv` | Timecodes, lock state, counters, and timing anchors |
| `mcu.csv` | MCU status, FIFO diagnostics, errors, and startup messages |
| `merged.csv` | Combined records with LTC time mapping, generated when recording finishes |

The ADC and IMU source files contain no LTC columns. IMU sensor timestamps are
mapped to MCU time; ADC sample-time estimates account for the configured
conversion/filter delay. Readout time is separate from estimated sample time.

The merged file retains separate rows for measurements and status records,
without resampling or filling one sensor's values into another sensor's rows.
LTC time is represented in integer microseconds. The shared mapper interpolates
or extrapolates through unlocked intervals where usable anchors exist, and
records the method in `sync`. MCU runs without usable anchors retain blank LTC
times; anchors are not borrowed across MCU resets. Microsecond representation
does not imply ±1 µs physical synchronization accuracy.

To regenerate the merged file after recording:

```sh
python host/export_ltc.py out/run1
```

This uses the same mapping code as automatic export and leaves the four source
CSV files unchanged.

### Plotting and LTC test audio

```sh
python host/plot.py out/run1 --output out/run1/plot.png --show
python host/plot.py out/run1/merged.csv --output out/run1/merged_plot.png
python host/generate_ltc.py test_signals/my_ltc.wav --seconds 60 --amplitude 0.25
```

The plotting script accepts a recording directory or merged CSV and draws ACC,
GYRO, H, and F against MCU time. Use `--epoch` to select a MCU run when a recording
contains resets. The output extension selects PNG, PDF, or SVG; `--show` opens an
interactive plot.

The LTC generator creates a 25 fps, 48 kHz mono WAV file; it does not play it.
Connect the audio source to J1.1 and share GND. The amplitude argument is a digital
WAV amplitude, not a guaranteed voltage at the audio output.

### Host file reference

Paths below are relative to `Bow-v2/firmware/`.

| File | Purpose |
| --- | --- |
| `host/recorder_gui.py` | Local recording console service |
| `host/recorder.html` | Console frontend, loaded by the service rather than opened directly |
| `host/read.py` | Serial monitoring and recording; `--list` lists devices and `--output` selects the recording directory |
| `host/export_ltc.py` | Shared LTC mapping and standalone merged-file export |
| `host/plot.py` | Offline ACC, GYRO, H, and F plots |
| `host/generate_ltc.py` | 25 fps LTC test-audio generation |
| `host/run_output.py` | Internal CSV writer and automatic export integration |
| `host/imu_time.py` | Internal IMU-to-MCU clock mapping |
| `host/sample_time.py` | Internal ADC sample-time estimation |

Internal modules do not need to be run directly. Use `--help` on command-line
scripts for options. See the [Bow-v2 hardware and firmware guide](Bow-v2/README.md)
for additional wiring and troubleshooting details.

## Bow calibration with an external force sensor

The Tsinghua calibration setup uses an **Aidebao HP-50** external force gauge,
purchased from JD.com. The calibration scripts support it by default. Add
`--force-gauge rspro-1113689` to `calibrate.py` or `monitor_force.py` for the
**RS PRO 111-3689**. Connect the gauge and bow to separate serial adapters.

Run the following commands from the **BowPressure root directory**. If currently
in `Bow-v2/firmware/`, run `cd ../..` first. Stop the recording console with Ctrl+C
before calibration so that it releases the bow serial device.
Calibration uses its own paired-data CSV format and plotting scripts, separate
from the four-file sensor recording workflow above.

### Setup

Use Python 3.10 or newer:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python calibrate.py --list-ports
```

Connect each sensor to its own serial port:

| Device | Serial settings |
| --- | --- |
| Bow-v2 with Board-v3 and Firmware-v3 | 3,000,000 baud, 8N1 |
| Aidebao HP-50 | Modbus RTU, 9600 baud, 8N1, address 1 |
| RS PRO 111-3689 | Read-only stream, 9600 baud, 8N1, DTR asserted by the reader |

Set the HP-50 to live/track mode. Set the RS PRO to normal measurement, FAST,
and newtons (N). Zero the gauge while unloaded. For the RS PRO, use the
UPCB-02 cable with a USB-to-RS232 adapter, or the USB-01 cable with a driver that
exposes a serial port. [RS PRO instruction manual](https://docs.rs-online.com/ebc3/A700000007226729.pdf)

Replace the example port names below with your device paths.
See [Bow-v2 hardware and firmware](Bow-v2/README.md) for bow wiring and setup.

### Monitor external force

```sh
python monitor_force.py --port /dev/cu.FORCE_ADAPTER --force-gauge rspro-1113689
```

The monitor displays timestamped force in newtons. The RS PRO controls its
stream cadence. Omit `--force-gauge` to monitor an HP-50.
Press Ctrl+C to close the monitor before calibrating on the same port.

### Collect calibration data

Calibration uses 61 cm of usable hair by default. Use `--bow-length-m` to
enter your measured usable hair length in metres if it differs.

```sh
python calibrate.py \
  --bow-port /dev/cu.BOW_ADAPTER \
  --force-port /dev/cu.FORCE_ADAPTER \
  --bow-length-m 0.61 \
  --output recordings/bow1/bow-calibration.csv
```

1. Keep bow tension, mounting, and force direction consistent.
2. Measure the distance in centimetres from the frog to the contact point,
   then press Enter.
3. After the one-second settling period, slowly increase and decrease the force
   while keeping the contact position fixed.
4. Repeat for all ten positions. Check the printed force range at each position.

Each position records 100 pairs by default. Use `--samples-per-position` and
`--settle-s` to change the collection. `--poll-hz` caps the pairing rate.
With the RS PRO, the stream also limits the rate.
For 61 cm of usable hair, positions run from 3.05 to 57.95 cm from the frog.

Each CSV row contains the contact position in centimetres, consecutive half- and
full-bridge readings in counts and millivolts, and external force in newtons.
The CSV also saves timestamps and raw packets, and the companion JSON records
settings and run status. The RS PRO pairs readings using host receipt times and
leaves the force request and round-trip fields blank. Type `q` at a prompt or
press Ctrl+C to stop and retain collected data. Use a fresh output filename for
each run.

### Compare both bridges with external force

Use `record_bridge_force.py` to collect both bridge readings and the external
force in one run. Close the recorder and force monitor before starting.

```sh
python record_bridge_force.py \
  --bow-port /dev/cu.BOW_ADAPTER \
  --force-port /dev/cu.FORCE_ADAPTER \
  --output recordings/bridge-force.csv
```

The command defaults to the RS PRO 111-3689. Use `--force-gauge hp50` for the
Aidebao HP-50. Press Enter to start, then slowly vary the applied force.
Press Ctrl+C to finish and save. Use `--samples N` for a fixed-size capture.
Each CSV row pairs one gauge reading with consecutive half- and full-bridge ADC
conversions using host receipt timing. A response PNG plots each bridge in mV
against force in N. Position fields are set to `0` as placeholders.

### Plot recorded points

```sh
python plot_calibration.py recordings/bow1/bow-calibration.csv --show
```

Creates a 3D scatter plot with external force (N), bowing fraction, and
full-bridge reading (mV). Saves `<input-stem>-3d.png`; `--show` opens the plot.

### Fit a calibration model

```sh
python fit_calibration.py recordings/bow1/bow-calibration.csv --show
python fit_calibration.py recordings/bow1/bow-calibration.csv --model bilinear --show
python fit_calibration.py recordings/bow6/bow-calibration.csv --model dual-bridge --show
```

Here `x` is external force (N), `y` is bowing fraction, and `z` is full-bridge
reading (mV).

| Model | Function | Output stem |
| --- | --- | --- |
| `simple` (default) | `z = a*x*y + c` | `<input-stem>-fit` |
| `bilinear` | `z = a*x*y + b*x + c*y + d` | `<input-stem>-fit-bilinear` |
| `dual-bridge` | Fits H and F jointly from force and force × bowing fraction | `<input-stem>-fit-dual-bridge` |

The fits use least squares and exclude rows where external force equals zero.
The JSON saves coefficients and fit metrics: RMSE, MAE, maximum absolute error,
and R². The simple and bilinear plots overlay the fitted surface and the measured points.
The dual-bridge plot shows measured and fitted H versus F at each distance.
Its coefficients can also recover force and contact fraction from both bridges.
Position is unreliable near zero force. Use the calibration for the same bow.

With `--show`, use left-drag to rotate the 3D plots, middle-drag to pan, and
right-drag to zoom. Keep toolbar Pan/Zoom modes off while rotating. Close the
window to finish.

Use `--bow-units raw24` for ADC counts, `--output` for the fit JSON path, and
`--plot-output` for the fitted plot path. Run any script with `--help` for options.

### References and tests

- [Bow-v2 hardware and firmware](Bow-v2/README.md)
- [Aidebao HP-50 Modbus protocol](manuals/Modbus_RTU规约_SH_通信协议.pdf)

Run calibration tests from the repository root:

```sh
python -m unittest discover -s tests -v
```

Run `make test` from `Bow-v2/firmware/` for recorder and firmware checks.
