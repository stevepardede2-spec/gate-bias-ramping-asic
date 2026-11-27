# Programmable GaN HEMT Gate Bias Ramping Controller

## Overview

This project implements a **digital controller ASIC** for the Gate Bias ramping function used in a GaN HEMT RF power-amplifier bias system. The original prototype used an Intel/Altera DE1-SoC FPGA. This Tiny Tapeout version moves the digital sequencing, ramp timing, and I2C control into a standard Tiny Tapeout digital design.

The MCP4725 DAC, TL071 analog conditioning stage, negative analog supply, GaN HEMT, and Drain Bias circuit remain external. This design is not a complete integrated analog Gate Bias generator.

## Operation

After reset, the controller waits for its power-up delay and sends the initial DAC code `3103` to the MCP4725. The project uses the user's bench calibration where code 3103 corresponds approximately to -5 V at the output of the external MCP4725 + TL071 circuit, and code 1676 corresponds approximately to -2.7 V. These are board-specific calibration values, not universal DAC voltage conversions.

A debounced active-high START input begins a ramp between the two endpoints. Pressing START at the `CODE_START` endpoint ramps toward `CODE_END`; pressing START at `CODE_END` reverses the ramp.

The duration selector is sampled when a ramp begins:

| `ui_in[2:1]` | Ramp duration per direction |
|---|---:|
| `00` | 30 seconds |
| `01` | 60 seconds |
| `10` | 120 seconds |
| `11` | 180 seconds |

Each direction uses 200 DAC updates. An incremental remainder accumulator distributes the 1427-code difference as 7- and 8-code changes, reaching the exact target without a divider in the ramp datapath.

## Pinout

- `ui_in[0]`: START button, active high
- `ui_in[1]`: duration select bit 0
- `ui_in[2]`: duration select bit 1
- `uio[0]`: MCP4725 SDA, open-drain
- `uio[1]`: MCP4725 SCL, open-drain
- `uo_out[0]`: I2C busy
- `uo_out[1]`: at initial DAC-code endpoint
- `uo_out[2]`: at final DAC-code endpoint
- `uo_out[3]`: ramp active
- `uo_out[4]`: error
- `uo_out[5]`: ACK observed
- `uo_out[6]`: I2C transaction done pulse
- `uo_out[7]`: initialization complete

The I2C bus must have correctly selected external pull-up resistors. Check the selected Tiny Tapeout carrier board's I/O voltage and electrical limits before connecting the external DAC.

## Clock and timing

The RTL currently assumes `clk = 50 MHz`, matching the original DE1-SoC design. At this frequency the configured power-up delay is 100 ms and input debounce is 20 ms. Confirm the actual clock available in the chosen Tiny Tapeout test environment/shuttle and update `CLK_HZ`, `clock_hz`, and dependent timing parameters consistently if needed.

The programmed duration is the sum of 200 wait intervals. I2C transfer time adds additional elapsed time, so measured end-to-end ramp duration will be slightly longer than the selected nominal wait time.

## Safety limitations

This is a digital controller prototype, not a safety-certified bias controller. Resetting or losing power to the ASIC does not guarantee that the external MCP4725 output returns to a safe negative Gate Bias. Add and validate an external fail-safe and the correct Gate/Drain power sequencing before connecting the GaN HEMT or applying RF power. Verify Gate voltage and Drain current on the actual analog board before device operation.

## Verification status

The supplied test is an RTL smoke test for top-level reset and idle pin behavior. It does not yet prove the full 30/60/120/180-second ramp sequence or all MCP4725 ACK/NACK and timeout cases. Those require dedicated I2C bus-model tests and simulation with shortened timing parameters before treating the design as validated.
