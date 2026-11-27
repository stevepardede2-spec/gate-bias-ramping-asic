# SPDX-License-Identifier: Apache-2.0
"""Basic smoke test for the Gate Bias Ramping controller.

This deliberately checks reset/idle behavior only. Full ramp and I2C
slave-model verification is a separate next step.
"""
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


@cocotb.test()
async def test_reset_and_idle(dut):
    clock = Clock(dut.clk, 20, unit="ns")  # 50 MHz
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    # Model an idle I2C bus pulled high.
    dut.uio_in.value = 0b00000011
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)

    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_oe.value) == 0

    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    # In the initial power-up wait, no DAC transfer or ramp should be active.
    out_value = int(dut.uo_out.value)
    assert (out_value & 0b00011111) == 0
    assert (int(dut.uio_oe.value) & 0b00000011) == 0
