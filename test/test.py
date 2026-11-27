# SPDX-License-Identifier: Apache-2.0
"""Basic smoke test for the Gate Bias Ramping controller.

Checks reset recovery and idle behavior for both RTL and Gate-Level simulation.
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

    # Hold reset low for 10 cycles to flush all gate-level flip-flops
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)

    # Release reset and allow outputs to settle
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    # Check active status outputs (bits [4:0]) are low in idle/wait state
    uo_str = str(dut.uo_out.value)
    assert uo_str[3:] == "00000", f"Expected lower 5 bits of uo_out to be 00000, got {uo_str}"

    # Check I2C open-drain output enables (bits [1:0]) are released (0)
    uio_oe_str = str(dut.uio_oe.value)
    assert uio_oe_str[6:] == "00", f"Expected I2C uio_oe[1:0] to be 00, got {uio_oe_str}"
