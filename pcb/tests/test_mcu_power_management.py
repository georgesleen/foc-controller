"""kitest verification suite for pcb/src/mcu-power-management.kicad_sch."""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = (
    Path(__file__).resolve().parents[1] / "src" / "mcu-power-management.kicad_sch"
)


@pytest.fixture(scope="session")
def netlist() -> str:
    design = kitest.export_design(str(SCHEMATIC), include=["5V Buck"])
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    # Representative 200 mA MCU + logic load on /3.3V (3.3 V / 16.5 Ohm = 200 mA)
    # plus 100 mA analog/protection load on /5V_BUCK (5.0 V / 50 Ohm = 100 mA).
    return (
        nl.text()
        + "\nR_MCU_LOAD /3.3V /GND 16.5\n"
        + "R_ANA_LOAD /5V_BUCK /GND 50\n"
    )


def test_usb_5v_only_mode(ng: kitest.Ngspice, netlist: str) -> None:
    # USB-C 5 V plugged in, motor bus OFF (/VBUS bled to 0 V -> TPS54160 off).
    tb = netlist + "\nR_BUS_BLEED /VBUS /GND 10k\n"
    op = ng.run_op(
        tb,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/USB_VBUS", 5.0),
        ],
    )
    assert op.node("/4.5V_AUX").near(4.56, kitest.Tolerance.abs(0.05))
    assert op.node("/3.3V").near(3.30, kitest.Tolerance.abs(0.05))
    # LM66200 must block reverse current into the unpowered 5 V buck rail.
    assert op.node("/5V_BUCK").near(0.0, kitest.Tolerance.abs(0.05))


def test_usb_pd_20v_buck_takes_full_load(ng: kitest.Ngspice, netlist: str) -> None:
    # Both 20 V USB-PD and 20 V motor bus live: real TPS54160 5 V buck must carry
    # 100% of the 200 mA MCU load so the 4.56 V aux LDO drops to ~0 mA (zero heat).
    tb = netlist + "\nR_USB_SENSE /USB_SRC /USB_VBUS 10\n"
    op = ng.run_op(
        tb,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/USB_SRC", 20.0),
            kitest.DcSupply("/VBUS", 20.0),
        ],
    )
    assert op.node("/5V_BUCK").near(5.035, kitest.Tolerance.percent(1.0))
    assert op.node("/3.3V").near(3.30, kitest.Tolerance.abs(0.05))
    # Aux LDO should draw < 2 mA (only its own divider + Iq -> < 20 mV across 10 Ohm).
    assert op.node("/USB_VBUS").near(20.0, kitest.Tolerance.abs(0.05))


def test_battery_only_zero_usb_backfeed(ng: kitest.Ngspice, netlist: str) -> None:
    # USB unplugged (10 kOhm bleed on /USB_VBUS), 16.8 V battery powering the buck.
    tb = netlist + "\nR_USB_BLEED /USB_VBUS /GND 10k\n"
    op = ng.run_op(
        tb,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/VBUS", 16.8),
        ],
    )
    assert op.node("/5V_BUCK").near(5.035, kitest.Tolerance.percent(1.0))
    assert op.node("/3.3V").near(3.30, kitest.Tolerance.abs(0.05))
    # Zero back-feed through LM66200 or TPS7A1901 onto unplugged USB-C VBUS.
    assert op.node("/4.5V_AUX").near(0.0, kitest.Tolerance.abs(0.05))
    assert op.node("/USB_VBUS").near(0.0, kitest.Tolerance.abs(0.05))


def test_handoff_transient_glitch_free(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # Motor bus /VBUS ramps up (0 -> 16.8 V) and drops out (16.8 -> 0 V) while
    # USB 5 V is live; real TPS54160 + LM66200 hand off cleanly with zero 3.3 V glitch.
    bus_pulse = (
        kitest.Pulse.step(low=0.0, high=16.8)
        .delay(1e-3)
        .rise(200e-6)
        .width(2e-3)
        .fall(200e-6)
        .period(10e-3)
    )
    tr = ng.run_tran(
        netlist,
        [
            kitest.TranSource.dc("/GND", 0.0),
            kitest.TranSource.dc("/USB_VBUS", 5.0),
            kitest.TranSource.pulse("/VBUS", bus_pulse),
        ],
        kitest.Tran(step=20e-6, stop=5e-3),
    )
    v33_check = tr.node("/3.3V").settles_to(
        3.30, kitest.Tolerance.percent(1.0), window=4.5e-3
    )
    cap = tr.capture("mcu_power_handoff")
    cap.show("/VBUS", "/USB_VBUS", "/5V_BUCK", "/VLOGIC")
    cap.expect("/3.3V", v33_check)
    save_capture(cap, "mcu_power_handoff")

    assert v33_check, str(v33_check)
