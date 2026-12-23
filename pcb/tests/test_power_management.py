"""kitest verification suite for pcb/src/power-management.kicad_sch."""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "power-management.kicad_sch"

# Strongest RP2350 pad pull-down at 3.3 V, which every GPIO has in reset.
PAD_PULL_DOWN_OHMS = 36e3
AO3400A_VTH_MAX = 1.45

# A load, so VBUS is well-defined when both switches are off.
BUS_LOAD = "\nR_BUS_LOAD /VBUS /GND 1k\n"

USB_DIVIDERS = {"R9": 0.01, "R10": 0.01, "R7": 0.01, "R8": 0.01}
BATTERY_DIVIDER = {"R1": 0.01, "R2": 0.01}
# Limits of each chip's threshold, as a fraction of the typical value that its model has.
EFUSE_THRESHOLD = (1.183 / 1.20, 1.223 / 1.20)
BATTERY_SWITCH_THRESHOLD_MIN = 0.932
FULL_5S_PACK = 21.0


@pytest.fixture(scope="session")
def design() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC))


@pytest.fixture(scope="session")
def netlist(design: kitest.Design) -> str:
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text() + BUS_LOAD


def _run_op(
    ng: kitest.Ngspice,
    netlist: str,
    *,
    vbat: float = 0.0,
    usb_vbus: float = 0.0,
    v33: float = 3.3,
    bat_dis: float | None = None,
    pd_dis: float | None = None,
) -> kitest.OperatingPoint:
    supplies = [
        kitest.DcSupply("/GND", 0.0),
        kitest.DcSupply("/VBAT", vbat),
        kitest.DcSupply("/USB_VBUS", usb_vbus),
        kitest.DcSupply("/3.3V", v33),
    ]
    if bat_dis is not None:
        supplies.append(kitest.DcSupply("/~_BAT_EN_", bat_dis))
    if pd_dis is not None:
        supplies.append(kitest.DcSupply("/~_PD_EN_", pd_dis))
    return ng.run_op(netlist, supplies)


# ---------------------------------------------------------------------------
# Battery switch (LM74502DDFR + 2x NTMFS5C430NLT1G)
# ---------------------------------------------------------------------------


def test_battery_4s_normal(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, vbat=16.8)
    assert op.node("/VBUS").near(16.8, kitest.Tolerance.abs(0.2))
    assert op.node("/BAT_PRES").near(6.5, kitest.Tolerance.abs(0.5))
    assert op.node("/PD_PG").near(0.0, kitest.Tolerance.abs(0.2))


def test_battery_reverse_polarity_blocked(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, vbat=-21.0)
    assert op.node("/VBUS").near(0.0, kitest.Tolerance.abs(0.1))
    # 1N4148WS must block -21 V from reaching BAT_PRES / AO3400A gate.
    assert op.node("/BAT_PRES").near(0.0, kitest.Tolerance.abs(0.1))


def test_battery_overvoltage_cutoff(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, vbat=29.0)
    assert op.node("/VBUS").near(0.0, kitest.Tolerance.abs(0.1))


def test_battery_uvlo_lockout(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, vbat=4.5)
    assert op.node("/VBUS").near(0.0, kitest.Tolerance.abs(0.1))


def test_battery_mcu_kill(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, vbat=16.8, bat_dis=3.3)
    assert op.node("/VBUS").near(0.0, kitest.Tolerance.abs(0.1))


# ---------------------------------------------------------------------------
# USB-PD eFuse (TPS259470ARPWR) & Hardware Battery-Priority Interlock
# ---------------------------------------------------------------------------


def test_usb_5v_laptop_locked_out(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, usb_vbus=5.0, pd_dis=0.0)
    assert op.node("/VBUS").near(0.0, kitest.Tolerance.abs(0.1))
    assert op.node("/PD_PG").near(0.0, kitest.Tolerance.abs(0.2))
    assert op.node("/~_PD_FAULT_").near(3.3, kitest.Tolerance.abs(0.2))


def test_usb_20v_pd_defaults_off_at_boot(ng: kitest.Ngspice, netlist: str) -> None:
    # MCU in reset: R19 beats the pad's pull-down and turns Q4 on -> eFuse held OFF.
    pad = f"\nR_PAD /~_PD_EN_ /GND {PAD_PULL_DOWN_OHMS}\n"
    op = _run_op(ng, netlist + pad, usb_vbus=20.0, pd_dis=None)
    assert op.node("/~_PD_EN_").volts() > AO3400A_VTH_MAX
    assert op.node("/VBUS").near(0.0, kitest.Tolerance.abs(0.1))
    assert op.node("/PD_PG").near(0.0, kitest.Tolerance.abs(0.2))


def test_usb_20v_pd_enabled(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, usb_vbus=20.0, pd_dis=0.0)
    assert op.node("/VBUS").near(20.0, kitest.Tolerance.abs(0.2))
    assert op.node("/PD_PG").near(3.3, kitest.Tolerance.abs(0.2))
    assert op.node("/~_PD_FAULT_").near(3.3, kitest.Tolerance.abs(0.2))


def test_usb_24v_ovlo_cutoff(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, usb_vbus=24.0, pd_dis=0.0)
    assert op.node("/VBUS").near(0.0, kitest.Tolerance.abs(0.1))
    assert op.node("/~_PD_FAULT_").near(0.0, kitest.Tolerance.abs(0.2))


def test_hardware_interlock_battery_priority(ng: kitest.Ngspice, netlist: str) -> None:
    # Even when MCU asserts ~PD_EN=0 and USB_VBUS=20 V, 16.8 V battery must win.
    op = _run_op(ng, netlist, vbat=16.8, usb_vbus=20.0, pd_dis=0.0)
    assert op.node("/VBUS").near(16.8, kitest.Tolerance.abs(0.2))
    assert op.node("/PD_PG").near(0.0, kitest.Tolerance.abs(0.2))
    assert op.node("/BAT_PRES").near(6.5, kitest.Tolerance.abs(0.5))


# ---------------------------------------------------------------------------
# Transient Startup & Soft-Start Tests
# ---------------------------------------------------------------------------


def test_battery_startup_transient(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    tr = ng.run_tran(
        netlist,
        [
            kitest.TranSource.dc("/GND", 0.0),
            kitest.TranSource.pulse(
                "/VBAT",
                kitest.Pulse.step(low=0.0, high=16.8).delay(1e-3).rise(100e-6),
            ),
            kitest.TranSource.dc("/USB_VBUS", 0.0),
            kitest.TranSource.dc("/3.3V", 3.3),
        ],
        kitest.Tran(step=100e-6, stop=60e-3),
    )
    vbus_check = tr.node("/VBUS").settles_to(
        16.8, kitest.Tolerance.percent(2.0), window=5e-3
    )
    overshoot_check = tr.node("/VBUS").overshoot_within(16.8, kitest.Tolerance.abs(0.5))
    cap = tr.capture("battery_4s_startup")
    cap.show("/VBAT", "Net-_Q2-G_")
    cap.expect("/VBUS", vbus_check)
    cap.expect("/VBUS", overshoot_check)
    save_capture(cap, "battery_4s_startup")

    assert vbus_check, str(vbus_check)
    assert overshoot_check, str(overshoot_check)


def test_usb_pd_startup_transient(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    tr = ng.run_tran(
        netlist,
        [
            kitest.TranSource.dc("/GND", 0.0),
            kitest.TranSource.dc("/VBAT", 0.0),
            kitest.TranSource.pulse(
                "/USB_VBUS",
                kitest.Pulse.step(low=0.0, high=20.0).delay(1e-3).rise(100e-6),
            ),
            kitest.TranSource.dc("/3.3V", 3.3),
            kitest.TranSource.dc("/~_PD_EN_", 0.0),
        ],
        kitest.Tran(step=200e-6, stop=130e-3),
    )
    vbus_check = tr.node("/VBUS").settles_to(
        20.0, kitest.Tolerance.percent(2.0), window=10e-3
    )
    pg_check = tr.node("/PD_PG").settles_to(
        3.3, kitest.Tolerance.percent(5.0), window=10e-3
    )
    cap = tr.capture("usb_pd_20v_startup")
    cap.show("/USB_VBUS", "Net-_U3-DVDT_")
    cap.expect("/VBUS", vbus_check)
    cap.expect("/PD_PG", pg_check)
    save_capture(cap, "usb_pd_20v_startup")

    assert vbus_check, str(vbus_check)
    assert pg_check, str(pg_check)
    # Soft-start check: with C_dVdT = 10 nF (0.20 V/ms), VBUS should ramp
    # smoothly over ~100 ms (10% -> 90% in ~80 ms) rather than slamming on.
    vbus = tr.node("/VBUS")
    t10 = next(t for t, v in zip(vbus.time(), vbus.values()) if v >= 2.0)
    t90 = next(t for t, v in zip(vbus.time(), vbus.values()) if v >= 18.0)
    rise_time = t90 - t10
    assert 60e-3 <= rise_time <= 100e-3, f"unexpected soft-start rise time: {rise_time*1e3:.1f} ms"


# ---------------------------------------------------------------------------
# Lockout windows with parts at their limits
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("corner", list(kitest.tolerance_corners(USB_DIVIDERS)), ids=str)
def test_the_usb_window_holds_with_parts_at_their_limits(
    ng: kitest.Ngspice, design: kitest.Design, corner: dict[str, float]
) -> None:
    text = design.netlist(deviations=corner).text() + BUS_LOAD
    low, high = EFUSE_THRESHOLD
    # A threshold that is off by a fraction acts as an input that is off by its inverse.
    # 5 V +10 % stays out, 9 V -5 % and 20 V +5 % pass, and 23 V, the eFuse's limit, stays out.
    for usb_vbus, threshold, passes in [(5.5, low, False), (8.55, high, True), (21.0, low, True), (23.0, high, False)]:
        vin = usb_vbus / threshold
        vbus = _run_op(ng, text, usb_vbus=vin, pd_dis=0.0).node("/VBUS")
        assert vbus.near(vin if passes else 0.0, kitest.Tolerance.abs(0.2)), usb_vbus


@pytest.mark.parametrize("corner", list(kitest.tolerance_corners(BATTERY_DIVIDER)), ids=str)
def test_a_full_pack_never_trips_the_battery_cutoff(
    ng: kitest.Ngspice, design: kitest.Design, corner: dict[str, float]
) -> None:
    text = design.netlist(deviations=corner).text() + BUS_LOAD
    vbat = FULL_5S_PACK / BATTERY_SWITCH_THRESHOLD_MIN
    assert _run_op(ng, text, vbat=vbat).node("/VBUS").near(vbat, kitest.Tolerance.abs(0.2))
