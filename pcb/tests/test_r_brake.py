"""kitest verification suite for pcb/src/r_brake.kicad_sch."""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "r_brake.kicad_sch"

FULL_5S_PACK = 21.0
# Lowest bus voltage at which the battery switch can cut off.
BATTERY_CUTOFF_MIN = 23.56
DIVIDER = {"R20": 0.01, "R21": 0.01, "R23": 0.01}
# TLV3201 input offset and REF3425 accuracy, as a fraction of the 2.5 V threshold.
COMPARATOR_ERROR = 0.0025


@pytest.fixture(scope="session")
def design() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC))


@pytest.fixture(scope="session")
def netlist(design: kitest.Design) -> str:
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


def _run_op(
    ng: kitest.Ngspice,
    netlist: str,
    *,
    vin: float,
    v5: float = 5.0,
    vref: float = 2.5,
    brake_force: float | None = None,
) -> kitest.OperatingPoint:
    supplies = [
        kitest.DcSupply("/GND", 0.0),
        kitest.DcSupply("/VIN", vin),
        kitest.DcSupply("/5V", v5),
        kitest.DcSupply("/2.5V_REF", vref),
    ]
    if brake_force is not None:
        supplies.append(kitest.DcSupply("/BRAKE_FORCE", brake_force))
    return ng.run_op(netlist, supplies)


def test_normal_5s_bus_off(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, vin=21.0, brake_force=0.0)
    assert op.node("/BRAKE_SENSE").near(0.0, kitest.Tolerance.abs(0.1))


def test_overvoltage_trips_on(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, vin=23.5, brake_force=0.0)
    assert op.node("/BRAKE_SENSE").near(2.5, kitest.Tolerance.abs(0.2))


def test_brake_force_overrides_normal_bus(ng: kitest.Ngspice, netlist: str) -> None:
    op = _run_op(ng, netlist, vin=16.8, brake_force=3.3)
    assert op.node("/BRAKE_SENSE").near(2.5, kitest.Tolerance.abs(0.2))


def test_brake_force_defaults_off_when_floating(ng: kitest.Ngspice, netlist: str) -> None:
    # /BRAKE_FORCE left Hi-Z -> gate pull-down keeps Q8 OFF -> chopper stays OFF.
    op = _run_op(ng, netlist, vin=16.8, brake_force=None)
    assert op.node("/BRAKE_SENSE").near(0.0, kitest.Tolerance.abs(0.1))


def test_hysteresis_thresholds_transient(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # Ramp /VIN 20 V -> 24 V -> 20 V to measure exact ON and OFF hysteresis thresholds.
    ramp = (
        kitest.Pulse.step(low=20.0, high=24.0)
        .delay(100e-6)
        .rise(1e-3)
        .width(200e-6)
        .fall(1e-3)
        .period(10e-3)
    )
    tr = ng.run_tran(
        netlist,
        [
            kitest.TranSource.dc("/GND", 0.0),
            kitest.TranSource.pulse("/VIN", ramp),
            kitest.TranSource.dc("/5V", 5.0),
            kitest.TranSource.dc("/2.5V_REF", 2.5),
            kitest.TranSource.dc("/BRAKE_FORCE", 0.0),
        ],
        kitest.Tran(step=5e-6, stop=2.5e-3),
    )
    vin, sense = tr.node("/VIN"), tr.node("/BRAKE_SENSE")
    peak = 1.2e-3
    checks = [
        # Off until the bus is above 22.5 V, on by 23.1 V.
        sense.stays_below(0.1, end=vin.rises_through(22.5)),
        # On until the bus is back below 22.5 V, off by 21.9 V.
        sense.stays_above(2.0, start=vin.rises_through(23.1), end=vin.falls_through(22.5, start=peak)),
        sense.stays_below(0.1, start=vin.falls_through(21.9, start=peak)),
    ]
    cap = tr.capture("r_brake_hysteresis")
    # The comparator's input and its reference, then the switch node.
    cap.show("/VIN", "Net-_U1-IN+_", "/2.5V_REF", "/BRAKE_SW")
    for check in checks:
        cap.expect("/BRAKE_SENSE", check)
    save_capture(cap, "r_brake_hysteresis")

    for check in checks:
        assert check, str(check)
    t_on = sense.rises_through(1.25)
    v_on = 20.0 + 4.0 * (t_on - 100e-6) / 1e-3
    t_off = sense.falls_through(1.25, start=t_on)
    v_off = 24.0 - 4.0 * (t_off - 1.3e-3) / 1e-3
    hyst = v_on - v_off
    assert 0.45 <= hyst <= 0.75, f"expected hysteresis ~0.60 V, got {hyst:.3f} V"


@pytest.mark.parametrize("corner", list(kitest.tolerance_corners(DIVIDER)), ids=str)
def test_the_chopper_window_holds_with_parts_at_their_limits(
    ng: kitest.Ngspice, design: kitest.Design, corner: dict[str, float]
) -> None:
    text = design.netlist(deviations=corner).text()
    # A comparator error moves the trip voltage by the same fraction as the bus.
    full = _run_op(ng, text, vin=FULL_5S_PACK * (1 + COMPARATOR_ERROR), brake_force=0.0)
    assert full.node("/BRAKE_SENSE").near(0.0, kitest.Tolerance.abs(0.1))
    high = _run_op(ng, text, vin=BATTERY_CUTOFF_MIN * (1 - COMPARATOR_ERROR), brake_force=0.0)
    assert high.node("/BRAKE_SENSE").near(2.5, kitest.Tolerance.abs(0.2))
