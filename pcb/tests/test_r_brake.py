"""kitest verification suite for pcb/src/r_brake.kicad_sch."""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "r_brake.kicad_sch"


@pytest.fixture(scope="session")
def netlist() -> str:
    design = kitest.export_design(str(SCHEMATIC))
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
    sense_off = tr.node("/BRAKE_SENSE").settles_to(
        0.0, kitest.Tolerance.abs(0.1), window=100e-6
    )
    cap = tr.capture("r_brake_hysteresis")
    cap.expect("/BRAKE_SENSE", sense_off)
    save_capture(cap, "r_brake_hysteresis")

    assert sense_off, str(sense_off)

    vin_vals = tr.node("/VIN").values()
    sense_vals = tr.node("/BRAKE_SENSE").values()
    # Find rising trip (first index where BRAKE_SENSE crosses 1.25 V)
    on_idx = next(i for i, v in enumerate(sense_vals) if v >= 1.25)
    # Find falling release (first index after on_idx where BRAKE_SENSE drops below 1.25 V)
    off_idx = next(i for i in range(on_idx, len(sense_vals)) if sense_vals[i] < 1.25)
    v_on = vin_vals[on_idx]
    v_off = vin_vals[off_idx]
    hyst = v_on - v_off

    assert 22.5 <= v_on <= 23.1, f"expected V_ON ~22.80 V, got {v_on:.3f} V"
    assert 21.9 <= v_off <= 22.5, f"expected V_OFF ~22.20 V, got {v_off:.3f} V"
    assert 0.45 <= hyst <= 0.75, f"expected hysteresis ~0.60 V, got {hyst:.3f} V"
