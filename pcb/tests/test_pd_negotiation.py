"""kitest verification suite for pcb/src/pd_negotiation.kicad_sch."""

from __future__ import annotations

from pathlib import Path

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "pd_negotiation.kicad_sch"


@pytest.fixture(scope="session")
def netlist() -> str:
    design = kitest.export_design(str(SCHEMATIC))
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


def test_cc_rd_pulldowns_present_on_both_orientations(
    ng: kitest.Ngspice, netlist: str
) -> None:
    # USB-C source advertises 5 V / 500 mA via 56 kOhm Rp to 5 V on CC1,
    # and 5 V / 3 A via 10 kOhm Rp to 5 V on CC2. Verify HUSB238 presents
    # 5.1 kOhm Rd on both pins:
    #   CC1: 5.0 * 5.1 / (56 + 5.1) = 0.417 V
    #   CC2: 5.0 * 5.1 / (10 + 5.1) = 1.689 V
    tb = (
        netlist
        + "\nR_RP_CC1 /SRC_5V /CC1 56k\n"
        + "R_RP_CC2 /SRC_5V /CC2 10k\n"
    )
    op = ng.run_op(
        tb,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/VIN", 5.0),
            kitest.DcSupply("/SRC_5V", 5.0),
            kitest.DcSupply("/3.3V", 3.3),
        ],
    )
    assert op.node("/CC1").near(0.417, kitest.Tolerance.abs(0.02))
    assert op.node("/CC2").near(1.689, kitest.Tolerance.abs(0.05))


def test_i2c_idles_high_on_the_sheet_pull_ups(ng: kitest.Ngspice, netlist: str) -> None:
    op = ng.run_op(
        netlist,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/VIN", 5.0),
            kitest.DcSupply("/3.3V", 3.3),
        ],
    )
    assert op.node("/I2C.SDA").near(3.3, kitest.Tolerance.abs(0.05))
    assert op.node("/I2C.SCL").near(3.3, kitest.Tolerance.abs(0.05))


def test_vin_quiescent_draw_at_20v_pd(ng: kitest.Ngspice, netlist: str) -> None:
    # Measure HUSB238 VIN quiescent current across a 1 kOhm sense resistor at 20 V:
    # ~100 uA -> ~0.10 V drop -> /VIN ~ 19.90 V.
    tb = netlist + "\nR_SENSE /VBUS_20V /VIN 1k\n"
    op = ng.run_op(
        tb,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/VBUS_20V", 20.0),
            kitest.DcSupply("/3.3V", 3.3),
        ],
    )
    assert op.node("/VIN").near(19.90, kitest.Tolerance.abs(0.05))
