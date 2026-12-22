"""kitest verification suite for pcb/src/mcu_rp2354b.kicad_sch.

Verifies the RP2354B core sheet, with the RP2354B on its pin-level stand-in
model (gs-kicad-lib spice-models/RP2354B.lib):
- Core regulator output on DVDD through L2
- VREG_AVDD supply filter (33 ohm and 4.7 uF, corner 1.03 kHz)
- RUN button resets the MCU and the RUN pull-up releases it
- BOOTSEL button pulls QSPI_SS low through 1k
- Crystal load network pulls the 12 MHz crystal by less than 30 ppm
"""

from __future__ import annotations

import cmath
import math
from collections.abc import Mapping
from pathlib import Path

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "mcu_rp2354b.kicad_sch"

RAILS = {"/GND": 0.0, "/3.3V": 3.3, "/5V": 5.0, "/VBUS": 20.0, "/VBAT": 16.8}
DVDD = 1.1
# RP2350 digital input thresholds on a 3.3 V IOVDD.
VIL = 0.8
VIH = 2.0
CRYSTAL_HZ = 12e6


@pytest.fixture(scope="module")
def design() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC))


def netlist(design: kitest.Design, positions: Mapping[str, str | kitest.Actuation] | None = None) -> str:
    nl = design.netlist(positions=positions)
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


def op(ng: kitest.Ngspice, deck: str) -> kitest.OperatingPoint:
    return ng.run_op(deck, [kitest.DcSupply(node, v) for node, v in RAILS.items()])


def test_core_regulator_holds_dvdd_at_1_1_v(ng: kitest.Ngspice, design: kitest.Design) -> None:
    point = op(ng, netlist(design))
    assert point.node("/DVDD").near(DVDD, kitest.Tolerance.percent(2.0))


def test_vreg_avdd_filter_passes_dc_and_corners_near_1_khz(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    point = op(ng, netlist(design))
    # 33 ohm carries only the regulator's analog supply current.
    assert point.node("/VREG_AVDD").near(3.3, kitest.Tolerance.abs(0.02))

    corner = 1 / (2 * math.pi * 33 * 4.7e-6)
    supplies = [
        kitest.AcSupply(node).bias(v).magnitude(1.0 if node == "/3.3V" else 0.0)
        for node, v in RAILS.items()
    ]
    spectra = ng.run_ac(
        netlist(design), supplies, kitest.Ac(kitest.Sweep.Dec, points=50, fstart=10.0, fstop=1e6)
    )
    response = spectra.node("/VREG_AVDD")
    assert response.gain_db_at(10.0) == pytest.approx(0.0, abs=0.05)
    assert response.gain_db_at(corner) == pytest.approx(-3.01, abs=0.3)
    assert response.gain_db_at(100 * corner) < -35.0


def test_run_idles_high_and_the_run_button_holds_reset(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    assert op(ng, netlist(design)).node("/RUN").volts() > VIH
    pressed = op(ng, netlist(design, {"SW2": "closed"}))
    assert pressed.node("/RUN").volts() < VIL


def test_a_run_press_resets_and_the_pull_up_releases_within_10_ms(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    press = kitest.Actuation.press(1e-3).then(2e-3, "open")
    deck = netlist(design, {"SW2": press})
    sources = [kitest.TranSource.dc(node, v) for node, v in RAILS.items()]
    run = ng.run_tran(deck, sources, kitest.Tran(step=1e-5, stop=15e-3)).node("/RUN")
    assert run.stays_above(VIH, end=0.99e-3)
    assert run.stays_below(VIL, start=1.01e-3, end=2e-3)
    assert run.stays_above(VIH, start=12e-3)


def test_bootsel_pulls_qspi_ss_low_only_while_pressed(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    assert op(ng, netlist(design)).node("/QSPI_SS").volts() > VIH
    pressed = op(ng, netlist(design, {"SW1": "closed"}))
    assert pressed.node("/QSPI_SS").volts() < VIL


def test_crystal_load_network_pulls_the_crystal_less_than_30_ppm(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    # The Pierce loop runs from XOUT through the 1k and the crystal to XIN; it
    # oscillates where that transfer reaches 180 degrees.
    supplies = [kitest.AcSupply(node).bias(v).magnitude(0.0) for node, v in RAILS.items()]
    supplies.append(kitest.AcSupply("/XOUT").magnitude(1.0))
    span = 100e-6 * CRYSTAL_HZ
    spectra = ng.run_ac(
        netlist(design),
        supplies,
        kitest.Ac(kitest.Sweep.Lin, points=4001, fstart=CRYSTAL_HZ - span, fstop=CRYSTAL_HZ + span),
    )
    response = spectra.node("/XIN")
    phases = [math.degrees(cmath.phase(value)) for value in response.values()]
    crossings = [
        frequency
        for frequency, before, after in zip(response.frequency()[1:], phases, phases[1:])
        if before < -90 and after > 90
    ]
    assert len(crossings) == 1, f"expected one oscillation point, found {crossings}"
    pull_ppm = (crossings[0] - CRYSTAL_HZ) / CRYSTAL_HZ * 1e6
    assert abs(pull_ppm) < 30, f"oscillates {pull_ppm:+.1f} ppm from 12 MHz"
