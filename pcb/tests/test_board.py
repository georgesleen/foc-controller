"""kitest verification suite for the whole board, pcb/src/foc-controller.kicad_sch.

Verifies every sheet together, with the MCU in reset:
- Each power source brings up the rails that it feeds
- The gate drives, the brake, the USB-PD switch and the CAN bus stay off
"""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "foc-controller.kicad_sch"

# Each power source, and the rails it must bring up. A rail at 0 V must stay off.
SOURCES: dict[str, tuple[dict[str, float], dict[str, float]]] = {
    "4S battery": (
        {"/VBAT": 16.8},
        {"/VBUS": 16.8, "/+5V": 5.0, "/+3.3V": 3.3, "/VLOGIC": 5.0, "/2.5V_REF": 2.5},
    ),
    "USB at 5 V": ({"/USB_VBUS": 5.0}, {"/VBUS": 0.0, "/+5V": 0.0, "/+3.3V": 3.3, "/VLOGIC": 4.6}),
    "USB at 20 V": ({"/USB_VBUS": 20.0}, {"/VBUS": 0.0, "/+5V": 0.0, "/+3.3V": 3.3, "/VLOGIC": 4.6}),
    "battery and USB": (
        {"/VBAT": 16.8, "/USB_VBUS": 5.0},
        {"/VBUS": 16.8, "/+5V": 5.0, "/+3.3V": 3.3, "/VLOGIC": 5.0, "/2.5V_REF": 2.5},
    ),
}
DVDD = "/MCU_RP2354B/DVDD"
# Highest logic low on a 3.3 V line.
LOGIC_LOW_MAX = 0.8
AO3400A_VTH_MAX = 1.45
# Highest recessive differential a CAN receiver must read as recessive.
CAN_RECESSIVE_MAX = 0.5


@pytest.fixture(scope="module")
def deck() -> str:
    nl = kitest.export_design(str(SCHEMATIC), include="all").netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


@pytest.fixture(scope="module", params=SOURCES)
def powered(
    request: pytest.FixtureRequest, deck: str
) -> tuple[kitest.OperatingPoint, Mapping[str, float]]:
    """The board on one power source, and the rails it must have."""
    sources, rails = SOURCES[request.param]
    supplies = [kitest.DcSupply(node, volts) for node, volts in {"/GND": 0.0, **sources}.items()]
    return kitest.Ngspice().run_op(deck, supplies), rails


def test_each_source_brings_up_its_rails(
    powered: tuple[kitest.OperatingPoint, Mapping[str, float]],
) -> None:
    point, rails = powered
    for rail, volts in rails.items():
        assert point.node(rail).near(volts, kitest.Tolerance.abs(0.1)), rail
    assert point.node(DVDD).near(1.1, kitest.Tolerance.percent(2.0))


def test_the_board_is_safe_while_the_mcu_is_in_reset(
    powered: tuple[kitest.OperatingPoint, Mapping[str, float]],
) -> None:
    point, _ = powered
    for node in ["/MCU_PWM_EN", "/BRAKE_FORCE", "/OCP_TEST_HI"]:
        assert point.node(node).volts() < LOGIC_LOW_MAX, node
    assert point.node("/~_PD_EN_").volts() > AO3400A_VTH_MAX
    differential = point.node("/CAN.H").volts() - point.node("/CAN.L").volts()
    assert abs(differential) < CAN_RECESSIVE_MAX
