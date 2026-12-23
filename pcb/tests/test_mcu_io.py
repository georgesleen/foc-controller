"""kitest verification suite for pcb/src/mcu_io.kicad_sch.

Verifies the MCU IO sheet:
- VBUS and VBAT sense dividers (100k / 10k) stay inside the 3.3 V ADC range,
  with D17 blocking a reversed battery
- VBUS_SENSE anti-alias filter (100k || 10k with 10 nF, corner 1.75 kHz)
- FET and brake NTC dividers readable from -20 C to 120 C, with at least one
  ADC step per degree at the hot end, and an open or shorted thermistor
  reading outside that range
- CAN transceiver loopback, and a recessive bus while the MCU is in reset
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from pathlib import Path

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "mcu_io.kicad_sch"

RAILS = {"/GND": 0.0, "/3.3V": 3.3, "/VBUS": 20.0, "/VBAT": 16.8}
# MCU outputs into this sheet, at rest: CAN recessive.
MCU_OUTPUTS = {"/CAN_TX": 3.3}
DRIVEN = {**RAILS, **MCU_OUTPUTS}
ADC_FULL_SCALE = 3.3
# Highest VBUS the HUSB238 can negotiate, plus the PD tolerance.
VBUS_MAX = 21.0
# A full 4S pack.
VBAT_MAX = 16.8
SENSE_RATIO = 10e3 / (100e3 + 10e3)
# ISO 11898-2 minimum dominant differential output.
CAN_VOD_MIN = 1.5
# Highest recessive differential a receiver must read as recessive.
CAN_RECESSIVE_MAX = 0.5
# Lowest voltage the SN65HVD230 D input reads as recessive.
CAN_D_VIH = 2.0
# Strongest RP2350 pad pull-down at 3.3 V, which every GPIO has in reset.
PAD_PULL_DOWN_OHMS = 36e3
# One step of the RP2350's 12-bit ADC on a 3.3 V reference.
ADC_STEP = 3.3 / 4096
# The NTC dividers: thermistor by sense net.
THERMISTORS = {"/TEMP_FET": "TH1", "/TEMP_BRAKE": "TH2"}
COLDEST_C = -20.0
HOTTEST_C = 120.0
# Divider voltages outside the working range, which firmware reads as a fault.
NTC_SHORTED_BELOW = 0.1
NTC_OPEN_ABOVE = 3.2


@pytest.fixture(scope="module")
def design() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC))


def netlist(
    design: kitest.Design,
    temperatures: Mapping[str, float] | None = None,
    faults: Mapping[str, str] | None = None,
) -> str:
    nl = design.netlist(temperatures=temperatures, faults=faults)
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


def op(
    ng: kitest.Ngspice,
    deck: str,
    **overrides: float,
) -> kitest.OperatingPoint:
    """Solve `deck` with the rails and MCU outputs driven, as `overrides` changes them."""
    volts = {**DRIVEN, **{f"/{node}": v for node, v in overrides.items()}}
    return ng.run_op(deck, [kitest.DcSupply(node, v) for node, v in volts.items()])


def test_vbus_sense_reads_the_divided_bus_inside_the_adc_range(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    point = op(ng, netlist(design), VBUS=VBUS_MAX)
    sense = point.node("/VBUS_SENSE")
    assert sense.near(VBUS_MAX * SENSE_RATIO, kitest.Tolerance.percent(1.0))
    assert sense.volts() < ADC_FULL_SCALE


def test_vbus_sense_filter_corner_is_near_1_75_khz(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    corner = 1 / (2 * math.pi * (100e3 * 10e3 / 110e3) * 10e-9)
    supplies = [
        kitest.AcSupply(node).bias(v).magnitude(1.0 if node == "/VBUS" else 0.0)
        for node, v in DRIVEN.items()
    ]
    spectra = ng.run_ac(
        netlist(design), supplies, kitest.Ac(kitest.Sweep.Dec, points=50, fstart=10.0, fstop=1e6)
    )
    response = spectra.node("/VBUS_SENSE")
    passband = 20 * math.log10(SENSE_RATIO)
    assert response.gain_db_at(10.0) == pytest.approx(passband, abs=0.05)
    assert response.gain_db_at(corner) == pytest.approx(passband - 3.01, abs=0.2)


def test_vbat_sense_reads_the_pack_through_its_diode(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    point = op(ng, netlist(design), VBAT=VBAT_MAX)
    sense = point.node("/VBAT_SENSE").volts()
    # One small-signal diode drop (0.4 V to 0.75 V at about 150 uA) below the ratio.
    assert (VBAT_MAX - 0.75) * SENSE_RATIO < sense < (VBAT_MAX - 0.4) * SENSE_RATIO
    assert sense < ADC_FULL_SCALE


def test_a_reversed_battery_never_drives_the_adc_negative(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    point = op(ng, netlist(design), VBAT=-VBAT_MAX)
    assert point.node("/VBAT_SENSE").near(0.0, kitest.Tolerance.abs(0.01))


def ntc_sense(ng: kitest.Ngspice, design: kitest.Design, node: str, celsius: float) -> float:
    """The `node` divider voltage with its thermistor at `celsius`."""
    deck = netlist(design, temperatures={THERMISTORS[node]: celsius})
    return op(ng, deck).node(node).volts()


@pytest.mark.parametrize("node", THERMISTORS)
def test_ntc_dividers_sit_at_mid_rail_at_25_c(
    ng: kitest.Ngspice, design: kitest.Design, node: str
) -> None:
    assert ntc_sense(ng, design, node, 25.0) == pytest.approx(3.3 / 2, abs=0.01)


@pytest.mark.parametrize("node", THERMISTORS)
def test_ntc_dividers_stay_inside_the_adc_range_and_fall_with_heat(
    ng: kitest.Ngspice, design: kitest.Design, node: str
) -> None:
    temperatures = [COLDEST_C, 0.0, 25.0, 60.0, 90.0, HOTTEST_C]
    volts = [ntc_sense(ng, design, node, celsius) for celsius in temperatures]
    assert all(hot < cold for cold, hot in zip(volts, volts[1:])), volts
    assert NTC_SHORTED_BELOW < volts[-1] and volts[0] < NTC_OPEN_ABOVE, volts


@pytest.mark.parametrize("node", THERMISTORS)
def test_ntc_dividers_resolve_a_degree_at_the_hot_end(
    ng: kitest.Ngspice, design: kitest.Design, node: str
) -> None:
    slope = ntc_sense(ng, design, node, HOTTEST_C - 1) - ntc_sense(ng, design, node, HOTTEST_C)
    assert slope > ADC_STEP, f"{slope * 1e3:.2f} mV per degree at {HOTTEST_C} C"


@pytest.mark.parametrize("node", THERMISTORS)
def test_an_open_thermistor_reads_above_the_working_range(
    ng: kitest.Ngspice, design: kitest.Design, node: str
) -> None:
    deck = netlist(design, faults={THERMISTORS[node]: "open"})
    assert op(ng, deck).node(node).volts() > NTC_OPEN_ABOVE


@pytest.mark.parametrize("node", THERMISTORS)
def test_a_shorted_thermistor_reads_below_the_working_range(
    ng: kitest.Ngspice, design: kitest.Design, node: str
) -> None:
    deck = netlist(design, faults={THERMISTORS[node]: "short"})
    assert op(ng, deck).node(node).volts() < NTC_SHORTED_BELOW


def can_bus(ng: kitest.Ngspice, design: kitest.Design, tx: float) -> kitest.OperatingPoint:
    """The unterminated bus with CAN_TX at `tx`."""
    return op(ng, netlist(design), CAN_TX=tx)


def differential(point: kitest.OperatingPoint) -> float:
    return point.node("/CAN.H").volts() - point.node("/CAN.L").volts()


def test_a_dominant_bit_loops_back_to_can_rx(ng: kitest.Ngspice, design: kitest.Design) -> None:
    dominant = can_bus(ng, design, tx=0.0)
    assert differential(dominant) > CAN_VOD_MIN
    assert dominant.node("/CAN_RX").near(0.0, kitest.Tolerance.abs(0.1))
    recessive = can_bus(ng, design, tx=3.3)
    assert abs(differential(recessive)) < CAN_RECESSIVE_MAX
    assert recessive.node("/CAN_RX").near(3.3, kitest.Tolerance.abs(0.1))


def test_the_bus_is_recessive_while_the_mcu_is_in_reset(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    deck = netlist(design) + f"\nR_PAD /CAN_TX /GND {PAD_PULL_DOWN_OHMS}\n"
    point = ng.run_op(deck, [kitest.DcSupply(node, v) for node, v in RAILS.items()])
    assert point.node("/CAN_TX").volts() > CAN_D_VIH
    assert abs(differential(point)) < CAN_RECESSIVE_MAX
