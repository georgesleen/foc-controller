"""kitest verification suite for pcb/src/mcu_io.kicad_sch.

Verifies the MCU IO sheet:
- VBUS and VBAT sense dividers (100k / 10k) stay inside the 3.3 V ADC range,
  with D17 blocking a reversed battery
- VBUS_SENSE anti-alias filter (100k || 10k with 10 nF, corner 1.75 kHz)
- FET and brake NTC dividers readable from -20 C to 120 C, with at least one
  ADC step per degree at the hot end, and an open or shorted thermistor
  reading outside that range
- RGB status LED supplied inside its range from VLOGIC, with the 3.3 V GPIO
  crossing its data input thresholds
- CAN transceiver loopback, and JP1 placing the 120 ohm termination
- JP3 selecting 3.3 V or 5 V for the encoder connector
- Qwiic pull-ups to 3.3 V, which cutting JP2 removes
- RC header pin 2 isolated from 5 V unless JP4 is bridged
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from pathlib import Path

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "mcu_io.kicad_sch"

RAILS = {"/GND": 0.0, "/3.3V": 3.3, "/5V": 5.0, "/VLOGIC": 5.0, "/VBUS": 20.0, "/VBAT": 16.8}
# MCU outputs into this sheet, at rest: CAN recessive, RC output and LED data low.
MCU_OUTPUTS = {"/CAN_TX": 3.3, "/RC_PWM": 0.0, "/RGB_LED": 0.0}
DRIVEN = {**RAILS, **MCU_OUTPUTS}
ADC_FULL_SCALE = 3.3
# Highest VBUS the HUSB238 can negotiate, plus the PD tolerance.
VBUS_MAX = 21.0
# A full 4S pack.
VBAT_MAX = 16.8
SENSE_RATIO = 10e3 / (100e3 + 10e3)
# ISO 11898-2 minimum dominant differential output into 60 ohm.
CAN_VOD_MIN = 1.5
# Highest recessive differential a receiver must read as recessive.
CAN_RECESSIVE_MAX = 0.5
# One step of the RP2350's 12-bit ADC on a 3.3 V reference.
ADC_STEP = 3.3 / 4096
# The NTC dividers: thermistor by sense net.
THERMISTORS = {"/TEMP_FET": "TH1", "/TEMP_BRAKE": "TH2"}
COLDEST_C = -20.0
HOTTEST_C = 120.0
# Divider voltages outside the working range, which firmware reads as a fault.
NTC_SHORTED_BELOW = 0.1
NTC_OPEN_ABOVE = 3.2
QWIIC_PULL_UP_OHMS = 5.1e3
# RC header pin 2.
RC_POWER_PIN = "Net-_J11-Pin_2_"
# A typical RC BEC output, set above the board's 5 V.
EXTERNAL_BEC = 6.0
# Highest current through an open jumper that still counts as no connection.
OPEN_LEAKAGE_MAX = 1e-6


@pytest.fixture(scope="module")
def design() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC))


def netlist(
    design: kitest.Design,
    positions: Mapping[str, str | kitest.Actuation] | None = None,
    temperatures: Mapping[str, float] | None = None,
    faults: Mapping[str, str] | None = None,
) -> str:
    nl = design.netlist(positions=positions, temperatures=temperatures, faults=faults)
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


# VLOGIC from the USB aux LDO at its worst-case low, and from the 5 V buck.
VLOGIC_LIMITS = [4.41, 5.0]
# XL-2020RGBC-WS2812B supply range and data input thresholds as fractions of VDD.
RGB_LED_VDD_MIN = 3.5
RGB_LED_VDD_MAX = 5.5
RGB_LED_VIH = 0.5
RGB_LED_VIL = 0.25
RGB_LED_DIN = "Net-_D16-DIN_"


@pytest.mark.parametrize("vlogic", VLOGIC_LIMITS)
def test_the_rgb_led_is_supplied_and_driven_inside_its_limits(
    ng: kitest.Ngspice, design: kitest.Design, vlogic: float
) -> None:
    high = op(ng, netlist(design), VLOGIC=vlogic, RGB_LED=3.3)
    vdd = high.node("/VLOGIC").volts()
    assert RGB_LED_VDD_MIN <= vdd <= RGB_LED_VDD_MAX
    assert high.node(RGB_LED_DIN).volts() > RGB_LED_VIH * vdd
    low = op(ng, netlist(design), VLOGIC=vlogic, RGB_LED=0.0)
    assert low.node(RGB_LED_DIN).volts() < RGB_LED_VIL * vdd


def can_bus(
    ng: kitest.Ngspice, design: kitest.Design, tx: float, terminated: bool
) -> kitest.OperatingPoint:
    """The bus with CAN_TX at `tx`, and JP1 bridged if `terminated`."""
    positions = {"JP1": "closed" if terminated else "open"}
    return op(ng, netlist(design, positions), CAN_TX=tx)


def differential(point: kitest.OperatingPoint) -> float:
    return point.node("/CANH").volts() - point.node("/CANL").volts()


def test_a_dominant_bit_loops_back_to_can_rx(ng: kitest.Ngspice, design: kitest.Design) -> None:
    dominant = can_bus(ng, design, tx=0.0, terminated=True)
    assert differential(dominant) > CAN_VOD_MIN
    assert dominant.node("/CAN_RX").near(0.0, kitest.Tolerance.abs(0.1))
    recessive = can_bus(ng, design, tx=3.3, terminated=True)
    assert abs(differential(recessive)) < CAN_RECESSIVE_MAX
    assert recessive.node("/CAN_RX").near(3.3, kitest.Tolerance.abs(0.1))


def test_jp1_places_the_120_ohm_termination_across_the_bus(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    open_bus = differential(can_bus(ng, design, tx=0.0, terminated=False))
    terminated = differential(can_bus(ng, design, tx=0.0, terminated=True))
    # 120 ohm loads the driver; the 25 kohm receiver inputs alone barely do.
    assert terminated < 0.9 * open_bus
    assert terminated > CAN_VOD_MIN


@pytest.mark.parametrize(("position", "volts"), [(None, 3.3), ("2-3", 5.0)])
def test_jp3_selects_the_encoder_supply(
    ng: kitest.Ngspice, design: kitest.Design, position: str | None, volts: float
) -> None:
    positions = {"JP3": position} if position else None
    point = op(ng, netlist(design, positions))
    assert point.node("Net-_J9-Pin_1_").near(volts, kitest.Tolerance.abs(0.01))


@pytest.mark.parametrize("node", ["/QWIIC_SDA", "/QWIIC_SCL"])
def test_qwiic_lines_idle_at_3_3_v(ng: kitest.Ngspice, design: kitest.Design, node: str) -> None:
    point = op(ng, netlist(design))
    assert point.node(node).near(3.3, kitest.Tolerance.abs(0.01))


@pytest.mark.parametrize(("position", "sunk"), [(None, 3.3 / QWIIC_PULL_UP_OHMS), ("open", 0.0)])
def test_cutting_jp2_removes_the_qwiic_pull_ups(
    ng: kitest.Ngspice, design: kitest.Design, position: str | None, sunk: float
) -> None:
    positions = {"JP2": position} if position else None
    # A Qwiic device holds SDA low.
    point = op(ng, netlist(design, positions), QWIIC_SDA=0.0)
    assert point.supply("/QWIIC_SDA").near(-sunk, kitest.Tolerance.abs(OPEN_LEAKAGE_MAX))


def test_rc_pin_2_does_not_meet_an_external_bec_by_default(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    supplies = [kitest.DcSupply(node, v) for node, v in DRIVEN.items()]
    point = ng.run_op(netlist(design), [*supplies, kitest.DcSupply(RC_POWER_PIN, EXTERNAL_BEC)])
    assert abs(point.supply(RC_POWER_PIN).amps()) < OPEN_LEAKAGE_MAX


def test_bridging_jp4_puts_5_v_on_rc_pin_2(ng: kitest.Ngspice, design: kitest.Design) -> None:
    point = op(ng, netlist(design, {"JP4": "closed"}))
    assert point.node(RC_POWER_PIN).near(5.0, kitest.Tolerance.abs(0.01))
