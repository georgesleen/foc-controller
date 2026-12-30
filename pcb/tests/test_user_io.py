"""kitest verification suite for pcb/src/user_io.kicad_sch.

Verifies the User IO sheet:
- SW1 and SW2 pull QSPI_SS and RUN below the MCU's input low threshold
- RGB status LED supplied inside its range from VLOGIC, with the 3.3 V GPIO
  crossing its data input thresholds
- Battery, OCP and USB-PD LEDs light on their own signal only
- CAN transceiver loopback, and a recessive bus while the MCU is in reset
- JP1 placing the 120 ohm CAN termination
- JP3 selecting 3.3 V or 5 V for the encoder connector
- Qwiic pull-ups to 3.3 V, which cutting JP2 removes
- A series resistor on every encoder and comms signal limits the current when
  a wrong cable makes two outputs drive one line
- JP4 leaving the comms connector supply pin open, or selecting 3.3 V or 5 V
"""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "user_io.kicad_sch"

RAILS = {"/GND": 0.0, "/3.3V": 3.3, "/5V": 5.0, "/VLOGIC": 5.0}
# Signals into this sheet with every LED off and every bus idle.
IDLE = {
    "/BAT_LED": 0.0,
    "/OCP_LED": 0.0,
    "/~_PD_FAULT_": 3.3,
    "/PD_PG": 0.0,
    "/RGB_LED": 0.0,
    "/CAN.TX": 3.3,
    "/SWD.SWCLK": 3.3,
    "/SWD.SWDIO": 3.3,
    "/DBG_UART0.TX": 3.3,
    "/DBG_UART0.RX": 3.3,
    **{f"/{port}.{line}": 0.0 for port in ["ENC_SPI1", "COMMS"] for line in ["CS", "SCK", "MISO", "MOSI"]},
}
DRIVEN = {**RAILS, **IDLE}
# RP2350 digital input low threshold on a 3.3 V IOVDD.
VIL = 0.8
# Strongest RP2350 pad pull-up at 3.3 V, which a pressed button must beat.
PAD_PULL_UP_OHMS = 32e3
QWIIC_PULL_UP_OHMS = 5.1e3
CAN_TERMINATION_OHMS = 120.0
# ISO 11898-2 minimum dominant differential output.
CAN_VOD_MIN = 1.5
# Highest recessive differential a receiver must read as recessive.
CAN_RECESSIVE_MAX = 0.5
# Lowest voltage the SN65HVD230 D input reads as recessive.
CAN_D_VIH = 2.0
# Strongest RP2350 pad pull-down at 3.3 V, which every GPIO has in reset.
PAD_PULL_DOWN_OHMS = 36e3
PORT_SERIES_OHMS = 100.0
# Connector and pin of each multi-mode port signal.
PORT_PINS = {
    "/ENC_SPI1.CS": "J9-Pin_2",
    "/ENC_SPI1.SCK": "J9-Pin_3",
    "/ENC_SPI1.MISO": "J9-Pin_4",
    "/ENC_SPI1.MOSI": "J9-Pin_5",
    "/COMMS.CS": "J10-Pin_1",
    "/COMMS.SCK": "J10-Pin_2",
    "/COMMS.MISO": "J10-Pin_3",
    "/COMMS.MOSI": "J10-Pin_4",
}
# Comms connector pin 5.
COMMS_POWER_PIN = "/COMMS_VCC"
# A typical RC BEC output, set above the board's 5 V.
EXTERNAL_BEC = 6.0
# Highest current through an open jumper or a dark LED that still counts as none.
LEAKAGE_MAX = 1e-6
# Lowest current that lights an indicator LED visibly.
LED_ON_MIN = 0.1e-3


@pytest.fixture(scope="module")
def design() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC))


def netlist(
    design: kitest.Design, positions: Mapping[str, str | kitest.Actuation] | None = None
) -> str:
    nl = design.netlist(positions=positions)
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


def op(
    ng: kitest.Ngspice, deck: str, overrides: Mapping[str, float] | None = None
) -> kitest.OperatingPoint:
    """Solve `deck` at idle, with the node voltages in `overrides` changed or added."""
    volts = {**DRIVEN, **(overrides or {})}
    return ng.run_op(deck, [kitest.DcSupply(node, v) for node, v in volts.items()])


@pytest.mark.parametrize(("switch", "node"), [("SW1", "/QSPI_SS"), ("SW2", "/RUN")])
def test_each_button_pulls_its_own_line_low(
    ng: kitest.Ngspice, design: kitest.Design, switch: str, node: str
) -> None:
    pads = (
        f"\nR_PAD_SS /3.3V /QSPI_SS {PAD_PULL_UP_OHMS}"
        f"\nR_PAD_RUN /3.3V /RUN {PAD_PULL_UP_OHMS}\n"
    )
    released = op(ng, netlist(design) + pads)
    pressed = op(ng, netlist(design, {switch: "closed"}) + pads)
    for line in ["/QSPI_SS", "/RUN"]:
        assert released.node(line).near(3.3, kitest.Tolerance.abs(0.01))
        if line == node:
            assert pressed.node(line).volts() < VIL
        else:
            assert pressed.node(line).near(3.3, kitest.Tolerance.abs(0.01))


# VLOGIC from the USB aux LDO at its worst-case low, and from the 5 V buck.
VLOGIC_LIMITS = [4.41, 5.0]
# XL-2020RGBC-WS2812B supply range and data input thresholds as fractions of VDD.
RGB_LED_VDD_MIN = 3.5
RGB_LED_VDD_MAX = 5.5
RGB_LED_VIH = 0.5
RGB_LED_VIL = 0.25
RGB_LED_DIN = "/RGB_DIN"


@pytest.mark.parametrize("vlogic", VLOGIC_LIMITS)
def test_the_rgb_led_is_supplied_and_driven_inside_its_limits(
    ng: kitest.Ngspice, design: kitest.Design, vlogic: float
) -> None:
    high = op(ng, netlist(design), {"/VLOGIC": vlogic, "/RGB_LED": 3.3})
    vdd = high.node("/VLOGIC").volts()
    assert RGB_LED_VDD_MIN <= vdd <= RGB_LED_VDD_MAX
    assert high.node(RGB_LED_DIN).volts() > RGB_LED_VIH * vdd
    low = op(ng, netlist(design), {"/VLOGIC": vlogic, "/RGB_LED": 0.0})
    assert low.node(RGB_LED_DIN).volts() < RGB_LED_VIL * vdd


# Each indicator: its signal, the voltage that lights it, and its series resistor
# with the net on the resistor's far side from the supply or signal.
INDICATORS = {
    "D2 battery at 4S full": ("/BAT_LED", 16.2, "/BAT_LED_K", 0.0, 51e3),
    "D2 battery at 4S empty": ("/BAT_LED", 11.4, "/BAT_LED_K", 0.0, 51e3),
    "D14 OCP tripped": ("/OCP_LED", 3.3, "/OCP_LED_A", 3.3, 5.1e3),
    "D3 USB-PD fault": ("/~_PD_FAULT_", 0.0, "/PD_FAULT_LED_A", 3.3, 5.1e3),
    "D4 USB-PD power good": ("/PD_PG", 3.3, "/PD_PG_LED_A", 3.3, 5.1e3),
}


@pytest.mark.parametrize("indicator", INDICATORS)
def test_each_indicator_lights_on_its_signal_only(
    ng: kitest.Ngspice, design: kitest.Design, indicator: str
) -> None:
    signal, lit_volts, node, far_volts, ohms = INDICATORS[indicator]
    dark = op(ng, netlist(design))
    lit = op(ng, netlist(design), {signal: lit_volts})
    dark_far = IDLE["/OCP_LED"] if signal == "/OCP_LED" else far_volts
    assert abs(dark.node(node).volts() - dark_far) / ohms < LEAKAGE_MAX
    assert abs(lit.node(node).volts() - far_volts) / ohms > LED_ON_MIN


def can_bus(ng: kitest.Ngspice, design: kitest.Design, tx: float) -> kitest.OperatingPoint:
    """The unterminated bus with CAN.TX at `tx`."""
    return op(ng, netlist(design), {"/CAN.TX": tx})


def differential(point: kitest.OperatingPoint) -> float:
    return point.between("/CAN+", "/CAN-").volts()


def test_a_dominant_bit_loops_back_to_can_rx(ng: kitest.Ngspice, design: kitest.Design) -> None:
    dominant = can_bus(ng, design, tx=0.0)
    assert differential(dominant) > CAN_VOD_MIN
    assert dominant.node("/CAN.RX").near(0.0, kitest.Tolerance.abs(0.1))
    recessive = can_bus(ng, design, tx=3.3)
    assert abs(differential(recessive)) < CAN_RECESSIVE_MAX
    assert recessive.node("/CAN.RX").near(3.3, kitest.Tolerance.abs(0.1))


def test_the_bus_is_recessive_while_the_mcu_is_in_reset(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    deck = netlist(design) + f"\nR_PAD /CAN.TX /GND {PAD_PULL_DOWN_OHMS}\n"
    driven = {node: v for node, v in DRIVEN.items() if node != "/CAN.TX"}
    point = ng.run_op(deck, [kitest.DcSupply(node, v) for node, v in driven.items()])
    assert point.node("/CAN.TX").volts() > CAN_D_VIH
    assert abs(differential(point)) < CAN_RECESSIVE_MAX


def test_jp1_places_the_120_ohm_termination_across_the_bus(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    bus = {"/CAN+": 3.0, "/CAN-": 1.0}
    expected = (bus["/CAN+"] - bus["/CAN-"]) / CAN_TERMINATION_OHMS
    # The recessive transceiver loads the bus through its input resistance.
    unterminated = op(ng, netlist(design), bus).supply("/CAN+").amps()
    assert abs(unterminated) < 0.05 * expected
    terminated = op(ng, netlist(design, {"JP1": "closed"}), bus).supply("/CAN+").amps()
    assert terminated - unterminated == pytest.approx(expected, rel=0.01)


@pytest.mark.parametrize(("position", "volts"), [(None, 3.3), ("2-3", 5.0)])
def test_jp3_selects_the_encoder_supply(
    ng: kitest.Ngspice, design: kitest.Design, position: str | None, volts: float
) -> None:
    positions = {"JP3": position} if position else None
    point = op(ng, netlist(design, positions))
    assert point.node("/ENC_VCC").near(volts, kitest.Tolerance.abs(0.01))


@pytest.mark.parametrize("node", ["/QWIIC_I2C1.SDA", "/QWIIC_I2C1.SCL"])
def test_qwiic_lines_idle_at_3_3_v(ng: kitest.Ngspice, design: kitest.Design, node: str) -> None:
    assert op(ng, netlist(design)).node(node).near(3.3, kitest.Tolerance.abs(0.01))


@pytest.mark.parametrize("node", ["/QWIIC_I2C1.SDA", "/QWIIC_I2C1.SCL"])
@pytest.mark.parametrize(("position", "sunk"), [(None, 3.3 / QWIIC_PULL_UP_OHMS), ("open", 0.0)])
def test_cutting_jp2_removes_the_qwiic_pull_ups(
    ng: kitest.Ngspice, design: kitest.Design, node: str, position: str | None, sunk: float
) -> None:
    positions = {"JP2": position} if position else None
    # A Qwiic device holds both lines low.
    held = {"/QWIIC_I2C1.SDA": 0.0, "/QWIIC_I2C1.SCL": 0.0}
    point = op(ng, netlist(design, positions), held)
    assert point.supply(node).near(-sunk, kitest.Tolerance.abs(LEAKAGE_MAX))


def test_the_comms_supply_pin_does_not_meet_an_external_bec_by_default(
    ng: kitest.Ngspice, design: kitest.Design
) -> None:
    point = op(ng, netlist(design), {COMMS_POWER_PIN: EXTERNAL_BEC})
    assert abs(point.supply(COMMS_POWER_PIN).amps()) < LEAKAGE_MAX


@pytest.mark.parametrize(("position", "volts"), [("1-2", 3.3), ("2-3", 5.0)])
def test_jp4_selects_the_comms_supply(
    ng: kitest.Ngspice, design: kitest.Design, position: str, volts: float
) -> None:
    point = op(ng, netlist(design, {"JP4": position}))
    assert point.node(COMMS_POWER_PIN).near(volts, kitest.Tolerance.abs(0.01))


@pytest.mark.parametrize("signal", PORT_PINS)
def test_each_port_signal_limits_the_current_of_two_fighting_outputs(
    ng: kitest.Ngspice, design: kitest.Design, signal: str
) -> None:
    # The MCU drives high while the cable drives the same line low.
    pin = f"Net-_{PORT_PINS[signal]}_"
    point = op(ng, netlist(design), {signal: 3.3, pin: 0.0})
    assert point.supply(signal).near(3.3 / PORT_SERIES_OHMS, kitest.Tolerance.percent(1.0))
