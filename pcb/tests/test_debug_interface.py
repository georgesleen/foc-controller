"""kitest verification suite for the PCB Debug Interface sheet, with the taps on their real nodes.

Verifies the debug slot with the input capacitance of a debug card on each channel:
- Every divided tap has one ratio from DC to 10 MHz
- Slot voltages stay inside the input range of the card at the highest battery voltage
- The taps do not raise the FET voltages at rated current, or move the slow nodes
- A card without power takes its mux supply from VREF, and does not trip the overcurrent comparators
"""

from __future__ import annotations

from pathlib import Path

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "foc-controller.kicad_sch"

# The slot channel of each divided node.
DIVIDED = {
    "/PHASE_A": "N1",
    "/PHASE_B": "N2",
    "/PHASE_C": "N3",
    "/GATE_LA": "N4",
    "/GATE_LB": "N5",
    "/GATE_LC": "N6",
    "/GATE_HA": "N7",
}
# The slot channel of each node behind one series resistor.
SERIES = {
    "/ISNS_A": "N8",
    "/ISNS_B": "N9",
    "/ISNS_C": "N10",
    "/VIN_DIV": "N11",
    "/V_HI": "N12",
    "/V_LO": "N13",
    "/~_COMP_TRIP_": "N14",
}
# The nets that the rest of the board drives.
BOARD = {
    "/GND": 0.0,
    "/VBAT": 0.0,
    "/USB_VBUS": 0.0,
    "/+3.3V": 3.3,
    "/RUN": 3.3,
    "/SWD.SWDIO": 3.3,
    "/SWD.SWCLK": 0.0,
    "/DBG_UART0.TX": 3.3,
    "/DBG_UART0.RX": 3.3,
    "/MCU_DBG_SYNC": 0.0,
    "/MCU_DBG_TRIG": 0.0,
}
# The nets that the current sense channels need.
SENSE = {"/+5V": 5.0, "/2.5V_REF": 2.5, "/PHASE_ADC.SCLK": 0.0, "/PHASE_ADC.~_CS_": 3.3}
DIVIDER_RATIO = 1 + 47 / 5.1
READING_ERROR_MAX = 0.1
# Input capacitance of one channel on a card with 16 channels and with 32 channels.
CARD_FARADS = {"16 channels": 31e-12, "32 channels": 45e-12}
CARD_INPUT_MAX = 5.0
# The most current that a card without power takes from VREF.
CARD_SUPPLY_AMPS = 50e-6
# A mux input above its supply by this voltage conducts to GND.
CLAMP_VOLTS = 0.5
CLAMP_OHMS = 5.0
ZERO_CURRENT_VOLTS = 2.5
# The overcurrent limit with a card without power in the slot, as a part of the limit with an empty slot.
LIMIT_SHARE_MIN = 0.6
LIMIT_SHARE_MAX = 1.1

VBUS_5S = 21.0
RATED_PEAK_AMPS = 30.0
# Inductance of the loop from the bus capacitors through one half-bridge, for a compact layout.
BUS_LOOP_HENRIES = 5e-9
BUS_LOOP_PINS = ("Q9.5", "R110.1")
# 80 % of the 40 V drain-source rating.
VDS_LIMIT = 32.0


def slot(channel: str) -> str:
    return f"/Debug_Interface/{channel}"


def card(farads: float) -> str:
    """The netlist lines of a debug card that loads every channel in use."""
    channels = [*DIVIDED.values(), *SERIES.values()]
    return "\n" + "".join(f"C_CARD_{c} {slot(c)} /GND {farads}\n" for c in channels)


@pytest.fixture(scope="module")
def taps() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC), include=["Debug Interface"])


@pytest.fixture(scope="module")
def power_stage() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC), include=["Phase Drives", "Debug Interface"])


@pytest.mark.parametrize("farads", CARD_FARADS.values(), ids=CARD_FARADS)
@pytest.mark.parametrize("node", DIVIDED)
def test_a_divided_tap_keeps_its_ratio_up_to_10_mhz(
    ng: kitest.Ngspice, taps: kitest.Design, node: str, farads: float
) -> None:
    spectra = ng.run_ac(
        taps.netlist().text() + card(farads),
        [*(kitest.AcSupply(name).magnitude(0.0) for name in [*BOARD, *SERIES]), kitest.AcSupply(node)],
        kitest.Ac(kitest.Sweep.Dec, points=10, fstart=1e2, fstop=1e7),
    )
    gains = [abs(value) for value in spectra.node(slot(DIVIDED[node])).values()]
    assert DIVIDER_RATIO * gains[0] == pytest.approx(1.0, rel=0.01)
    assert [DIVIDER_RATIO * gain for gain in gains] == pytest.approx([1.0] * len(gains), rel=READING_ERROR_MAX)


@pytest.mark.parametrize("node", SERIES)
def test_a_series_tap_reads_its_own_node(ng: kitest.Ngspice, taps: kitest.Design, node: str) -> None:
    levels = {**BOARD, **dict.fromkeys(SERIES, 0.0), node: 2.5}
    point = ng.run_op(
        taps.netlist().text() + card(CARD_FARADS["32 channels"]),
        [kitest.DcSupply(name, volts) for name, volts in levels.items()],
    )
    for name, channel in SERIES.items():
        assert point.node(slot(channel)).near(levels[name], kitest.Tolerance.abs(0.001)), name


@pytest.mark.parametrize("farads", CARD_FARADS.values(), ids=CARD_FARADS)
def test_the_taps_are_safe_for_the_fets_and_the_card_at_rated_current(
    ng: kitest.Ngspice, power_stage: kitest.Design, farads: float
) -> None:
    netlist = power_stage.netlist(connections={pin: "bus_a" for pin in BUS_LOOP_PINS}).text()
    testbench = f"""
L_LOOP /VBUS bus_a {BUS_LOOP_HENRIES}
I_LOAD /PHASE_A /GND DC {RATED_PEAK_AMPS}
V_LA /MCU_PHASE_PWM.LOW_A /GND PWL(0 3.3 1u 3.3 1.005u 0 1 0)
V_HA /MCU_PHASE_PWM.HIGH_A /GND PWL(0 0 1u 0 1.005u 3.3 3u 3.3 3.005u 0 1 0)
.options method=gear reltol=1e-4
"""
    levels = {**BOARD, **SENSE, "/VBUS": VBUS_5S, "/MCU_PWM_EN": 3.3, "/~_OCP_FAULT_": 3.3}
    levels |= {f"/MCU_PHASE_PWM.HIGH_{phase}": 0.0 for phase in "BC"}
    levels |= {f"/MCU_PHASE_PWM.LOW_{phase}": 3.3 for phase in "BC"}
    levels |= {node: 0.0 for node in SERIES if not node.startswith("/ISNS_")}
    tr = ng.run_tran(
        netlist + card(farads) + testbench,
        [kitest.TranSource.dc(node, volts) for node, volts in levels.items()],
        kitest.Tran(step=0.5e-9, stop=4e-6),
    )
    rise = tr.node("/PHASE_A").rises_through(VBUS_5S / 2, start=1e-6)
    tr.node("/PHASE_A").falls_through(VBUS_5S / 2, start=3e-6)
    assert rise < 2e-6

    for fet in ("xq12", "xq9"):
        drain_source = tr.between(f"{fet}.d_int", f"{fet}.s_int").stays_below(VDS_LIMIT)
        assert drain_source, f"{fet}: {drain_source}"
    for node, channel in DIVIDED.items():
        reading = tr.node(slot(channel)).stays_below(CARD_INPUT_MAX)
        assert reading, f"{node}: {reading}"


def test_a_card_without_power_does_not_trip_the_overcurrent_comparators(ng: kitest.Ngspice) -> None:
    netlist = kitest.export_design(str(SCHEMATIC), include=["Hardware OCP", "Debug Interface"]).netlist().text()
    supply = slot("DBG_VREF")
    unpowered_card = f"\nI_CARD {supply} /GND DC {CARD_SUPPLY_AMPS}\n" + "".join(
        f"B_CLAMP_{channel} {slot(channel)} /GND "
        f"I = max(V({slot(channel)}) - V({supply}) - {CLAMP_VOLTS}, 0) / {CLAMP_OHMS}\n"
        for channel in [*DIVIDED.values(), *SERIES.values()]
    )
    levels = {**BOARD, "/+5V": 5.0, "/OCP_RESET": 0.0, "/OCP_TEST_HI": 0.0, "/VIN_DIV": 0.0}
    # No phase current.
    levels |= {f"/ISNS_{phase}": ZERO_CURRENT_VOLTS for phase in "ABC"} | dict.fromkeys(DIVIDED, 0.0)
    sources = [kitest.DcSupply(node, volts) for node, volts in levels.items()]
    empty_slot, with_card = ng.run_op(netlist, sources), ng.run_op(netlist + unpowered_card, sources)
    assert with_card.node("/~_COMP_TRIP_").volts() > 3.0
    for node in ("/V_HI", "/V_LO"):
        empty_limit, card_limit = (
            abs(point.node(node).volts() - ZERO_CURRENT_VOLTS) for point in (empty_slot, with_card)
        )
        assert LIMIT_SHARE_MIN < card_limit / empty_limit < LIMIT_SHARE_MAX, (node, card_limit / empty_limit)
