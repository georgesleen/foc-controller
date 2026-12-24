"""kitest verification suite for the overcurrent path across its three sheets.

Loads Phase Drives, Current Sense and Hardware OCP together, wired as on the root sheet:
- A shorted motor lead on any phase, in either direction, turns all six gates off and
  keeps them off while the MCU still commands PWM
- Rated peak current through switching edges does not trip the latch
- With parts at their limits, rated peak current stays inside the trip window and the
  end of the sensing range stays outside it
"""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "foc-controller.kicad_sch"
SHEETS = ["Phase Drives", "Current Sense", "Hardware OCP"]
PHASES = ["A", "B", "C"]

VBUS = 16.8
FIVE_VOLTS = 5.035
SUPPLIES = {
    "/GND": 0.0,
    "/VBAT": VBUS,
    "/VBUS": VBUS,
    "/USB_VBUS": 0.0,
    "/+5V": FIVE_VOLTS,
    "/+3.3V": 3.3,
    "/2.5V_REF": 2.5,
    "/OCP_TEST_HI": 0.0,
    "/PHASE_ADC.SCLK": 0.0,
    "/PHASE_ADC.~_CS_": 3.3,
}
RATED_PEAK_AMPS = 30.0
# Current that the sense amplifier can still report before its output reaches a rail.
SENSE_RANGE_AMPS = 46.0
NOMINAL_TRIP_AMPS = 36.5
SHUTOFF_LIMIT = 1e-6
GATE_OFF_VOLTS = 1.0

# The gate net of each FET, by side and phase.
GATE_NETS = {
    ("HIGH", "A"): "/Phase_Drives/GATE_HA",
    ("HIGH", "B"): "/Phase_Drives/GATE_HB",
    ("HIGH", "C"): "/Phase_Drives/GATE_HC",
    ("LOW", "A"): "/Phase_Drives/GATE_LA",
    ("LOW", "B"): "/Phase_Drives/GATE_LB",
    ("LOW", "C"): "/Phase_Drives/GATE_LC",
}
# The gate and source net of each FET, by the name of its gate-source voltage.
GATE_DRIVES = {
    f"/vgs_{side}_{phase}": (gate, f"/Phase_Drives/PHASE_{phase}" if side == "HIGH" else "/GND")
    for (side, phase), gate in GATE_NETS.items()
}
SWITCHING_OPTIONS = ".options method=gear reltol=1e-3 abstol=1e-10 vntol=1e-5"
# Clears the latch, which can start in either state.
ARM_LATCH = "V_RESET /OCP_RESET /GND PWL(0 0 0.5u 0 0.505u 3.3 1u 3.3 1.005u 0 1 0)"
ARMED = 1.1e-6

WINDING_HENRIES = 50e-6
WINDING_OHMS = 0.1

RESISTOR_TOLERANCE = 0.01
THRESHOLD_PARTS = {"R65": RESISTOR_TOLERANCE, "R66": RESISTOR_TOLERANCE, "R67": RESISTOR_TOLERANCE}
SHUNTS = {"R53": 0.01, "R57": 0.01, "R61": 0.01}
# The 5 V buck: its 2 % reference and its 1 % feedback divider.
FIVE_VOLTS_TOLERANCE = 0.037


@pytest.fixture(scope="module")
def design() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC), include=SHEETS)


@pytest.fixture(scope="module")
def netlist(design: kitest.Design) -> str:
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


def tran_sources(levels: dict[str, float]) -> list[kitest.TranSource]:
    return [kitest.TranSource.dc(node, volts) for node, volts in levels.items()]


@pytest.mark.parametrize("phase", PHASES)
@pytest.mark.parametrize(
    ("side", "short_to"),
    [("HIGH", "/GND"), ("LOW", "/VBUS")],
    ids=["short to ground", "short to bus"],
)
def test_a_shorted_motor_lead_turns_every_gate_off(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
    side: str,
    short_to: str,
    phase: str,
) -> None:
    turn_on = 2e-6
    other_side = "LOW" if side == "HIGH" else "HIGH"
    # The low side starts on, to charge the bootstrap capacitor before a high-side fault.
    other_volts = 3.3 if side == "HIGH" else 0.0
    # Positive amps is the direction that the fault drives.
    sign = 1.0 if side == "HIGH" else -1.0
    testbench = f"""
L_FAULT /Current_Sense/MOTOR_{phase} fault_1 1u
R_FAULT fault_1 fault_2 5m
V_FAULT fault_2 {short_to} DC 0
H_FAULT /fault_amps /GND V_FAULT {sign}
{ARM_LATCH}
V_ON /MCU_PHASE_PWM.{side}_{phase} /GND PWL(0 0 {turn_on} 0 {turn_on + 5e-9} 3.3 1 3.3)
V_OFF /MCU_PHASE_PWM.{other_side}_{phase} /GND PWL(0 {other_volts} 1.5u {other_volts} 1.505u 0 1 0)
{SWITCHING_OPTIONS}
"""
    idle = {f"/MCU_PHASE_PWM.{s}_{p}": 0.0 for s, p in GATE_NETS if p != phase}
    tr = ng.run_tran(
        netlist + testbench,
        tran_sources({**SUPPLIES, **idle, "/MCU_PWM_EN": 3.3}),
        kitest.Tran(step=5e-9, stop=12e-6),
    )
    amps = tr.node("/fault_amps")
    over = amps.rises_through(NOMINAL_TRIP_AMPS, start=turn_on)
    off = tr.between(*GATE_DRIVES[f"/vgs_{side}_{phase}"]).falls_through(GATE_OFF_VOLTS, start=over)

    checks = {"/~_OCP_FAULT_": tr.node("/~_OCP_FAULT_").stays_above(3.0, start=ARMED, end=over)}
    for drive, nets in GATE_DRIVES.items():
        checks[drive] = tr.between(*nets).stays_below(GATE_OFF_VOLTS, start=over + SHUTOFF_LIMIT)
    name = f"ocp_path_{side.lower()}_{phase.lower()}"
    cap = tr.capture(name)
    for drive, nets in GATE_DRIVES.items():
        cap.add_between(drive, *nets)
    cap.show(
        "/OCP_RESET",
        f"/MCU_PHASE_PWM.{side}_{phase}",
        f"/Current_Sense/ISNS_{phase}",
        "/Hardware_OCP/V_HI" if side == "HIGH" else "/Hardware_OCP/V_LO",
    )
    for node, check in checks.items():
        cap.expect(node, check)
    save_capture(cap, name)

    for node, check in checks.items():
        assert check, f"{node}: {check}"
    assert off - over < SHUTOFF_LIMIT, f"gate off {(off - over) * 1e9:.0f} ns after the trip current"
    # The shorted lead has only a diode drop across it once the FETs are off.
    assert amps.values()[-1] < max(amps.values())


def test_rated_peak_current_with_switching_edges_does_not_trip(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # All phases switch together, so the winding currents stay at the rated peak: out of A and
    # back through B and C. 200 kHz puts a full cycle in a short run.
    ramp_start, ramp_end = 1.2e-6, 6.2e-6
    currents = {"A": RATED_PEAK_AMPS, "B": -RATED_PEAK_AMPS / 2, "C": -RATED_PEAK_AMPS / 2}
    testbench = f"R_STAR star /GND 1meg\n{ARM_LATCH}\n{SWITCHING_OPTIONS}\n"
    for phase, amps in currents.items():
        # The back-EMF ramps the current to its value, then balances the winding resistance.
        ramp = -amps * WINDING_HENRIES / (ramp_end - ramp_start)
        hold = -amps * WINDING_OHMS
        testbench += (
            f"L_{phase} /Current_Sense/MOTOR_{phase} coil_{phase} {WINDING_HENRIES}\n"
            f"R_{phase} coil_{phase} emf_{phase} {WINDING_OHMS}\n"
            f"V_EMF_{phase} emf_{phase} star PWL(0 0 {ramp_start} 0 {ramp_start + 1e-8} {ramp} "
            f"{ramp_end} {ramp} {ramp_end + 1e-8} {hold} 1 {hold})\n"
            f"V_H{phase} /MCU_PHASE_PWM.HIGH_{phase} /GND PULSE(0 3.3 7u 5n 5n 2.5u 5u)\n"
            f"V_L{phase} /MCU_PHASE_PWM.LOW_{phase} /GND PULSE(3.3 0 7u 5n 5n 2.5u 5u)\n"
        )
    tr = ng.run_tran(
        netlist + "\n" + testbench,
        tran_sources({**SUPPLIES, "/MCU_PWM_EN": 3.3}),
        kitest.Tran(step=20e-9, stop=13e-6),
    )
    phase_a = tr.node("/Phase_Drives/PHASE_A")
    first_edge = phase_a.rises_through(VBUS / 2, start=ramp_end)
    phase_a.falls_through(VBUS / 2, start=first_edge)
    # 50 mV per amp from 2.5 V.
    rated_volts = 2.5 + 0.05 * RATED_PEAK_AMPS
    carried = tr.node("/Current_Sense/ISNS_A").stays_above(0.97 * rated_volts, start=first_edge)
    armed = tr.node("/~_OCP_FAULT_").stays_above(3.0, start=ARMED)
    cap = tr.capture("ocp_path_rated_current")
    cap.show("/Hardware_OCP/V_HI", "/Phase_Drives/PHASE_A", "/OCP_RESET")
    cap.expect("/Current_Sense/ISNS_A", carried)
    cap.expect("/~_OCP_FAULT_", armed)
    save_capture(cap, "ocp_path_rated_current")
    assert carried, str(carried)
    assert armed, str(armed)


@pytest.mark.parametrize("five_volts", [FIVE_VOLTS * (1 + s * FIVE_VOLTS_TOLERANCE) for s in (-1, 1)])
def test_the_trip_window_holds_with_parts_at_their_limits(
    ng: kitest.Ngspice, design: kitest.Design, five_volts: float
) -> None:
    levels = {**SUPPLIES, "/+5V": five_volts, "/MCU_PWM_EN": 0.0, "/OCP_RESET": 0.0}
    levels |= {f"/MCU_PHASE_PWM.{side}_{phase}": 0.0 for side, phase in GATE_NETS}
    # Hold each phase node, so the current through its shunt is the test's alone.
    levels |= {f"/Phase_Drives/PHASE_{phase}": VBUS / 2 for phase in PHASES}
    supplies = [kitest.DcSupply(node, volts) for node, volts in levels.items()]

    def sensed(netlist: str, amps: float) -> kitest.OperatingPoint:
        load = (
            f"\nI_A /Current_Sense/MOTOR_A /GND DC {amps}\n"
            f"I_B /Current_Sense/MOTOR_B /GND DC {-amps}\n"
            "I_C /Current_Sense/MOTOR_C /GND DC 0\n"
        )
        return ng.run_op(netlist + load, supplies)

    for corner in kitest.tolerance_corners(THRESHOLD_PARTS):
        for shunt in (-1, 1):
            shunts = {reference: shunt * limit for reference, limit in SHUNTS.items()}
            text = design.netlist(deviations={**corner, **shunts}).text()
            where = f"{corner} {shunts} at {five_volts:.3f} V"

            rated = sensed(text, RATED_PEAK_AMPS)
            high, low = (rated.node(f"/Hardware_OCP/V_{level}").volts() for level in ("HI", "LO"))
            assert rated.node("/Current_Sense/ISNS_A").volts() < high, where
            assert rated.node("/Current_Sense/ISNS_B").volts() > low, where

            limit = sensed(text, SENSE_RANGE_AMPS)
            assert limit.node("/Current_Sense/ISNS_A").volts() > high, where
            assert limit.node("/Current_Sense/ISNS_B").volts() < low, where
