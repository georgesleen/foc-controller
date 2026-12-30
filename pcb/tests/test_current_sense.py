"""kitest verification suite for the current sense channel of each Phase sheet.

Verifies the 3-channel inline phase current sensing chain:
- 3x 1 mOhm shunts (LR2512-23R001F4) in series from PHASE_x -> MOTOR_x
- 3x INA241A3IDDFR (50 V/V, 1.1 MHz, 2.500 V bidirectional ref, pin 4 NC tied to GND)
- Direct 1.1 MHz ISNS_x tap for <1 us OCP comparators
- 10R / 3.3 nF SAR charge-bucket RC filter (f_c = 4.8 MHz) into CI7476 ADCs
- 3x 1k / 2k level-shift dividers on CI7476 SDATA (5.0 V -> 3.33 V for RP2354B PIO)
"""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "foc-controller.kicad_sch"
SHEETS = ["Phase Drives"]

CHANNELS = ("A", "B", "C")


@pytest.fixture(scope="session")
def netlist() -> str:
    design = kitest.export_design(str(SCHEMATIC), include=SHEETS)
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


def _levels(v_cm: float) -> dict[str, float]:
    """The supply levels with every gate off and each phase node held at `v_cm` volts."""
    return {
        "/GND": 0.0,
        "/VBAT": 0.0,
        "/USB_VBUS": 0.0,
        "/VBUS": 22.8,
        "/+3.3V": 3.3,
        "/+5V": 5.0,
        "/2.5V_REF": 2.5,
        "/MCU_PWM_EN": 0.0,
        "/~_OCP_FAULT_": 3.3,
        "/PHASE_ADC.SCLK": 0.0,
        "/PHASE_ADC.~_CS_": 3.3,
        **{f"/MCU_PHASE_PWM.{side}_{ch}": 0.0 for side in ("HIGH", "LOW") for ch in CHANNELS},
        **{f"/PHASE_{ch}": v_cm for ch in CHANNELS},
    }


def _base_dc_supplies(v_cm: float = 10.0) -> list[kitest.DcSupply]:
    return [kitest.DcSupply(node, volts) for node, volts in _levels(v_cm).items()]


def test_zero_current_midpoint_and_nc_pin_grounded(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # Verify INA241A3 Pin 4 (NC) is tied to /GND on all 3 channels (TI SBOSA30D).
    for ref in ("XU15", "XU16", "XU17"):
        line = next(ln for ln in netlist.splitlines() if ln.startswith(f"{ref} "))
        tokens = line.split()
        # Pin order: 1=IN-, 2=GND, 3=REF2, 4=NC, 5=OUT, 6=VS, 7=REF1, 8=IN+
        assert tokens[2] == "/GND" and tokens[4] == "/GND", f"{ref} pin 4 NC not tied to GND: {line}"

    op = ng.run_op(netlist, _base_dc_supplies(v_cm=16.8))
    for ch in CHANNELS:
        assert op.node(f"/ISNS_{ch}").near(2.500, kitest.Tolerance.abs(0.01))


@pytest.mark.parametrize(
    ("i_a", "i_b", "i_c", "v_cm"),
    [
        (30.0, -15.0, -15.0, 16.8),   # +30 A peak on A, -15 A return on B/C @ 4S CM
        (-30.0, 30.0, 0.0, 0.0),      # -30 A on A, +30 A on B @ 0 V low-side CM
        (20.0, 10.0, -30.0, 22.8),    # full 5S max bus common-mode
    ],
)
def test_bidirectional_gain_50mv_per_amp_across_common_mode(
    ng: kitest.Ngspice,
    netlist: str,
    i_a: float,
    i_b: float,
    i_c: float,
    v_cm: float,
) -> None:
    # Positive current I_x flows PHASE_x -> MOTOR_x -> GND, producing +50 mV/A above 2.500 V.
    tb = (
        netlist
        + f"\nI_A /Phase_Drives/MOTOR_A /GND DC {i_a}\n"
        + f"I_B /Phase_Drives/MOTOR_B /GND DC {i_b}\n"
        + f"I_C /Phase_Drives/MOTOR_C /GND DC {i_c}\n"
    )
    op = ng.run_op(tb, _base_dc_supplies(v_cm=v_cm))
    for ch, current in zip(CHANNELS, (i_a, i_b, i_c)):
        expected = 2.500 + 0.050 * current
        assert op.node(f"/ISNS_{ch}").near(expected, kitest.Tolerance.abs(0.015))


def test_sdata_level_shifter_scales_5v_to_3v33(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # Drive all 3 CI7476 SDATA pins to 5.0 V (logic HIGH) and check 1k / 2k divider output.
    # Extract the exact SDATA node name on U18/U19/U20 (pin 5 = token index 5).
    sdata_drives = []
    for ref in ("XU18", "XU19", "XU20"):
        line = next(ln for ln in netlist.splitlines() if ln.startswith(f"{ref} "))
        sdata_node = line.split()[5]
        sdata_drives.append(f"V_DRV_{ref} {sdata_node} /GND DC 5.0")

    op = ng.run_op(netlist + "\n" + "\n".join(sdata_drives) + "\n", _base_dc_supplies())
    for ch in CHANNELS:
        # 5.0 V * 2k / (1k + 2k) = 3.333 V (safe for RP2354B 3.3 V GPIO)
        assert op.node(f"/PHASE_ADC.SDO_{ch}").near(3.333, kitest.Tolerance.abs(0.02))


def test_step_response_bandwidth_and_sar_filter_settling(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # Step Phase A from 0 A -> +30 A (2.50 V -> 4.00 V) in 10 ns to verify:
    # 1. Direct ISNS_A reaches 90% (3.85 V) fast enough for <1 us OCP (< 400 ns)
    # 2. Filtered ADC VIN settles cleanly to 4.00 V with zero ringing
    u18_line = next(ln for ln in netlist.splitlines() if ln.startswith("XU18 "))
    adc_vin_node = u18_line.split()[3]  # pin 3 = VIN
    tb = (
        netlist
        + "\nI_STEP_A /Phase_Drives/MOTOR_A /GND PULSE(0 30 1u 10n 10n 5u 10u)\n"
        + f"E_ADC_VIN /adc_vin_a /GND {adc_vin_node} /GND 1.0\n"
    )
    tr = ng.run_tran(
        tb,
        [kitest.TranSource.dc(node, volts) for node, volts in _levels(16.8).items()],
        kitest.Tran(step=5e-9, stop=4e-6),
    )

    isns_sig = tr.node("/ISNS_A")
    adc_sig = tr.node("/adc_vin_a")

    # 90% of the step, 400 ns after it starts at 1.0 us.
    fast_enough = isns_sig.stays_above(3.85, start=1.4e-6)
    settle_isns = isns_sig.settles_to(4.00, kitest.Tolerance.abs(0.02), window=1e-6)
    settle_adc = adc_sig.settles_to(4.00, kitest.Tolerance.abs(0.02), window=1e-6)
    no_overshoot = adc_sig.overshoot_within(4.00, kitest.Tolerance.abs(0.05))

    cap = tr.capture("current_sense_step")
    cap.show("/2.5V_REF")
    cap.expect("/ISNS_A", fast_enough)
    cap.expect("/ISNS_A", settle_isns)
    cap.expect("/adc_vin_a", settle_adc)
    cap.expect("/adc_vin_a", no_overshoot)
    save_capture(cap, "current_sense_step")

    assert fast_enough, str(fast_enough)
    assert settle_isns, str(settle_isns)
    assert settle_adc, str(settle_adc)
    assert no_overshoot, str(no_overshoot)
