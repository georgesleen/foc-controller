"""kitest verification suite for pcb/src/ocp.kicad_sch.

Verifies the < 1 us 3-phase bidirectional Hardware Overcurrent Protection block:
- Symmetric 5.1k / 27k / 5.1k threshold ladder (V_HI = 4.345 V [+36.9 A], V_LO = 0.690 V [-36.2 A])
- 3x MCP6567T-E/SN open-drain 34 ns window comparators wired-OR with 1k pull-up to 3.3 V
- 3x 1k / 10 pF comparator branch spike filters (tau ~ 18 ns)
- 74LVC1G74DP hardware fault latch (async ~RD strictly overrides CP / OCP_RESET)
- OCP_LED on ~Q, high when tripped, for the red LED on the User IO sheet
- Self-test injection: OCP_TEST_HI (AO3400A + 1k) pulls V_HI low, OCP_TEST_LO (470R) pulls V_LO high
"""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "ocp.kicad_sch"


@pytest.fixture(scope="session")
def netlist() -> str:
    design = kitest.export_design(str(SCHEMATIC))
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


def _crossing_time(
    times: list[float],
    values: list[float],
    threshold: float,
    t_start: float,
    rising: bool,
) -> float:
    for i in range(len(times) - 1):
        if times[i + 1] < t_start:
            continue
        v0, v1 = values[i], values[i + 1]
        hit = (v0 < threshold <= v1) if rising else (v0 > threshold >= v1)
        if hit and v1 != v0:
            return times[i] + (threshold - v0) / (v1 - v0) * (times[i + 1] - times[i])
    raise AssertionError(
        f"no {'rising' if rising else 'falling'} crossing of {threshold} V after {t_start}s"
    )


def test_threshold_ladder_and_idle_wired_or(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # At 5.035 V buck rail: V_LO = 5.035 * 5.1 / 37.2 = 0.6903 V (-36.19 A),
    # V_HI = 5.035 * 32.1 / 37.2 = 4.3447 V (+36.89 A).
    op = ng.run_op(
        netlist,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/5V", 5.035),
            kitest.DcSupply("/3.3V", 3.3),
            kitest.DcSupply("/ISNS_A", 2.5),
            kitest.DcSupply("/ISNS_B", 2.5),
            kitest.DcSupply("/ISNS_C", 2.5),
        ],
    )
    assert op.node("/V_HI").near(4.345, kitest.Tolerance.abs(0.015))
    assert op.node("/V_LO").near(0.690, kitest.Tolerance.abs(0.015))
    # Floating OCP_RESET must be held LOW by R72 (10k pull-down).
    assert op.node("/OCP_RESET").near(0.0, kitest.Tolerance.abs(0.05))
    # All 6 open-drain comparators Hi-Z -> ~COMP_TRIP pulled to 3.3 V by R71 (1k).
    assert op.node("/~_COMP_TRIP_").near(3.3, kitest.Tolerance.abs(0.05))
    # Floating OCP_TEST_HI must be held LOW by R75 (100k pull-down).
    assert op.node("/OCP_TEST_HI").near(0.0, kitest.Tolerance.abs(0.05))


@pytest.mark.parametrize(
    ("fault_phase", "fault_v"),
    [
        ("/ISNS_A", 4.50),  # +40 A positive overcurrent on Phase A (> 4.345 V)
        ("/ISNS_A", 0.50),  # -40 A negative overcurrent on Phase A (< 0.690 V)
        ("/ISNS_B", 4.50),  # +40 A positive overcurrent on Phase B
        ("/ISNS_B", 0.50),  # -40 A negative overcurrent on Phase B
        ("/ISNS_C", 4.50),  # +40 A positive overcurrent on Phase C
        ("/ISNS_C", 0.50),  # -40 A negative overcurrent on Phase C
    ],
)
def test_every_phase_and_polarity_trips_wired_or_and_latches_fault(
    ng: kitest.Ngspice,
    netlist: str,
    fault_phase: str,
    fault_v: float,
) -> None:
    supplies = [
        kitest.DcSupply("/GND", 0.0),
        kitest.DcSupply("/5V", 5.035),
        kitest.DcSupply("/3.3V", 3.3),
        kitest.DcSupply("/OCP_RESET", 3.3),  # Even with RESET high, fault must win!
    ]
    for ph in ("/ISNS_A", "/ISNS_B", "/ISNS_C"):
        supplies.append(kitest.DcSupply(ph, fault_v if ph == fault_phase else 2.5))

    op = ng.run_op(netlist, supplies)
    assert op.node("/~_COMP_TRIP_").near(0.10, kitest.Tolerance.abs(0.15))
    assert op.node("/~_OCP_FAULT_").near(0.0, kitest.Tolerance.abs(0.1))
    assert op.node("/OCP_LED").near(3.3, kitest.Tolerance.abs(0.1))


def test_ocp_latch_speed_fault_priority_and_reset_sequence(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    """Full transient sequence verifying < 100 ns trip, permanent latching,
    fault-beats-reset priority, glitch capture, and clean MCU reset recovery.

    Timeline (0 .. 3.0 us):
      0.10 us: OCP_RESET pulse -> arms latch (~OCP_FAULT = 3.3 V)
      0.50 us: Phase A spikes to 4.50 V (+40 A) for 200 ns -> trips in < 80 ns & stays latched!
      1.10 us: OCP_RESET pulse (after Phase A cleared) -> recovers (~OCP_FAULT = 3.3 V)
      1.50 us: Phase B drops to 0.50 V (-40 A) for 600 ns (1.50 .. 2.10 us) -> trips in < 80 ns
      1.80 us: OCP_RESET pulse WHILE Phase B fault is STILL active -> MUST stay latched LOW!
      2.50 us: OCP_RESET pulse AFTER Phase B clears -> recovers cleanly (~OCP_FAULT = 3.3 V)
    """
    # Drive multi-pulse waveforms with SPICE PWL sources (cleanest for multi-event sequences)
    pwl_drives = """
V_ISNS_A /ISNS_A /GND PWL(0 2.5  0.50u 2.5  0.505u 4.5  0.70u 4.5  0.705u 2.5  3.0u 2.5)
V_ISNS_B /ISNS_B /GND PWL(0 2.5  1.50u 2.5  1.505u 0.5  2.10u 0.5  2.105u 2.5  3.0u 2.5)
V_ISNS_C /ISNS_C /GND DC 2.5
V_RST /OCP_RESET /GND PWL(
+ 0 0  0.10u 0  0.105u 3.3  0.15u 3.3  0.155u 0
+      1.10u 0  1.105u 3.3  1.15u 3.3  1.155u 0
+      1.80u 0  1.805u 3.3  1.85u 3.3  1.855u 0
+      2.50u 0  2.505u 3.3  2.55u 3.3  2.555u 0
+      3.00u 0)
"""
    tr = ng.run_tran(
        netlist + pwl_drives,
        [
            kitest.TranSource.dc("/GND", 0.0),
            kitest.TranSource.dc("/5V", 5.035),
            kitest.TranSource.dc("/3.3V", 3.3),
        ],
        kitest.Tran(step=2e-9, stop=3.0e-6),
    )

    times = tr.node("/~_OCP_FAULT_").time()
    fault_v = tr.node("/~_OCP_FAULT_").values()
    isns_a = tr.node("/ISNS_A").values()
    isns_b = tr.node("/ISNS_B").values()

    # 1. Positive overcurrent trip speed on Phase A (t = 0.50 us)
    t_a_cross = _crossing_time(times, isns_a, 4.345, 0.45e-6, rising=True)
    t_a_trip = _crossing_time(times, fault_v, 1.65, t_a_cross, rising=False)
    delay_pos = t_a_trip - t_a_cross

    # 2. Negative overcurrent trip speed on Phase B (t = 1.50 us)
    t_b_cross = _crossing_time(times, isns_b, 0.690, 1.45e-6, rising=False)
    t_b_trip = _crossing_time(times, fault_v, 1.65, t_b_cross, rising=False)
    delay_neg = t_b_trip - t_b_cross

    # Keep-out fail boxes:
    # - Armed high during [0.20 us, 0.48 us]
    # - Latched LOW during [0.60 us, 1.05 us] (even after Phase A cleared at 0.70 us!)
    # - Latched LOW during [1.60 us, 2.45 us] (INCLUDING through the illegal RESET pulse at 1.80 us!)
    # - Recovered HIGH during [2.60 us, 3.00 us]
    armed_ok = tr.node("/~_OCP_FAULT_").stays_above(3.0, start=0.20e-6, end=0.48e-6)
    latched_a = tr.node("/~_OCP_FAULT_").stays_below(0.2, start=0.60e-6, end=1.05e-6)
    fault_wins = tr.node("/~_OCP_FAULT_").stays_below(0.2, start=1.60e-6, end=2.45e-6)
    reset_ok = tr.node("/~_OCP_FAULT_").stays_above(3.0, start=2.60e-6, end=3.00e-6)
    led_dark = tr.node("/OCP_LED").stays_below(0.2, start=0.20e-6, end=0.48e-6)
    led_lit = tr.node("/OCP_LED").stays_above(3.0, start=0.60e-6, end=1.05e-6)

    cap = tr.capture("ocp_trip_latch_reset")
    cap.expect("/~_OCP_FAULT_", armed_ok)
    cap.expect("/~_OCP_FAULT_", latched_a)
    cap.expect("/~_OCP_FAULT_", fault_wins)
    cap.expect("/~_OCP_FAULT_", reset_ok)
    cap.expect("/OCP_LED", led_dark)
    cap.expect("/OCP_LED", led_lit)
    save_capture(cap, "ocp_trip_latch_reset")

    assert delay_pos < 100e-9, f"positive OCP trip too slow: {delay_pos*1e9:.1f} ns"
    assert delay_neg < 100e-9, f"negative OCP trip too slow: {delay_neg*1e9:.1f} ns"
    assert armed_ok, str(armed_ok)
    assert latched_a, str(latched_a)
    assert fault_wins, str(fault_wins)
    assert reset_ok, str(reset_ok)
    assert led_dark, str(led_dark)
    assert led_lit, str(led_lit)


@pytest.mark.parametrize(
    ("test_pin", "drive_v", "node", "expect_v"),
    [
        ("/OCP_TEST_HI", 3.3, "/V_HI", 0.80),
        ("/OCP_TEST_LO", 3.3, "/V_LO", 3.05),
        ("/OCP_TEST_LO", 3.0, "/V_LO", 2.78),
    ],
)
def test_self_test_injection_trips_at_zero_current(
    ng: kitest.Ngspice,
    netlist: str,
    test_pin: str,
    drive_v: float,
    node: str,
    expect_v: float,
) -> None:
    op = ng.run_op(
        netlist,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/5V", 5.035),
            kitest.DcSupply("/3.3V", 3.3),
            kitest.DcSupply("/OCP_RESET", 0.0),
            kitest.DcSupply("/ISNS_A", 2.5),
            kitest.DcSupply("/ISNS_B", 2.5),
            kitest.DcSupply("/ISNS_C", 2.5),
            kitest.DcSupply(test_pin, drive_v),
        ],
    )
    assert op.node(node).near(expect_v, kitest.Tolerance.abs(0.1))
    assert op.node("/~_COMP_TRIP_").near(0.10, kitest.Tolerance.abs(0.15))
    assert op.node("/~_OCP_FAULT_").near(0.0, kitest.Tolerance.abs(0.1))


def test_self_test_sequence_trips_and_rearms(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    """Firmware BIST sequence at 0 A through both injection pins.

    Timeline (0 .. 14 ms):
      0.05 ms: OCP_RESET pulse arms the latch
      0.10 ms: OCP_TEST_HI high for 1 ms; the latch trips within 200 us
      6.00 ms: OCP_RESET pulse after V_HI settles; the latch re-arms
      7.00 ms: OCP_TEST_LO high for 1 ms; the latch trips within 200 us
      13.0 ms: OCP_RESET pulse after V_LO settles; the latch re-arms
    """
    drives = """
V_THI /OCP_TEST_HI /GND PWL(0 0  0.10m 0  0.101m 3.3  1.10m 3.3  1.101m 0  14m 0)
V_TLO /OCP_TEST_LO /GND PWL(0 0  7.00m 0  7.001m 3.3  8.00m 3.3  8.001m 0  14m 0)
V_RST /OCP_RESET /GND PWL(
+ 0 0  0.05m 0  0.0501m 3.3  0.06m 3.3  0.0601m 0
+      6.00m 0  6.0001m 3.3  6.01m 3.3  6.0101m 0
+      13.0m 0  13.0001m 3.3  13.01m 3.3  13.0101m 0
+      14m 0)
"""
    tr = ng.run_tran(
        netlist + drives,
        [
            kitest.TranSource.dc("/GND", 0.0),
            kitest.TranSource.dc("/5V", 5.035),
            kitest.TranSource.dc("/3.3V", 3.3),
            kitest.TranSource.dc("/ISNS_A", 2.5),
            kitest.TranSource.dc("/ISNS_B", 2.5),
            kitest.TranSource.dc("/ISNS_C", 2.5),
        ],
        kitest.Tran(step=1e-6, stop=14e-3),
    )
    fault = tr.node("/~_OCP_FAULT_")
    armed_1 = fault.stays_above(3.0, start=0.07e-3, end=0.10e-3)
    tripped_hi = fault.stays_below(0.2, start=0.30e-3, end=5.9e-3)
    armed_2 = fault.stays_above(3.0, start=6.05e-3, end=7.0e-3)
    tripped_lo = fault.stays_below(0.2, start=7.20e-3, end=12.9e-3)
    armed_3 = fault.stays_above(3.0, start=13.05e-3, end=14e-3)

    cap = tr.capture("ocp_self_test")
    for check in (armed_1, tripped_hi, armed_2, tripped_lo, armed_3):
        cap.expect("/~_OCP_FAULT_", check)
    save_capture(cap, "ocp_self_test")

    for check in (armed_1, tripped_hi, armed_2, tripped_lo, armed_3):
        assert check, str(check)
