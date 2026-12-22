"""kitest verification suite for pcb/src/phase_drive.kicad_sch.

Verifies the complete 3-phase power stage and gate-drive chain:
- TPS7A1901DRBR 11.10 V GVDD gate supply LDO
- 2x 74LVC08APW active-LOW PWM gating buffer (dual-key MCU_PWM_EN & ~OCP_FAULT)
- DRV8300DRGER 3-phase gate driver (integrated bootstrap, 215 ns dead-time,
  shoot-through interlock, GVDDUV Hi-Z)
- 6x NTMFS5C430NLT1G half-bridges with 10R || 1N5819WS gate networks and
  10k G-S pull-downs
"""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "phase_drive.kicad_sch"

PWM_INPUTS = (
    "/MCU_PHASE_PWM.HIGH_A",
    "/MCU_PHASE_PWM.LOW_A",
    "/MCU_PHASE_PWM.HIGH_B",
    "/MCU_PHASE_PWM.LOW_B",
    "/MCU_PHASE_PWM.HIGH_C",
    "/MCU_PHASE_PWM.LOW_C",
)

MOTOR_LOAD = """
* Star-connected 3-phase RL motor load (50 uH + 2 Ohm per phase)
L_MA /PHASE_A m_a 50u
R_MA m_a motor_n 2
L_MB /PHASE_B m_b 50u
R_MB m_b motor_n 2
L_MC /PHASE_C m_c 50u
R_MC m_c motor_n 2
R_MN motor_n /GND 1meg
* Standard power-MOSFET switching integration options (200 A VDMOS + fast gates)
.options method=gear reltol=1e-3 abstol=1e-10 vntol=1e-5
"""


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
    """First linear-interpolated crossing of `threshold` at or after `t_start`."""
    for i in range(len(times) - 1):
        if times[i + 1] < t_start:
            continue
        v0, v1 = values[i], values[i + 1]
        hit = (v0 < threshold <= v1) if rising else (v0 > threshold >= v1)
        if hit and v1 != v0:
            frac = (threshold - v0) / (v1 - v0)
            return times[i] + frac * (times[i + 1] - times[i])
    raise AssertionError(
        f"no {'rising' if rising else 'falling'} crossing of {threshold} V after {t_start}s"
    )


@pytest.mark.parametrize(
    ("vbus", "expected_gvdd", "tol_v"),
    [
        (12.0, 11.097, 0.25),  # 3S+ nominal bus -> regulated 11.10 V
        (16.8, 11.097, 0.25),  # 4S nominal bus -> regulated 11.10 V
        (22.8, 11.097, 0.25),  # 5S max / chopper bus -> regulated 11.10 V
    ],
)
def test_gvdd_regulation_across_bus_voltage(
    ng: kitest.Ngspice,
    netlist: str,
    vbus: float,
    expected_gvdd: float,
    tol_v: float,
) -> None:
    supplies = [
        kitest.DcSupply("/GND", 0.0),
        kitest.DcSupply("/VBUS", vbus),
        kitest.DcSupply("/3.3V", 3.3),
        kitest.DcSupply("/MCU_PWM_EN", 0.0),
        kitest.DcSupply("/~_OCP_FAULT_", 3.3),
        *[kitest.DcSupply(sig, 0.0) for sig in PWM_INPUTS],
    ]
    op = ng.run_op(netlist + MOTOR_LOAD, supplies)
    # V_GVDD = 1.233 V * (1 + 120k / 15k) = 11.097 V.
    assert op.node("/GVDD").near(expected_gvdd, kitest.Tolerance.abs(tol_v))


def test_gvdd_low_bus_dropout_stays_above_uvlo(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # At 7.0 V min bus (2S), TPS7A1901 drops out cleanly well above DRV8300 4.70 V UVLO max.
    supplies = [
        kitest.DcSupply("/GND", 0.0),
        kitest.DcSupply("/VBUS", 7.0),
        kitest.DcSupply("/3.3V", 3.3),
        kitest.DcSupply("/MCU_PWM_EN", 0.0),
        kitest.DcSupply("/~_OCP_FAULT_", 3.3),
        *[kitest.DcSupply(sig, 0.0) for sig in PWM_INPUTS],
    ]
    op = ng.run_op(netlist + MOTOR_LOAD, supplies)
    assert op.node("/GVDD").volts() > 6.5


def test_boot_safe_default_off_when_mcu_pwm_en_floats(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # RP2354B in reset (MCU_PWM_EN floating), ~OCP_FAULT at 5.0 V (testing 5 V tolerance),
    # and all 6 PWM lines forced HIGH: R39 (100k) must hold GATE_EN and all 6 gates OFF.
    supplies = [
        kitest.DcSupply("/GND", 0.0),
        kitest.DcSupply("/VBUS", 16.8),
        kitest.DcSupply("/3.3V", 3.3),
        kitest.DcSupply("/~_OCP_FAULT_", 5.0),
        *[kitest.DcSupply(sig, 3.3) for sig in PWM_INPUTS],
    ]
    op = ng.run_op(netlist + MOTOR_LOAD, supplies)
    assert op.node("/MCU_PWM_EN").near(0.0, kitest.Tolerance.abs(0.05))
    assert op.node("/GATE_EN").near(0.0, kitest.Tolerance.abs(0.05))
    for gated in (
        "/PRO.HIGH_A",
        "/PRO.LOW_A",
        "/PRO.HIGH_B",
        "/PRO.LOW_B",
        "/PRO.HIGH_C",
        "/PRO.LOW_C",
    ):
        assert op.node(gated).near(0.0, kitest.Tolerance.abs(0.05))
    for gate in ("/GLA", "/GLB", "/GLC"):
        assert op.node(gate).near(0.0, kitest.Tolerance.abs(0.1))
    assert abs(op.node("/GHA").volts() - op.node("/PHASE_A").volts()) < 0.1
    assert abs(op.node("/GHB").volts() - op.node("/PHASE_B").volts()) < 0.1
    assert abs(op.node("/GHC").volts() - op.node("/PHASE_C").volts()) < 0.1


def test_shoot_through_interlock_forces_both_gates_off(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # Drive HIGH_A and LOW_A both HIGH simultaneously with GATE_EN active:
    # DRV8300's internal interlock must force both GHA and GLA OFF.
    supplies = [
        kitest.DcSupply("/GND", 0.0),
        kitest.DcSupply("/VBUS", 16.8),
        kitest.DcSupply("/3.3V", 3.3),
        kitest.DcSupply("/MCU_PWM_EN", 3.3),
        kitest.DcSupply("/~_OCP_FAULT_", 5.0),
        kitest.DcSupply("/MCU_PHASE_PWM.HIGH_A", 3.3),
        kitest.DcSupply("/MCU_PHASE_PWM.LOW_A", 3.3),
        kitest.DcSupply("/MCU_PHASE_PWM.HIGH_B", 0.0),
        kitest.DcSupply("/MCU_PHASE_PWM.LOW_B", 3.3),
        kitest.DcSupply("/MCU_PHASE_PWM.HIGH_C", 0.0),
        kitest.DcSupply("/MCU_PHASE_PWM.LOW_C", 3.3),
    ]
    op = ng.run_op(netlist + MOTOR_LOAD, supplies)
    # Confirm both gated inputs genuinely reached DRV8300 at 3.3 V.
    assert op.node("/PRO.HIGH_A").near(3.3, kitest.Tolerance.abs(0.1))
    assert op.node("/PRO.LOW_A").near(3.3, kitest.Tolerance.abs(0.1))
    # Confirm DRV8300 interlock forced both phase-A FETs OFF (while phase B LS stays ON).
    assert op.node("/GLA").near(0.0, kitest.Tolerance.abs(0.1))
    assert abs(op.node("/GHA").volts() - op.node("/PHASE_A").volts()) < 0.1
    assert op.node("/GLB").near(11.1, kitest.Tolerance.abs(0.3))


def test_gvdduv_hiz_and_gs_pulldowns_hold_gates_off(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # VBUS = 3.5 V -> GVDD ~ 3.4 V < 4.35 V GVDDUV falling threshold.
    # DRV8300 goes Hi-Z and our 10k G-S pull-downs (R47..R52) must hold gates at 0 V.
    supplies = [
        kitest.DcSupply("/GND", 0.0),
        kitest.DcSupply("/VBUS", 3.5),
        kitest.DcSupply("/3.3V", 3.3),
        kitest.DcSupply("/MCU_PWM_EN", 3.3),
        kitest.DcSupply("/~_OCP_FAULT_", 3.3),
        kitest.DcSupply("/MCU_PHASE_PWM.HIGH_A", 0.0),
        kitest.DcSupply("/MCU_PHASE_PWM.LOW_A", 3.3),
        kitest.DcSupply("/MCU_PHASE_PWM.HIGH_B", 0.0),
        kitest.DcSupply("/MCU_PHASE_PWM.LOW_B", 3.3),
        kitest.DcSupply("/MCU_PHASE_PWM.HIGH_C", 0.0),
        kitest.DcSupply("/MCU_PHASE_PWM.LOW_C", 3.3),
    ]
    op = ng.run_op(netlist + MOTOR_LOAD, supplies)
    assert op.node("/GVDD").volts() < 4.0
    for gate in ("/GLA", "/GLB", "/GLC"):
        assert op.node(gate).near(0.0, kitest.Tolerance.abs(0.1))


def test_three_phase_30khz_switching_bootstrap_and_dead_time(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # 30 kHz complementary PWM on all 3 phases (120 deg staggered, 0 ns input dead-time
    # so we directly verify DRV8300's built-in ~215 ns hardware dead-time).
    # Differential probe sources make V_GS_HA and V_BST_A directly inspectable in scope.
    probes = """
E_VGS_HA /vgs_ha /GND /GHA /PHASE_A 1.0
E_VBST_A /vbst_a /GND Net-_U14-BSTA_ /PHASE_A 1.0
"""
    period = 1.0 / 30e3  # 33.333 us
    half = period / 2.0
    t_edge = 5e-9

    # Phase A starts low-side ON to pre-charge BSTA cleanly, then toggles at 30 kHz.
    sources = [
        kitest.TranSource.dc("/GND", 0.0),
        kitest.TranSource.dc("/VBUS", 16.8),
        kitest.TranSource.dc("/3.3V", 3.3),
        kitest.TranSource.dc("/MCU_PWM_EN", 3.3),
        kitest.TranSource.dc("/~_OCP_FAULT_", 5.0),
        kitest.TranSource.pulse(
            "/MCU_PHASE_PWM.HIGH_A",
            kitest.Pulse.step(low=0.0, high=3.3)
            .delay(half)
            .rise(t_edge)
            .fall(t_edge)
            .width(half)
            .period(period),
        ),
        kitest.TranSource.pulse(
            "/MCU_PHASE_PWM.LOW_A",
            kitest.Pulse.step(low=3.3, high=0.0)
            .delay(half)
            .rise(t_edge)
            .fall(t_edge)
            .width(half)
            .period(period),
        ),
        kitest.TranSource.pulse(
            "/MCU_PHASE_PWM.HIGH_B",
            kitest.Pulse.step(low=0.0, high=3.3)
            .delay(half + period / 3.0)
            .rise(t_edge)
            .fall(t_edge)
            .width(half)
            .period(period),
        ),
        kitest.TranSource.pulse(
            "/MCU_PHASE_PWM.LOW_B",
            kitest.Pulse.step(low=3.3, high=0.0)
            .delay(half + period / 3.0)
            .rise(t_edge)
            .fall(t_edge)
            .width(half)
            .period(period),
        ),
        kitest.TranSource.pulse(
            "/MCU_PHASE_PWM.HIGH_C",
            kitest.Pulse.step(low=0.0, high=3.3)
            .delay(half + 2.0 * period / 3.0)
            .rise(t_edge)
            .fall(t_edge)
            .width(half)
            .period(period),
        ),
        kitest.TranSource.pulse(
            "/MCU_PHASE_PWM.LOW_C",
            kitest.Pulse.step(low=3.3, high=0.0)
            .delay(half + 2.0 * period / 3.0)
            .rise(t_edge)
            .fall(t_edge)
            .width(half)
            .period(period),
        ),
    ]

    tr = ng.run_tran(
        netlist + MOTOR_LOAD + probes,
        sources,
        kitest.Tran(step=50e-9, stop=4.0 * period),
    )

    gvdd_sig = tr.node("/GVDD")
    gvdd_lo = gvdd_sig.stays_above(10.5)
    gvdd_hi = gvdd_sig.stays_below(11.6)

    # Check steady-state 3rd cycle (t in [2*T, 3*T]).
    t_cycle = 2.0 * period
    t_end = 3.0 * period
    times = tr.node("/PHASE_A").time()
    vgs_ha = tr.node("/vgs_ha").values()
    vgs_la = tr.node("/GLA").values()
    vbst_a = tr.node("/vbst_a").values()

    # Bootstrap voltage stays healthy (> 9.5 V) throughout switching.
    bst_cycle = [v for t, v in zip(times, vbst_a) if t_cycle <= t <= t_end]
    assert min(bst_cycle) > 9.5, f"BSTA drooped to {min(bst_cycle):.2f} V"

    # All 3 phases swing rail-to-rail (0 V .. 16.8 V).
    for phase in ("/PHASE_A", "/PHASE_B", "/PHASE_C"):
        vals = [v for t, v in zip(times, tr.node(phase).values()) if t_cycle <= t <= t_end]
        assert min(vals) < 0.2, f"{phase} low min = {min(vals):.2f} V"
        assert max(vals) > 16.5, f"{phase} high max = {max(vals):.2f} V"

    # Zero shoot-through overlap: high-side and low-side V_GS never both > 2.0 V.
    overlap = [
        t
        for t, vh, vl in zip(times, vgs_ha, vgs_la)
        if t >= t_cycle and vh > 2.0 and vl > 2.0
    ]
    assert overlap == [], f"HS/LS V_GS overlap detected at t={overlap[0]*1e6:.3f} us"

    # Measure DRV8300 hardware dead-time on cycle 3:
    # At t = 2.5*T: LOW_A falls -> GLA falls, then GHA rises after t_DEAD.
    # At t = 3.0*T: HIGH_A falls -> GHA falls, then GLA rises after t_DEAD.
    t_la_off = _crossing_time(times, vgs_la, 2.0, 2.5 * period, rising=False)
    t_ha_on = _crossing_time(times, vgs_ha, 2.0, t_la_off, rising=True)
    dt_lh = t_ha_on - t_la_off

    t_ha_off = _crossing_time(times, vgs_ha, 2.0, 3.0 * period, rising=False)
    t_la_on = _crossing_time(times, vgs_la, 2.0, t_ha_off, rising=True)
    dt_hl = t_la_on - t_ha_off

    cap = tr.capture("phase_drive_switching")
    cap.expect("/GVDD", gvdd_lo)
    cap.expect("/GVDD", gvdd_hi)
    save_capture(cap, "phase_drive_switching")

    assert gvdd_lo, str(gvdd_lo)
    assert gvdd_hi, str(gvdd_hi)
    assert 150e-9 <= dt_lh <= 280e-9, f"dead-time L->H = {dt_lh*1e9:.1f} ns outside 150..280 ns"
    assert 150e-9 <= dt_hl <= 280e-9, f"dead-time H->L = {dt_hl*1e9:.1f} ns outside 150..280 ns"


def test_ocp_fault_shuts_off_all_gates_under_300ns(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # Pre-charge bootstrap during [0, 30 us] with LOW_A=1, turn HIGH_A ON at 30 us,
    # then assert hardware ~OCP_FAULT (5.0 V -> 0.0 V) at t_fault = 45 us.
    probes = """
E_VGS_HA /vgs_ha /GND /GHA /PHASE_A 1.0
"""
    t_fault = 45e-6
    sources = [
        kitest.TranSource.dc("/GND", 0.0),
        kitest.TranSource.dc("/VBUS", 16.8),
        kitest.TranSource.dc("/3.3V", 3.3),
        kitest.TranSource.dc("/MCU_PWM_EN", 3.3),
        kitest.TranSource.pulse(
            "/~_OCP_FAULT_",
            kitest.Pulse.step(low=5.0, high=0.0).delay(t_fault).rise(5e-9),
        ),
        kitest.TranSource.pulse(
            "/MCU_PHASE_PWM.HIGH_A",
            kitest.Pulse.step(low=0.0, high=3.3).delay(30e-6).rise(5e-9),
        ),
        kitest.TranSource.pulse(
            "/MCU_PHASE_PWM.LOW_A",
            kitest.Pulse.step(low=3.3, high=0.0).delay(29e-6).rise(5e-9),
        ),
        kitest.TranSource.dc("/MCU_PHASE_PWM.HIGH_B", 0.0),
        kitest.TranSource.dc("/MCU_PHASE_PWM.LOW_B", 3.3),
        kitest.TranSource.dc("/MCU_PHASE_PWM.HIGH_C", 0.0),
        kitest.TranSource.dc("/MCU_PHASE_PWM.LOW_C", 0.0),
    ]

    tr = ng.run_tran(
        netlist + MOTOR_LOAD + probes,
        sources,
        kitest.Tran(step=10e-9, stop=50e-6),
    )

    times = tr.node("/~_OCP_FAULT_").time()
    t_trip = _crossing_time(
        times, tr.node("/~_OCP_FAULT_").values(), 2.5, t_fault - 1e-6, rising=False
    )
    t_buf_off = _crossing_time(
        times, tr.node("/PRO.HIGH_A").values(), 0.8, t_trip, rising=False
    )
    t_hs_off = _crossing_time(
        times, tr.node("/vgs_ha").values(), 1.0, t_trip, rising=False
    )
    t_ls_off = _crossing_time(
        times, tr.node("/GLB").values(), 1.0, t_trip, rising=False
    )

    buf_delay = t_buf_off - t_trip
    hs_delay = t_hs_off - t_trip
    ls_delay = t_ls_off - t_trip

    # Keep-out fail boxes after shutoff window: GATE_EN and V_GS_HA must stay OFF.
    gate_en_off = tr.node("/GATE_EN").stays_below(0.2, start=t_fault + 50e-9)
    hs_stays_off = tr.node("/vgs_ha").stays_below(0.5, start=t_fault + 300e-9)
    ls_stays_off = tr.node("/GLB").stays_below(0.5, start=t_fault + 300e-9)

    cap = tr.capture("phase_drive_ocp_shutoff")
    cap.expect("/GATE_EN", gate_en_off)
    cap.expect("/vgs_ha", hs_stays_off)
    cap.expect("/GLB", ls_stays_off)
    save_capture(cap, "phase_drive_ocp_shutoff")

    assert buf_delay < 20e-9, f"74LVC08A buffer shutoff too slow: {buf_delay*1e9:.1f} ns"
    assert hs_delay < 300e-9, f"high-side OCP shutoff too slow: {hs_delay*1e9:.1f} ns"
    assert ls_delay < 300e-9, f"low-side OCP shutoff too slow: {ls_delay*1e9:.1f} ns"
    assert gate_en_off, str(gate_en_off)
    assert hs_stays_off, str(hs_stays_off)
    assert ls_stays_off, str(ls_stays_off)
