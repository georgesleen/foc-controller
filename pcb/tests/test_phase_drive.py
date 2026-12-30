"""kitest verification suite for the Phase Drives sheet and its three Phase sheets.

Verifies the complete 3-phase power stage and gate-drive chain:
- TPS7A1901DRBR 11.10 V GVDD gate supply LDO
- 2x 74LVC08APW active-LOW PWM gating buffer (dual-key MCU_PWM_EN & ~OCP_FAULT)
- DRV8300DRGER 3-phase gate driver (integrated bootstrap, 215 ns dead-time,
  shoot-through interlock, GVDDUV Hi-Z)
- 6x NTMFS5C430NLT1G half-bridges with 33R || 1N5819WS gate networks and
  10k G-S pull-downs
"""

from __future__ import annotations

from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "foc-controller.kicad_sch"
SHEETS = ["Phase Drives"]
# The nets that the rest of the board drives, which no test here changes.
BOARD = {
    "/GND": 0.0,
    "/VBAT": 0.0,
    "/USB_VBUS": 0.0,
    "/+3.3V": 3.3,
    "/+5V": 5.0,
    "/2.5V_REF": 2.5,
    "/PHASE_ADC.SCLK": 0.0,
    "/PHASE_ADC.~_CS_": 3.3,
}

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
def design() -> kitest.Design:
    return kitest.export_design(str(SCHEMATIC), include=SHEETS)


@pytest.fixture(scope="session")
def netlist(design: kitest.Design) -> str:
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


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
        *[kitest.DcSupply(node, volts) for node, volts in BOARD.items()],
        kitest.DcSupply("/VBUS", vbus),
        kitest.DcSupply("/MCU_PWM_EN", 0.0),
        kitest.DcSupply("/~_OCP_FAULT_", 3.3),
        *[kitest.DcSupply(sig, 0.0) for sig in PWM_INPUTS],
    ]
    op = ng.run_op(netlist + MOTOR_LOAD, supplies)
    # V_GVDD = 1.233 V * (1 + 120k / 15k) = 11.097 V.
    assert op.node("/Phase_Drives/GVDD").near(expected_gvdd, kitest.Tolerance.abs(tol_v))


def test_gvdd_low_bus_dropout_stays_above_uvlo(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # At 7.0 V min bus (2S), TPS7A1901 drops out cleanly well above DRV8300 4.70 V UVLO max.
    supplies = [
        *[kitest.DcSupply(node, volts) for node, volts in BOARD.items()],
        kitest.DcSupply("/VBUS", 7.0),
        kitest.DcSupply("/MCU_PWM_EN", 0.0),
        kitest.DcSupply("/~_OCP_FAULT_", 3.3),
        *[kitest.DcSupply(sig, 0.0) for sig in PWM_INPUTS],
    ]
    op = ng.run_op(netlist + MOTOR_LOAD, supplies)
    assert op.node("/Phase_Drives/GVDD").volts() > 6.5


def test_boot_safe_default_off_when_mcu_pwm_en_floats(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # RP2354B in reset (MCU_PWM_EN floating), ~OCP_FAULT at 5.0 V (testing 5 V tolerance),
    # and all 6 PWM lines forced HIGH: R39 (100k) must hold GATE_EN and all 6 gates OFF.
    supplies = [
        *[kitest.DcSupply(node, volts) for node, volts in BOARD.items()],
        kitest.DcSupply("/VBUS", 16.8),
        kitest.DcSupply("/~_OCP_FAULT_", 5.0),
        *[kitest.DcSupply(sig, 3.3) for sig in PWM_INPUTS],
    ]
    op = ng.run_op(netlist + MOTOR_LOAD, supplies)
    assert op.node("/MCU_PWM_EN").near(0.0, kitest.Tolerance.abs(0.05))
    assert op.node("/Phase_Drives/GATE_EN").near(0.0, kitest.Tolerance.abs(0.05))
    for gated in (
        "/Phase_Drives/PRO.HIGH_A",
        "/Phase_Drives/PRO.LOW_A",
        "/Phase_Drives/PRO.HIGH_B",
        "/Phase_Drives/PRO.LOW_B",
        "/Phase_Drives/PRO.HIGH_C",
        "/Phase_Drives/PRO.LOW_C",
    ):
        assert op.node(gated).near(0.0, kitest.Tolerance.abs(0.05))
    for gate in ("/Phase_Drives/GLA", "/Phase_Drives/GLB", "/Phase_Drives/GLC"):
        assert op.node(gate).near(0.0, kitest.Tolerance.abs(0.1))
    assert abs(op.between("/Phase_Drives/GHA", "/PHASE_A").volts()) < 0.1
    assert abs(op.between("/Phase_Drives/GHB", "/PHASE_B").volts()) < 0.1
    assert abs(op.between("/Phase_Drives/GHC", "/PHASE_C").volts()) < 0.1


def test_shoot_through_interlock_forces_both_gates_off(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # Drive HIGH_A and LOW_A both HIGH simultaneously with GATE_EN active:
    # DRV8300's internal interlock must force both GHA and GLA OFF.
    supplies = [
        *[kitest.DcSupply(node, volts) for node, volts in BOARD.items()],
        kitest.DcSupply("/VBUS", 16.8),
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
    assert op.node("/Phase_Drives/PRO.HIGH_A").near(3.3, kitest.Tolerance.abs(0.1))
    assert op.node("/Phase_Drives/PRO.LOW_A").near(3.3, kitest.Tolerance.abs(0.1))
    # Confirm DRV8300 interlock forced both phase-A FETs OFF (while phase B LS stays ON).
    assert op.node("/Phase_Drives/GLA").near(0.0, kitest.Tolerance.abs(0.1))
    assert abs(op.between("/Phase_Drives/GHA", "/PHASE_A").volts()) < 0.1
    assert op.node("/Phase_Drives/GLB").near(11.1, kitest.Tolerance.abs(0.3))


def test_gvdduv_hiz_and_gs_pulldowns_hold_gates_off(
    ng: kitest.Ngspice,
    netlist: str,
) -> None:
    # VBUS = 3.5 V -> GVDD ~ 3.4 V < 4.35 V GVDDUV falling threshold.
    # DRV8300 goes Hi-Z and our 10k G-S pull-downs (R47..R52) must hold gates at 0 V.
    supplies = [
        *[kitest.DcSupply(node, volts) for node, volts in BOARD.items()],
        kitest.DcSupply("/VBUS", 3.5),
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
    assert op.node("/Phase_Drives/GVDD").volts() < 4.0
    for gate in ("/Phase_Drives/GLA", "/Phase_Drives/GLB", "/Phase_Drives/GLC"):
        assert op.node(gate).near(0.0, kitest.Tolerance.abs(0.1))


def test_three_phase_30khz_switching_bootstrap_and_dead_time(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # 30 kHz complementary PWM on all 3 phases (120 deg staggered, 0 ns input dead-time
    # so we directly verify DRV8300's built-in ~215 ns hardware dead-time).
    period = 1.0 / 30e3  # 33.333 us
    half = period / 2.0
    t_edge = 5e-9

    # Phase A starts low-side ON to pre-charge BSTA cleanly, then toggles at 30 kHz.
    sources = [
        *[kitest.TranSource.dc(node, volts) for node, volts in BOARD.items()],
        kitest.TranSource.dc("/VBUS", 16.8),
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
        netlist + MOTOR_LOAD,
        sources,
        kitest.Tran(step=50e-9, stop=4.0 * period),
    )

    gvdd_sig = tr.node("/Phase_Drives/GVDD")
    gvdd_lo = gvdd_sig.stays_above(10.5)
    gvdd_hi = gvdd_sig.stays_below(11.6)

    # Check steady-state 3rd cycle (t in [2*T, 3*T]).
    t_cycle = 2.0 * period
    t_end = 3.0 * period
    times = tr.node("/PHASE_A").time()
    vgs_ha = tr.between("/Phase_Drives/GHA", "/PHASE_A")
    vgs_la = tr.node("/Phase_Drives/GLA").values()

    # Bootstrap voltage stays healthy throughout switching.
    bootstrap = tr.between("/Phase_Drives/BSTA", "/PHASE_A").stays_above(9.5, start=t_cycle, end=t_end)

    # All 3 phases swing rail-to-rail (0 V .. 16.8 V).
    for phase in ("/PHASE_A", "/PHASE_B", "/PHASE_C"):
        vals = [v for t, v in zip(times, tr.node(phase).values()) if t_cycle <= t <= t_end]
        assert min(vals) < 0.2, f"{phase} low min = {min(vals):.2f} V"
        assert max(vals) > 16.5, f"{phase} high max = {max(vals):.2f} V"

    # Zero shoot-through overlap: high-side and low-side V_GS never both > 2.0 V.
    overlap = [
        t
        for t, vh, vl in zip(times, vgs_ha.values(), vgs_la)
        if t >= t_cycle and vh > 2.0 and vl > 2.0
    ]
    assert overlap == [], f"HS/LS V_GS overlap detected at t={overlap[0]*1e6:.3f} us"

    # Measure DRV8300 hardware dead-time on cycle 3:
    # At t = 2.5*T: LOW_A falls -> GLA falls, then GHA rises after t_DEAD.
    # At t = 3.0*T: HIGH_A falls -> GHA falls, then GLA rises after t_DEAD.
    t_la_off = tr.node("/Phase_Drives/GLA").falls_through(2.0, start=2.5 * period)
    t_ha_on = vgs_ha.rises_through(2.0, start=t_la_off)
    dt_lh = t_ha_on - t_la_off

    t_ha_off = vgs_ha.falls_through(2.0, start=3.0 * period)
    t_la_on = tr.node("/Phase_Drives/GLA").rises_through(2.0, start=t_ha_off)
    dt_hl = t_la_on - t_ha_off

    cap = tr.capture("phase_drive_switching")
    cap.add_between("/vgs_ha", "/Phase_Drives/GHA", "/PHASE_A")
    cap.add_between("/vbst_a", "/Phase_Drives/BSTA", "/PHASE_A")
    cap.show("/MCU_PHASE_PWM.HIGH_A", "/MCU_PHASE_PWM.LOW_A", "/vgs_ha", "/Phase_Drives/GLA", "/PHASE_A")
    cap.expect("/vbst_a", bootstrap)
    cap.expect("/Phase_Drives/GVDD", gvdd_lo)
    cap.expect("/Phase_Drives/GVDD", gvdd_hi)
    save_capture(cap, "phase_drive_switching")

    assert bootstrap, str(bootstrap)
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
    # then assert hardware ~OCP_FAULT (3.3 V -> 0.0 V) at t_fault = 45 us.
    t_fault = 45e-6
    sources = [
        *[kitest.TranSource.dc(node, volts) for node, volts in BOARD.items()],
        kitest.TranSource.dc("/VBUS", 16.8),
        kitest.TranSource.dc("/MCU_PWM_EN", 3.3),
        kitest.TranSource.pulse(
            "/~_OCP_FAULT_",
            kitest.Pulse.step(low=3.3, high=0.0).delay(t_fault).rise(5e-9),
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
        netlist + MOTOR_LOAD,
        sources,
        kitest.Tran(step=10e-9, stop=50e-6),
    )

    vgs_ha = tr.between("/Phase_Drives/GHA", "/PHASE_A")
    t_trip = tr.node("/~_OCP_FAULT_").falls_through(1.65, start=t_fault - 1e-6)
    t_buf_off = tr.node("/Phase_Drives/PRO.HIGH_A").falls_through(0.8, start=t_trip)
    t_hs_off = vgs_ha.falls_through(1.0, start=t_trip)
    t_ls_off = tr.node("/Phase_Drives/GLB").falls_through(1.0, start=t_trip)

    buf_delay = t_buf_off - t_trip
    hs_delay = t_hs_off - t_trip
    ls_delay = t_ls_off - t_trip

    # Keep-out fail boxes after shutoff window: GATE_EN and V_GS_HA must stay OFF.
    gate_en_off = tr.node("/Phase_Drives/GATE_EN").stays_below(0.2, start=t_fault + 50e-9)
    hs_stays_off = vgs_ha.stays_below(0.5, start=t_fault + 300e-9)
    ls_stays_off = tr.node("/Phase_Drives/GLB").stays_below(0.5, start=t_fault + 300e-9)

    cap = tr.capture("phase_drive_ocp_shutoff")
    cap.add_between("/vgs_ha", "/Phase_Drives/GHA", "/PHASE_A")
    cap.show("/~_OCP_FAULT_", "/MCU_PHASE_PWM.HIGH_A", "/Phase_Drives/PRO.HIGH_A")
    cap.expect("/Phase_Drives/GATE_EN", gate_en_off)
    cap.expect("/vgs_ha", hs_stays_off)
    cap.expect("/Phase_Drives/GLB", ls_stays_off)
    save_capture(cap, "phase_drive_ocp_shutoff")

    assert buf_delay < 20e-9, f"74LVC08A buffer shutoff too slow: {buf_delay*1e9:.1f} ns"
    assert hs_delay < 300e-9, f"high-side OCP shutoff too slow: {hs_delay*1e9:.1f} ns"
    assert ls_delay < 300e-9, f"low-side OCP shutoff too slow: {ls_delay*1e9:.1f} ns"
    assert gate_en_off, str(gate_en_off)
    assert hs_stays_off, str(hs_stays_off)
    assert ls_stays_off, str(ls_stays_off)


# Inductance of the loop from the bus capacitors through one half-bridge, for a compact layout.
BUS_LOOP_HENRIES = 5e-9
# The phase A pins that connect to the bus at the high-side FET.
BUS_LOOP_PINS = ("Q9.5", "R110.1")
RATED_PEAK_AMPS = 30.0
# 80 % of the 40 V drain-source rating.
VDS_LIMIT = 32.0


@pytest.mark.parametrize("vbus", [16.8, 21.0], ids=["4S", "5S"])
def test_fets_stay_below_their_voltage_rating_at_rated_current(
    ng: kitest.Ngspice,
    design: kitest.Design,
    save_capture: Callable[[kitest.Capture, str], None],
    vbus: float,
) -> None:
    netlist = design.netlist(connections={pin: "bus_a" for pin in BUS_LOOP_PINS}).text()
    testbench = f"""
L_LOOP /VBUS bus_a {BUS_LOOP_HENRIES}
I_LOAD /PHASE_A /GND DC {RATED_PEAK_AMPS}
V_LA /MCU_PHASE_PWM.LOW_A /GND PWL(0 3.3 1u 3.3 1.005u 0 1 0)
V_HA /MCU_PHASE_PWM.HIGH_A /GND PWL(0 0 1u 0 1.005u 3.3 3u 3.3 3.005u 0 1 0)
.options method=gear reltol=1e-4
"""
    levels = {**BOARD, "/VBUS": vbus, "/MCU_PWM_EN": 3.3, "/~_OCP_FAULT_": 3.3}
    # The other phases stay low.
    levels |= {f"/MCU_PHASE_PWM.HIGH_{phase}": 0.0 for phase in "BC"}
    levels |= {f"/MCU_PHASE_PWM.LOW_{phase}": 3.3 for phase in "BC"}
    tr = ng.run_tran(
        netlist + testbench,
        [kitest.TranSource.dc(node, volts) for node, volts in levels.items()],
        kitest.Tran(step=0.5e-9, stop=4e-6),
    )
    # Both edges happen: the phase reaches the bus, then falls again.
    rise = tr.node("/PHASE_A").rises_through(vbus / 2, start=1e-6)
    tr.node("/PHASE_A").falls_through(vbus / 2, start=3e-6)

    # Drain to source inside each package.
    low = tr.between("xq12.d_int", "xq12.s_int").stays_below(VDS_LIMIT)
    high = tr.between("xq9.d_int", "xq9.s_int").stays_below(VDS_LIMIT)
    name = f"phase_drive_overshoot_{vbus:.0f}v"
    cap = tr.capture(name)
    cap.add_between("/vds_low_a", "xq12.d_int", "xq12.s_int")
    cap.add_between("/vds_high_a", "xq9.d_int", "xq9.s_int")
    cap.add_between("/vgs_ha", "/Phase_Drives/GHA", "/PHASE_A")
    cap.show("/MCU_PHASE_PWM.HIGH_A", "/vgs_ha", "/PHASE_A")
    cap.expect("/vds_low_a", low)
    cap.expect("/vds_high_a", high)
    save_capture(cap, name)

    assert rise < 2e-6
    assert low, f"low-side FET: {low}"
    assert high, f"high-side FET: {high}"
