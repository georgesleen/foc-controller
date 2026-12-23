"""kitest verification suite for pcb/src/5V_buck.kicad_sch (TPS54160DGQR)."""

from __future__ import annotations

import cmath
import math
from pathlib import Path
from typing import Callable

import kitest
import pytest

SCHEMATIC = Path(__file__).resolve().parents[1] / "src" / "5V_buck.kicad_sch"


@pytest.fixture(scope="session")
def netlist() -> str:
    design = kitest.export_design(str(SCHEMATIC))
    nl = design.netlist()
    assert nl.defaulted() == [], f"unexpected defaulted SPICE models: {nl.defaulted()}"
    return nl.text()


@pytest.mark.parametrize(
    ("vin", "r_load"),
    [
        (7.0, 50.0),   # 7 V min bus, 100 mA light load
        (16.8, 16.7),  # 4S nominal bus, 300 mA typical FOC load
        (22.8, 5.0),   # 5S max bus, 1.0 A heavy load
    ],
)
def test_dc_regulation_across_line_and_load(
    ng: kitest.Ngspice,
    netlist: str,
    vin: float,
    r_load: float,
) -> None:
    tb = netlist + f"\nR_LOAD /5V /GND {r_load}\n"
    op = ng.run_op(
        tb,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/VIN", vin),
        ],
    )
    # Vout = 0.800 V * (1 + 27k / 5.1k) = 5.035 V.
    assert op.node("/5V").near(5.035, kitest.Tolerance.percent(1.0))
    assert op.node("/VSENSE").near(0.800, kitest.Tolerance.percent(1.0))


def test_ss_pin_grounded_disables_output(ng: kitest.Ngspice, netlist: str) -> None:
    # Regression guard: pulling SS/TR to GND clamps internal V_REF to 0 V.
    assert "unconnected-_U10-SS/TR-Pad4_" in netlist
    tb = (
        netlist.replace("unconnected-_U10-SS/TR-Pad4_", "/GND")
        + "\nR_LOAD /5V /GND 50\n"
    )
    op = ng.run_op(
        tb,
        [
            kitest.DcSupply("/GND", 0.0),
            kitest.DcSupply("/VIN", 16.8),
        ],
    )
    assert op.node("/5V").near(0.0, kitest.Tolerance.abs(0.05))


def test_open_loop_bode_stability(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # Break the feedback loop at AC only (1 kH / 1 kF Middlebrook injection)
    # so DC stays closed-loop at 5.035 V while AC measures open-loop T(jw).
    assert "R34 /5V /VSENSE 2.7e4" in netlist
    tb = (
        netlist.replace("R34 /5V /VSENSE 2.7e4", "R34 fb_top /VSENSE 2.7e4")
        + "\n"
        + "L_LOOP /5V fb_top 1e3\n"
        + "C_INJ fb_inj fb_top 1e3\n"
        + "R_LOAD /5V /GND 10\n"  # 0.5 A nominal load
        + "E_LOOP /loop_gain /GND /GND /5V 1.0\n"  # T(jw) = -V(/5V) / V(fb_top)
    )
    spectra = ng.run_ac(
        tb,
        [
            kitest.AcSupply("/GND").bias(0.0).magnitude(0.0),
            kitest.AcSupply("/VIN").bias(16.8).magnitude(0.0),
            kitest.AcSupply("fb_inj").bias(0.0).magnitude(1.0),
        ],
        kitest.Ac(kitest.Sweep.Dec, points=40, fstart=10.0, fstop=1e6),
    )

    resp = spectra.node("/loop_gain")
    freqs = resp.frequency()
    vals = resp.values()
    gains_db = [20.0 * math.log10(max(abs(v), 1e-18)) for v in vals]

    # Low-frequency DC loop gain should be high (> 50 dB at 10 Hz).
    assert resp.gain_db_at(10.0) > 50.0, f"low-freq gain too low: {resp.gain_db_at(10.0):.1f} dB"

    # Find 0 dB unity-gain crossover frequency via log-linear interpolation.
    fc = None
    pm_deg = None
    for i in range(len(freqs) - 1):
        if gains_db[i] >= 0.0 >= gains_db[i + 1]:
            frac = gains_db[i] / (gains_db[i] - gains_db[i + 1])
            fc = freqs[i] * ((freqs[i + 1] / freqs[i]) ** frac)
            p0 = math.degrees(cmath.phase(vals[i]))
            p1 = math.degrees(cmath.phase(vals[i + 1]))
            # Unwrap small step across -180/+180 if needed.
            if p1 - p0 > 180.0:
                p1 -= 360.0
            elif p1 - p0 < -180.0:
                p1 += 360.0
            phase_at_fc = p0 + frac * (p1 - p0)
            pm_deg = 180.0 + phase_at_fc
            break

    cap = spectra.capture("5v_buck_bode")
    cap.show("/LOOP_GAIN")
    save_capture(cap, "5v_buck_bode")

    # Native 2D s-plane pole-zero extraction + closed-loop stability check.
    pz = resp.pole_zero()
    stable_check = pz.is_stable(min_damping=0.7)
    pz_cap = pz.capture("5v_buck_pz")
    pz_cap.expect("/loop_gain", stable_check)
    save_capture(pz_cap, "5v_buck_pz")

    assert stable_check, str(stable_check)
    assert fc is not None and pm_deg is not None, "loop gain never crossed 0 dB"
    # Crossover comfortably below f_sw/10 (~76 kHz) with generous phase margin.
    assert 15e3 <= fc <= 60e3, f"crossover f_c={fc/1e3:.1f} kHz outside 15..60 kHz"
    assert pm_deg >= 55.0, f"phase margin {pm_deg:.1f} deg < 55 deg (f_c={fc/1e3:.1f} kHz)"


def test_transient_load_step(
    ng: kitest.Ngspice,
    netlist: str,
    save_capture: Callable[[kitest.Capture, str], None],
) -> None:
    # Step load current from 100 mA to 600 mA and back to 100 mA.
    tb = (
        netlist
        + "\nR_BASE /5V /GND 50\n"  # 100 mA steady baseline
        + "I_STEP /5V /GND PULSE(0 0.5 0.5m 10u 10u 1.0m 5.0m)\n"
    )
    tr = ng.run_tran(
        tb,
        [
            kitest.TranSource.dc("/GND", 0.0),
            kitest.TranSource.dc("/VIN", 16.8),
        ],
        kitest.Tran(step=5e-6, stop=2.5e-3),
    )

    v5_sig = tr.node("/5V")
    settle_check = v5_sig.settles_to(
        5.035, kitest.Tolerance.percent(1.0), window=0.5e-3
    )
    over_check = v5_sig.overshoot_within(5.035, kitest.Tolerance.abs(0.25))
    under_check = v5_sig.undershoot_within(5.035, kitest.Tolerance.abs(0.25))

    cap = tr.capture("5v_buck_load_step")
    cap.expect("/5V", settle_check)
    cap.expect("/5V", over_check)
    cap.expect("/5V", under_check)
    save_capture(cap, "5v_buck_load_step")

    assert settle_check, str(settle_check)
    assert over_check, str(over_check)
    assert under_check, str(under_check)
