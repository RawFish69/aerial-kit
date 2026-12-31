#!/usr/bin/env python3
"""Sizing calculations for the proposed AK ESC Rev A (standard library only).

    python3 hardware/overlays/ak-esc/rev-a/esc_calc.py

These are first-order estimates for a design that has not been built. Each
constant is marked [DS] (manufacturer datasheet), [REPO] (airframe YAML) or
[ASSUMED] (a choice or guess to confirm on the bench).
"""

from __future__ import annotations

import math
import re
from pathlib import Path

SPEC_DIR = (Path(__file__).resolve().parents[4]
            / "aerial_kit" / "airframes" / "multirotor_specs")

RHO = 1.225                 # kg/m^3 sea-level air
CELL_LOADED_V = 3.7         # [ASSUMED] per-cell voltage under load
CELL_FULL_V = 4.2           # [REPO]

# [ASSUMED] the airframe files give no pole counts.
POLE_PAIRS = {"micro_lr_quad": 6, "swarm_quad": 6, "fpv_quad_5in": 7,
              "research_hex": 14, "research_octo": 14}

# Design targets [ASSUMED from the table this script prints]
CONT_A = 35.0
BURST_A = 50.0              # for at most 10 s
MAX_ERPM = 300_000
PWM_HZ = 48_000
DEADTIME_S = 300e-9         # MCU-inserted; DRV8300 adds its own 200 ns floor [DS]
GVDD_V = 10.14              # TPS7A1601 output with 750k / 100k
RG_EXT = 10.0               # [ASSUMED] external gate resistor, ohm
DRV_SOURCE_A, DRV_SINK_A = 0.75, 1.5        # [DS] DRV8300 typical peaks
DRV_DT_MIN_NS, DRV_MATCH_NS = 150, 30       # [DS]
DRV_SLEW_LIMIT_V_PER_NS = 50.0              # [DS] DRV8300N (no internal diodes)
RDSON_HOT = 1.4             # [ASSUMED] hot-junction multiplier on max RDS(on)
SHUNT_OHM = 0.0005          # CSS2H-2512R-L500F [DS]
CSA_GAIN = 100.0            # INA181A3 [DS]
COPPER_OHM = 0.001          # [ASSUMED] board power path
AMBIENT_C = 35.0            # [ASSUMED]
FET_LIMIT_C = 110.0         # [ASSUMED] design limit, rated 175 C [DS]
BOARD_AREA_M2 = 2 * 0.050 * 0.030           # [ASSUMED] both faces of 50 x 30 mm

FETS = {
    # [DS] RDS(on) max at 10 V, Qg/Qgd/Qsw/Qg(th) typ, plateau, Qrr, Qoss, Vds
    "BSC014N04LS (40 V)": dict(vds=40, rds=1.4e-3, qg=61e-9, qgd=9.8e-9,
                               qsw=14e-9, qgth=6.9e-9, vpl=2.5, rg=0.9,
                               qrr=44e-9, qoss=54e-9, vsd=0.82),
    # Qoss, Qg(th) and Vsd for the 60 V part were not transcribed [ASSUMED]
    "BSC028N06NS (60 V)": dict(vds=60, rds=2.8e-3, qg=37e-9, qgd=7e-9,
                               qsw=12e-9, qgth=7e-9, vpl=4.6, rg=1.3,
                               qrr=29e-9, qoss=45e-9, vsd=0.9),
}
SELECTED_FET = "BSC014N04LS (40 V)"


def read_airframes():
    """Pull the few scalar keys needed from each airframe YAML."""
    out = []
    for path in sorted(SPEC_DIR.glob("*.yaml")):
        text = path.read_text(encoding="utf-8")

        def num(key):
            return float(re.search(rf"^\s*{key}:\s*([\d.eE+-]+)", text, re.M)[1])

        out.append(dict(
            name=path.stem, thrust=num("max_thrust_n"), dia=num("diameter_m"),
            cells=int(num("cells")), fom=num("figure_of_merit"),
            eta=num("drive_efficiency"),
            omega=num("physical_max_speed_rad_s")))
    return out


def motor_demand(a):
    """Momentum-theory input power, same model as the simulator battery."""
    area = math.pi * (a["dia"] / 2) ** 2
    watts = a["thrust"] ** 1.5 / math.sqrt(2 * RHO * area) / (a["fom"] * a["eta"])
    amps = watts / (a["cells"] * CELL_LOADED_V)
    rpm = a["omega"] * 60 / (2 * math.pi)
    return watts, amps, rpm, rpm * POLE_PAIRS[a["name"]]


def switching(fet, vbus):
    i_on = min(DRV_SOURCE_A, (GVDD_V - fet["vpl"]) / (RG_EXT + fet["rg"]))
    i_off = min(DRV_SINK_A, fet["vpl"] / (RG_EXT + fet["rg"]))
    t_on, t_off = fet["qsw"] / i_on, fet["qsw"] / i_off
    dvdt = vbus / (fet["qgd"] / i_on) / 1e9          # V/ns
    return t_on, t_off, dvdt


def turn_off_delay(fet):
    """Gate discharge from GVDD to threshold, minus the other gate's charge-up.

    Crude: full-swing gate charge at the current flowing at half GVDD, with the
    1 V threshold from the parts' Vgs(th) minimum region [ASSUMED].
    """
    r = RG_EXT + fet["rg"]
    discharge = (fet["qg"] - fet["qgth"]) / min(DRV_SINK_A, GVDD_V / 2 / r)
    charge = fet["qgth"] / min(DRV_SOURCE_A, (GVDD_V - 1.0) / r)
    return discharge - charge


def bridge_losses(fet, amps, vbus, pwm=PWM_HZ):
    """Six-step, one leg hard-switched with complementary PWM, full current."""
    t_on, t_off, _ = switching(fet, vbus)
    r_hot = fet["rds"] * RDSON_HOT
    return {
        "conduction": 2 * amps ** 2 * r_hot,
        "switching": 0.5 * vbus * amps * (t_on + t_off) * pwm,
        "dead time": fet["vsd"] * amps * 2 * DEADTIME_S * pwm,
        "Qrr + Qoss": vbus * (fet["qrr"] + 0.5 * fet["qoss"]) * pwm,
        "gate drive": 2 * fet["qg"] * GVDD_V * pwm,
        "shunt": amps ** 2 * SHUNT_OHM,
        "copper": amps ** 2 * COPPER_OHM,
    }


def max_current(fet, vbus, h_w_m2k):
    """Largest phase current whose board loss stays inside the temperature rise."""
    r_board = 1.0 / (h_w_m2k * BOARD_AREA_M2)
    budget = (FET_LIMIT_C - AMBIENT_C) / r_board
    lo, hi = 0.0, 200.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if sum(bridge_losses(fet, mid, vbus).values()) > budget:
            hi = mid
        else:
            lo = mid
    return lo


def worst_ripple_rms(i_full):
    """Input-capacitor RMS current for a propeller load (I ~ duty^2)."""
    return max(i_full * d * d * math.sqrt(d * (1 - d))
               for d in (i / 1000 for i in range(1, 1000)))


def cap_share(n_mlcc, pwm, i_rms, mlcc_f=10e-6, derate=0.5, esr=0.028):
    """Fundamental-only split between the MLCC bank and one electrolytic."""
    c_eff = n_mlcc * mlcc_f * derate                  # derate is [ASSUMED]
    x = 1 / (2 * math.pi * pwm * c_eff)
    return c_eff, i_rms * x / math.hypot(esr, x)


def bemf_ratios(r_top=22_000.0, r_bot=2_200.0, r_star=732.0):
    """Phase-sense ratio and virtual-neutral ratio (equal means balanced)."""
    phase = r_bot / (r_top + r_bot)
    neutral = (3 / r_top) / (3 / r_top + 1 / r_star)  # V_n / mean(Va, Vb, Vc)
    return phase, neutral


def main():
    vbus = 6 * CELL_FULL_V
    print("== Demand per motor from the airframe files (momentum theory) ==")
    print(f"{'airframe':15}{'cells':>6}{'W':>7}{'A':>7}{'rpm':>8}{'pp':>4}{'eRPM':>9}")
    for a in read_airframes():
        w, amps, rpm, erpm = motor_demand(a)
        print(f"{a['name']:15}{a['cells']:>6}{w:7.0f}{amps:7.1f}{rpm:8.0f}"
              f"{POLE_PAIRS[a['name']]:>4}{erpm:9.0f}")

    f_e = MAX_ERPM / 60
    step = 1 / (6 * f_e)
    print(f"\n== Timing at {MAX_ERPM} eRPM ==")
    print(f"electrical {f_e:.0f} Hz, commutation {6 * f_e / 1000:.0f} kHz, "
          f"step {step * 1e6:.1f} us, 30 deg delay {step / 2 * 1e6:.1f} us")
    print(f"PWM periods per step at {PWM_HZ / 1000:.0f} kHz: {step * PWM_HZ:.2f}; "
          f"TIM1 counts per PWM period at 64 MHz: {64e6 / PWM_HZ:.0f}")
    for rate in (300, 600, 1200):
        print(f"DShot{rate}: bit {1e3 / rate:.3f} us = "
              f"{64e3 / rate:.0f} timer counts at 64 MHz")

    for name, fet in FETS.items():
        t_on, t_off, dvdt = switching(fet, vbus)
        print(f"\n== {name} at {vbus:.1f} V, {PWM_HZ / 1000:.0f} kHz ==")
        print(f"edges on/off {t_on * 1e9:.0f}/{t_off * 1e9:.0f} ns, "
              f"turn-on dv/dt {dvdt:.1f} V/ns (driver limit "
              f"{DRV_SLEW_LIMIT_V_PER_NS:.0f})")
        need = turn_off_delay(fet) * 1e9 + DRV_MATCH_NS
        print(f"dead time needed ~{need:.0f} ns; programmed {DEADTIME_S * 1e9:.0f} ns; "
              f"driver floor {DRV_DT_MIN_NS} ns min")
        for amps in (CONT_A, BURST_A):
            losses = bridge_losses(fet, amps, vbus)
            parts = ", ".join(f"{k} {v:.2f}" for k, v in losses.items())
            print(f"{amps:.0f} A: total {sum(losses.values()):.1f} W ({parts})")
        hottest = (CONT_A ** 2 * fet["rds"] * RDSON_HOT
                   + bridge_losses(fet, CONT_A, vbus)["switching"]
                   + bridge_losses(fet, CONT_A, vbus)["dead time"])
        print(f"worst single FET (stalled step) at {CONT_A:.0f} A: {hottest:.1f} W")

    fet = FETS[SELECTED_FET]
    print(f"\n== Board thermal limit, {SELECTED_FET} "
          f"(ambient {AMBIENT_C:.0f} C, board {FET_LIMIT_C:.0f} C) ==")
    for label, h in (("still air", 10), ("gentle airflow", 30), ("prop wash", 75)):
        print(f"{label:15} h={h:3} W/m2K -> about {max_current(fet, vbus, h):.0f} A")

    i_rms = worst_ripple_rms(CONT_A)
    print(f"\n== Input ripple, worst duty at {CONT_A:.0f} A full-throttle current ==")
    print(f"total {i_rms:.1f} A rms; 35ZLH470 rating 1.76 A rms (105 C, 100 kHz)")
    for pwm in (48_000, 96_000):
        for n in (12, 20):
            c_eff, share = cap_share(n, pwm, i_rms)
            print(f"{n} x 10 uF ({c_eff * 1e6:.0f} uF effective), "
                  f"{pwm / 1000:.0f} kHz: electrolytic carries {share:.1f} A rms")

    print("\n== Current sense ==")
    mv_per_a = SHUNT_OHM * CSA_GAIN * 1000
    print(f"{mv_per_a:.0f} mV/A, full scale {3.3 / (mv_per_a / 1000):.0f} A, "
          f"1 LSB {3.3 / 4096 / (mv_per_a / 1000) * 1000:.0f} mA, "
          f"amp offset +/-{500e-6 / SHUNT_OHM:.0f} A, "
          f"shunt {BURST_A ** 2 * SHUNT_OHM:.2f} W at {BURST_A:.0f} A")

    print("\n== Regulators (junction rise, datasheet RthJA) ==")
    mcu_side_a = 0.025                                 # [ASSUMED] 3V3 load
    for label, n_fet, pwm in (("six-step 48 kHz", 2, 48_000),
                              ("3 legs 48 kHz", 6, 48_000),
                              ("3 legs 96 kHz", 6, 96_000)):
        load = n_fet * fet["qg"] * pwm + 0.0014 + mcu_side_a
        p = (vbus - GVDD_V) * load
        print(f"{label:16}: {load * 1000:.0f} mA (TPS7A16 limit 100), "
              f"{p:.2f} W, +{p * 66.2:.0f} K")
    p33 = (GVDD_V - 3.3) * mcu_side_a
    print(f"TLV767 3V3      : {p33:.2f} W, +{p33 * 77.7:.0f} K")
    print(f"TPS7A16 set point: {1.193 * (1 + 750 / 100):.2f} V")

    print("\n== Dividers ==")
    print(f"VBAT 100k/10k: {vbus / 11:.2f} V at 6S full, ADC clips at {3.3 * 11:.1f} V")
    phase, neutral = bemf_ratios()
    print(f"BEMF phase ratio {phase:.4f}, virtual neutral ratio {neutral:.4f}")
    print(f"BEMF pin at {vbus:.1f} V: {vbus * phase:.2f} V; at 40 V: {40 * phase:.2f} V")
    print(f"Comparator 20 mV max offset = {0.020 / phase:.2f} V at the motor phase")

    print("\n== Bootstrap ==")
    droop = fet["qg"] / 220e-9
    print(f"220 nF droop per cycle {droop:.2f} V; high side can stay on about "
          f"{220e-9 * 4.0 / (220e-6 + 100e-6) * 1000:.1f} ms (4 V allowance)")

    print("\n== Protection ==")
    v_br, v_c, i_pp = 31.9, 42.1, 14.3                 # [DS] SMBJ26A
    print(f"SMBJ26A crosses 40 V near {(40 - v_br) / (v_c - v_br) * i_pp:.0f} A "
          f"(linear estimate between max breakdown and clamp)")
    j, w = 8.0e-6, 3300.0                              # [REPO] 5-inch rotor
    cap = 0.5 * (470e-6 + 60e-6) * (32.0 ** 2 - vbus ** 2)
    print(f"5-inch rotor energy {0.5 * j * w * w:.0f} J vs {cap:.2f} J the capacitors "
          f"absorb from {vbus:.1f} to 32 V")


if __name__ == "__main__":
    main()
