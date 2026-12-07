"""Vectorized Python replication of the MATLAB V3 confirmatory simulation.

The equations and controller logic follow the checked-in MATLAB source.  The
script uses paired seed-varying scenarios, writes online metrics and decimated
raw traces, audits non-degenerate seed variation, performs paired statistics,
and creates summary tables/figures.  Every output is SIMULATED.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "05_data" / "raw" / "batch_confirmatory_v3_python"
PROCESSED = ROOT / "05_data" / "processed"
ANALYSIS = ROOT / "06_analysis"
FIGURES = ROOT / "07_figures" / "confirmatory_v3"
REPORTS = ROOT / "09_reports"
CONTROLLERS = ("B0", "B1", "B2", "B3", "B4", "P")
SCENARIOS = ("S1", "S2", "S3", "S4", "S5", "S6", "S7")
DT = 1.0e-4
OUTER_STEPS = 200


def seeds_for(scenario: str) -> list[int]:
    if scenario == "S1":
        return list(range(21001, 21004))
    if scenario == "S6":
        return list(range(22001, 22101))
    if scenario == "S7":
        return list(range(23001, 23031))
    return list(range(21001, 21031))


def one_draw(scenario: str, seed: int) -> dict[str, float | int | str]:
    rng = np.random.Generator(np.random.MT19937(seed))
    d: dict[str, float | int | str] = {
        "scenario_id": scenario, "seed": seed, "path": "figure8",
        "path_speed": 0.45, "vdc_scale": 1.0, "mass_scale": 1.0,
        "inertia_scale": 1.0, "slip_ood": 0,
        "t1": 1e9, "t2": 1e9, "aux_W": 0.0, "relief": 0.0,
        "mu0": 0.80, "mu_l_final": 0.80, "mu_r_final": 0.80,
        "mu_l_mean": 0.80, "mu_r_mean": 0.80,
        "mu_l_amp": 0.0, "mu_r_amp": 0.0,
        "force_amp": 0.0, "moment_amp": 0.0, "phase": 0.0,
    }
    if scenario == "S1":
        d["path"] = {21001: "figure8", 21002: "circle"}.get(seed, "s")
    elif scenario == "S2":
        d["path"] = "circle"
        d["vdc_scale"] = 0.75 + 0.15 * rng.random()
        d["t1"] = 0.55 + 0.30 * rng.random()
        d["t2"] = float(d["t1"]) + 0.55 + 0.35 * rng.random()
        d["aux_W"] = 750.0 + 350.0 * rng.random()
        d["relief"] = 0.40 + 0.20 * rng.random()
    elif scenario == "S3":
        d["path"] = "s"
        d["path_speed"] = 0.55 + 0.20 * rng.random()
        d["mu0"] = 0.72 + 0.14 * rng.random()
        d["mu_l_final"] = 0.03 + 0.05 * rng.random()
        d["mu_r_final"] = 0.08 + 0.08 * rng.random()
        d["t1"] = 0.65 + 0.30 * rng.random()
    elif scenario == "S4":
        d["mass_scale"] = 1.0 + 0.3 * (2.0 * rng.random() - 1.0)
        d["inertia_scale"] = 1.0 + 0.3 * (2.0 * rng.random() - 1.0)
        d["phase"] = 2.0 * np.pi * rng.random()
        d["force_amp"] = 0.6 + 0.4 * rng.random()
        d["moment_amp"] = 0.06 + 0.04 * rng.random()
    elif scenario == "S5":
        d["path"] = "s"
        d["path_speed"] = 0.30 + 0.25 * rng.random()
    elif scenario == "S6":
        d["path"] = "circle"
        d["vdc_scale"] = 0.70 + 0.10 * rng.random()
        d["mu0"] = 0.66 + 0.12 * rng.random()
        d["mu_l_final"] = 0.18 + 0.12 * rng.random()
        d["mu_r_final"] = 0.30 + 0.15 * rng.random()
        d["t1"] = 0.50 + 0.30 * rng.random()
        d["aux_W"] = 900.0 + 400.0 * rng.random()
        d["force_amp"] = 0.8 + 0.4 * rng.random()
        d["moment_amp"] = 0.08 + 0.08 * rng.random()
        d["phase"] = 2.0 * np.pi * rng.random()
    elif scenario == "S7":
        d["path"] = "unseen"
        d["path_speed"] = 0.47 + 0.10 * rng.random()
        d["mu_l_mean"] = 0.60 + 0.12 * rng.random()
        d["mu_r_mean"] = 0.52 + 0.14 * rng.random()
        d["mu_l_amp"] = 0.08 + 0.07 * rng.random()
        d["mu_r_amp"] = 0.07 + 0.06 * rng.random()
        d["force_amp"] = 1.2 + 0.6 * rng.random()
        d["moment_amp"] = 0.10 + 0.10 * rng.random()
        d["phase"] = 2.0 * np.pi * rng.random()
        d["slip_ood"] = 1
    return d


def build_runs(smoke: bool) -> tuple[list[dict], np.ndarray, np.ndarray]:
    draws = []
    for scenario in SCENARIOS:
        selected = seeds_for(scenario)
        if smoke:
            selected = selected[:1]
        for seed in selected:
            draw = one_draw(scenario, seed)
            for controller_code, controller in enumerate(CONTROLLERS):
                row = dict(draw)
                row["controller_id"] = controller
                row["controller_code"] = controller_code
                row["run_id"] = f"{controller}_{scenario}_{seed:05d}"
                draws.append(row)
    controllers = np.array([int(row["controller_code"]) for row in draws], dtype=np.int8)
    scenario_codes = np.array([SCENARIOS.index(str(row["scenario_id"])) for row in draws], dtype=np.int8)
    return draws, controllers, scenario_codes


def build_long_mission_runs() -> tuple[list[dict], np.ndarray, np.ndarray]:
    draws = []
    for scenario in SCENARIOS:
        selected = seeds_for(scenario) if scenario == "S1" else seeds_for(scenario)[:10]
        for seed in selected:
            draw = one_draw(scenario, seed)
            for controller_code, controller in enumerate(CONTROLLERS):
                row = dict(draw)
                row["controller_id"] = controller
                row["controller_code"] = controller_code
                row["run_id"] = f"LONG20_{controller}_{scenario}_{seed:05d}"
                draws.append(row)
    controllers = np.array([int(row["controller_code"]) for row in draws], dtype=np.int8)
    scenario_codes = np.array([SCENARIOS.index(str(row["scenario_id"])) for row in draws], dtype=np.int8)
    return draws, controllers, scenario_codes


def arrays(draws: list[dict]) -> dict[str, np.ndarray]:
    keys = [
        "path_speed", "vdc_scale", "mass_scale", "inertia_scale", "slip_ood",
        "t1", "t2", "aux_W", "relief", "mu0", "mu_l_final",
        "mu_r_final", "mu_l_mean", "mu_r_mean", "mu_l_amp", "mu_r_amp",
        "force_amp", "moment_amp", "phase",
    ]
    out = {key: np.array([float(row[key]) for row in draws]) for key in keys}
    out["path_code"] = np.array(
        [{"figure8": 0, "circle": 1, "s": 2, "unseen": 3}[str(row["path"])] for row in draws],
        dtype=np.int8,
    )
    out["scenario_code"] = np.array([SCENARIOS.index(str(row["scenario_id"])) for row in draws], dtype=np.int8)
    return out


def reference(t: float, p: dict[str, np.ndarray]) -> tuple[np.ndarray, ...]:
    speed = p["path_speed"]
    code = p["path_code"]
    n = len(speed)
    X = np.empty(n); Y = np.empty(n); psi = np.empty(n); vel = np.empty(n); yaw = np.empty(n)
    circle = code == 1
    X[circle] = np.sin(speed[circle] * t)
    Y[circle] = 1.0 - np.cos(speed[circle] * t)
    psi[circle] = speed[circle] * t
    vel[circle] = speed[circle]
    yaw[circle] = speed[circle]
    other = ~circle
    amp = np.where((code == 2), 0.55, 0.65)
    arg = 0.55 * speed * t
    X[other] = speed[other] * t
    Y[other] = amp[other] * np.sin(arg[other])
    dY = amp * 0.55 * speed * np.cos(arg)
    ddY = -amp * (0.55 ** 2) * speed ** 2 * np.sin(arg)
    vel[other] = np.sqrt(speed[other] ** 2 + dY[other] ** 2)
    psi[other] = np.arctan2(dY[other], speed[other])
    yaw[other] = speed[other] * ddY[other] / np.maximum(speed[other] ** 2 + dY[other] ** 2, 1e-9)
    psi = np.arctan2(np.sin(psi), np.cos(psi))
    return X, Y, psi, vel, yaw


def environment(t: float, p: dict[str, np.ndarray]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    n = len(p["t1"])
    sc = p["scenario_code"]
    mu_l = np.full(n, 0.80); mu_r = np.full(n, 0.80)
    aux = np.zeros(n); force = np.zeros(n); moment = np.zeros(n)
    s2 = sc == 1
    aux[s2] = p["aux_W"][s2] * ((t > p["t1"][s2]) - p["relief"][s2] * (t > p["t2"][s2]))
    s3 = sc == 2
    after = t > p["t1"][s3]
    mu_l[s3] = p["mu0"][s3] + (p["mu_l_final"][s3] - p["mu0"][s3]) * after
    mu_r[s3] = p["mu0"][s3] + (p["mu_r_final"][s3] - p["mu0"][s3]) * after
    s4 = sc == 3
    force[s4] = p["force_amp"][s4] * np.sin(0.7 * t + p["phase"][s4])
    moment[s4] = p["moment_amp"][s4] * np.cos(0.5 * t + 0.5 * p["phase"][s4])
    s6 = sc == 5
    after = t > p["t1"][s6]
    mu_l[s6] = p["mu0"][s6] + (p["mu_l_final"][s6] - p["mu0"][s6]) * after
    mu_r[s6] = p["mu0"][s6] + (p["mu_r_final"][s6] - p["mu0"][s6]) * after
    aux[s6] = p["aux_W"][s6] * after
    force[s6] = p["force_amp"][s6] * np.sin(1.3 * t + p["phase"][s6])
    moment[s6] = p["moment_amp"][s6] * np.cos(0.8 * t + 0.5 * p["phase"][s6])
    s7 = sc == 6
    mu_l[s7] = p["mu_l_mean"][s7] + p["mu_l_amp"][s7] * np.sin(1.7 * t + p["phase"][s7])
    mu_r[s7] = p["mu_r_mean"][s7] + p["mu_r_amp"][s7] * np.cos(1.1 * t + 0.5 * p["phase"][s7])
    force[s7] = p["force_amp"][s7] * np.sign(np.sin(2.3 * t + p["phase"][s7]))
    moment[s7] = p["moment_amp"][s7] * np.sign(np.cos(1.7 * t + 0.5 * p["phase"][s7]))
    return np.column_stack((mu_l, mu_r)), aux, np.column_stack((force, moment))


def geometric(x: np.ndarray, ref: tuple[np.ndarray, ...]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    Xr, Yr, psir, vr, rr = ref
    dx = Xr - x[:, 9]; dy = Yr - x[:, 10]; psi = x[:, 11]
    ex = np.cos(psi) * dx + np.sin(psi) * dy
    ey = -np.sin(psi) * dx + np.cos(psi) * dy
    ep = np.arctan2(np.sin(psir - psi), np.cos(psir - psi))
    vc = np.clip(vr + 0.8 * ex, 0.0, 1.0)
    rc = np.clip(rr + 1.8 * ey + 1.2 * ep, -2.0, 2.0)
    omega_ref = np.column_stack((vc - 0.2 * rc, vc + 0.2 * rc)) / 0.10
    return omega_ref, vc, rc


def local_cost(u: np.ndarray, omega: np.ndarray, omega_ref: np.ndarray, v: np.ndarray,
               yaw: np.ndarray, vdc: np.ndarray, mu: np.ndarray,
               use_energy: np.ndarray, use_slip: np.ndarray, robust: np.ndarray) -> np.ndarray:
    wk = omega.copy(); vk = v.copy(); rk = yaw.copy(); v0 = v.copy()
    cost = np.zeros(len(v))
    for k in range(u.shape[2]):
        tau = u[:, :, k]
        wk = wk + 0.02 * (tau - 0.01 * wk) / 0.022
        vk = vk + 0.02 * (np.sum(tau, axis=1) / (0.10 * 20.0) - 0.05 * vk * np.abs(vk) / 20.0)
        rk = rk + 0.02 * (0.40 / (2.0 * 0.8)) * (tau[:, 1] - tau[:, 0])
        cost += 4.0 * np.sum((wk - omega_ref) ** 2, axis=1)
        cost += 0.08 * np.sum(tau ** 2, axis=1) + 1.5 * (vk - v0) ** 2 + 0.5 * rk ** 2
        energy = 0.8 * np.sum(np.abs(tau * wk), axis=1) / np.maximum(vdc, 1.0)
        slip = np.sum(np.maximum(0.0, np.abs(0.10 * wk - vk[:, None]) - 0.02) ** 2 / np.maximum(mu, 0.05), axis=1)
        robust_cost = 1.2 * np.sum(np.maximum(0.0, np.abs(tau) - 2.55) ** 2, axis=1)
        cost += use_energy * energy + use_slip * 8.0 * slip + robust * robust_cost
    return cost


def outer_step(x: np.ndarray, t: float, controller: np.ndarray, p: dict[str, np.ndarray],
               wheel_integral: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    ref = reference(t, p)
    omega_ref, _, _ = geometric(x, ref)
    omega = x[:, 14:16]; vdc = x[:, 2]
    mu, _, _ = environment(t, p)
    tau = np.zeros((len(x), 2))
    b0 = controller == 0
    err = omega_ref[b0] - omega[b0]
    wheel_integral[b0] += 0.02 * err
    tau[b0] = np.clip(0.12 * err + 0.8 * wheel_integral[b0], -3.0, 3.0)
    b1 = controller == 1
    raw = np.clip(0.18 * (omega_ref[b1] - omega[b1]), -3.0, 3.0)
    lim = 0.10 * np.maximum(vdc[b1], 1.0)
    tau[b1] = np.clip(raw, -lim[:, None], lim[:, None])
    pred_idx = np.flatnonzero(controller >= 2)
    if len(pred_idx):
        code = controller[pred_idx]
        om = omega[pred_idx]; omref = omega_ref[pred_idx]
        vv = x[pred_idx, 12]; rr = x[pred_idx, 13]
        vd = vdc[pred_idx]; mm = mu[pred_idx]
        initial = np.clip(0.22 * (omref - om), -3.0, 3.0)
        robust = code == 5
        tighten = np.ones(len(code))
        min_mu = np.min(mm, axis=1)
        tighten[robust] = 1.0 - 0.18 * (1.0 + np.maximum(0.0, 0.8 - min_mu[robust]))
        ulim = np.minimum(3.0 * tighten, 0.10 * np.maximum(vd, 1.0))
        severe = robust & ((vd < 38.0) | (min_mu < 0.25))
        ulim[severe] *= 0.75
        u = np.repeat(initial[:, :, None], 3, axis=2)
        u = np.clip(u, -ulim[:, None, None], ulim[:, None, None])
        use_energy = ((code == 3) | (code == 5)).astype(float)
        use_slip = ((code == 4) | (code == 5)).astype(float)
        robust_float = robust.astype(float)
        for _ in range(8):
            base = local_cost(u, om, omref, vv, rr, vd, mm, use_energy, use_slip, robust_float)
            grad = np.zeros_like(u)
            for a in range(2):
                for b in range(3):
                    up = u.copy()
                    up[:, a, b] = np.minimum(ulim, up[:, a, b] + 1.0e-3)
                    grad[:, a, b] = (local_cost(up, om, omref, vv, rr, vd, mm, use_energy, use_slip, robust_float) - base) / 1.0e-3
            u = np.clip(u - 0.08 * grad, -ulim[:, None, None], ulim[:, None, None])
        tau[pred_idx] = u[:, :, 0]
    return tau, wheel_integral


def foc_step(x: np.ndarray, tau: np.ndarray, integ: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    n = len(x)
    imeas = np.empty((n, 2, 2))
    imeas[:, 0, :] = x[:, 3:5]
    imeas[:, 1, :] = x[:, 6:8]
    omega = x[:, 14:16]
    iref = np.zeros_like(imeas)
    iref[:, :, 1] = tau / 0.48
    norms = np.linalg.norm(iref, axis=2)
    scales = np.minimum(1.0, 30.0 / np.maximum(norms, 1e-30))
    iref *= scales[:, :, None]
    err = iref - imeas
    omega_e = 4.0 * omega
    ff = np.empty_like(imeas)
    ff[:, :, 0] = -omega_e * 0.0015 * imeas[:, :, 1]
    ff[:, :, 1] = omega_e * (0.0015 * imeas[:, :, 0] + 0.08)
    kp = 0.0015 * 2.0 * np.pi * 300.0
    ki = 0.35 * 2.0 * np.pi * 300.0
    unsat = kp * err + integ + ff
    unorm = np.linalg.norm(unsat, axis=2)
    ulim = x[:, 2] / np.sqrt(3.0)
    uscale = np.minimum(1.0, ulim[:, None] / np.maximum(unorm, 1e-30))
    u = unsat * uscale[:, :, None]
    integ_new = integ + DT * (ki * err + 2.0 * np.pi * 100.0 * (u - unsat))
    inorm = np.linalg.norm(integ_new, axis=2)
    ilim = 2.0 * 48.0 / np.sqrt(3.0)
    iscale = np.minimum(1.0, ilim / np.maximum(inorm, 1e-30))
    integ_new *= iscale[:, :, None]
    return u, integ_new


def rhs(x: np.ndarray, u: np.ndarray, t: float, p: dict[str, np.ndarray], aux: bool = False):
    dx = np.zeros_like(x)
    vdc = x[:, 2]; ids = np.column_stack((x[:, 3], x[:, 6])); iqs = np.column_stack((x[:, 4], x[:, 7])); omega = x[:, 14:16]
    omega_e = 4.0 * omega
    ud = u[:, :, 0]; uq = u[:, :, 1]
    did = (ud - 0.35 * ids + omega_e * 0.0015 * iqs) / 0.0015
    diq = (uq - 0.35 * iqs - omega_e * (0.0015 * ids + 0.08)) / 0.0015
    torque_e = 1.5 * 4.0 * 0.08 * iqs
    motor_power = 1.5 * (ud * ids + uq * iqs)
    dc_power = np.where(motor_power >= 0.0, motor_power / 0.97, motor_power * 0.90)
    mu, auxiliary, disturbance = environment(t, p)
    iload = (np.sum(dc_power, axis=1) + auxiliary) / np.maximum(vdc, 1.0)
    voc = 42.0 + 10.8 * np.clip(x[:, 0], 0.0, 1.0)
    ib = (voc - x[:, 1] - vdc) / 0.08
    dx[:, 0] = -ib / (3600.0 * 20.0)
    dx[:, 1] = -x[:, 1] / (0.03 * 2000.0) + ib / 2000.0
    dx[:, 2] = (ib - iload) / 0.02
    dx[:, 3] = did[:, 0]; dx[:, 4] = diq[:, 0]; dx[:, 5] = omega_e[:, 0]
    dx[:, 6] = did[:, 1]; dx[:, 7] = diq[:, 1]; dx[:, 8] = omega_e[:, 1]
    v = x[:, 12]; yaw = x[:, 13]
    wheel_v = np.column_stack((v - 0.2 * yaw, v + 0.2 * yaw))
    rel = 0.10 * omega - wheel_v
    denominator = np.maximum(np.maximum(np.abs(wheel_v), np.abs(0.10 * omega)), 0.05)
    slip = rel / denominator
    raw = 180.0 * slip
    ood = p["slip_ood"].astype(bool)
    raw[ood] *= 1.0 - 0.35 * slip[ood] ** 2
    mass = 20.0 * p["mass_scale"]
    force_limit = mu * (0.5 * mass * 9.81)[:, None]
    force = np.clip(raw, -force_limit, force_limit)
    rolling = 0.02 * mass * 9.81 * np.where(np.abs(v) < 1e-9, 0.0, np.sign(v))
    drag = 0.05 * v * np.abs(v)
    dx[:, 9] = v * np.cos(x[:, 11]); dx[:, 10] = v * np.sin(x[:, 11]); dx[:, 11] = yaw
    dx[:, 12] = (np.sum(force, axis=1) - rolling - drag + disturbance[:, 0]) / mass
    iz = 0.8 * p["inertia_scale"]
    dx[:, 13] = (0.2 * (force[:, 1] - force[:, 0]) - 0.04 * yaw + disturbance[:, 1]) / iz
    jw = 0.022 * p["mass_scale"]
    dx[:, 14:16] = (torque_e - 0.10 * force - 0.01 * omega) / jw[:, None]
    if aux:
        return dx, vdc * ib, np.sum(force * rel, axis=1)
    return dx


def log_metrics(x: np.ndarray, ref: tuple[np.ndarray, ...], tau: np.ndarray,
                pb: np.ndarray, ps: np.ndarray, acc: dict[str, np.ndarray], first: bool):
    dx = x[:, 9] - ref[0]; dy = x[:, 10] - ref[1]
    pos2 = dx * dx + dy * dy
    heading = np.arctan2(np.sin(x[:, 11] - ref[2]), np.cos(x[:, 11] - ref[2]))
    cross = dy * np.cos(ref[2]) - dx * np.sin(ref[2])
    acc["pos_sum"] += pos2; acc["head_sum"] += heading ** 2; acc["cross_sum"] += cross ** 2
    acc["pos_max"] = np.maximum(acc["pos_max"], np.sqrt(pos2))
    acc["min_vdc"] = np.minimum(acc["min_vdc"], x[:, 2])
    acc["current_sum"] += x[:, 4] ** 2 + x[:, 7] ** 2
    acc["torque_sum"] += np.sum(tau ** 2, axis=1)
    acc["sat_count"] += np.sum(np.abs(tau) >= 2.97, axis=1)
    acc["violation_sum"] += np.sum(np.maximum(0.0, np.abs(tau) - 3.0), axis=1)
    if not first:
        acc["distance"] += 0.5 * DT * (np.abs(acc["prev_v"]) + np.abs(x[:, 12]))
        acc["energy"] += 0.5 * DT * (np.maximum(acc["prev_pb"], 0.0) + np.maximum(pb, 0.0))
        acc["slip_energy"] += 0.5 * DT * (np.maximum(acc["prev_ps"], 0.0) + np.maximum(ps, 0.0))
    acc["prev_v"] = x[:, 12].copy(); acc["prev_pb"] = pb.copy(); acc["prev_ps"] = ps.copy()


def simulate(smoke: bool, run_set=None, t_end_override=None, write_trace=True) -> tuple[list[dict], list[dict]]:
    draws, controller, _ = build_runs(smoke) if run_set is None else run_set
    p = arrays(draws); n = len(draws); t_end = (0.20 if smoke else 3.0) if t_end_override is None else float(t_end_override)
    n_steps = int(math.floor(t_end / DT)) + 1
    x = np.zeros((n, 16)); x[:, 0] = 0.80; x[:, 2] = 50.64 * p["vdc_scale"]
    tau = np.zeros((n, 2)); wheel_integral = np.zeros((n, 2)); foc_integral = np.zeros((n, 2, 2))
    acc = {name: np.zeros(n) for name in ["pos_sum", "head_sum", "cross_sum", "pos_max", "current_sum", "torque_sum", "sat_count", "violation_sum", "distance", "energy", "slip_energy", "prev_v", "prev_pb", "prev_ps"]}
    acc["min_vdc"] = np.full(n, np.inf)
    RAW.mkdir(parents=True, exist_ok=True)
    trace = None
    if not smoke and write_trace:
        trace = np.lib.format.open_memmap(RAW / "decimated_traces_v3.npy", mode="w+", dtype="float32", shape=((n_steps - 1) // 10 + 1, n, 11))
    snap = 0; start = time.perf_counter()
    for k in range(n_steps - 1):
        t = k * DT
        if k % OUTER_STEPS == 0:
            tau, wheel_integral = outer_step(x, t, controller, p, wheel_integral)
        u, foc_integral = foc_step(x, tau, foc_integral)
        k1, pb, ps = rhs(x, u, t, p, aux=True)
        ref = reference(t, p)
        log_metrics(x, ref, tau, pb, ps, acc, first=(k == 0))
        if trace is not None and k % 10 == 0:
            trace[snap] = np.column_stack((x[:, 9:16], pb, ps, tau)).astype("float32"); snap += 1
        k2 = rhs(x + 0.5 * DT * k1, u, t + 0.5 * DT, p)
        k3 = rhs(x + 0.5 * DT * k2, u, t + 0.5 * DT, p)
        k4 = rhs(x + DT * k3, u, t + DT, p)
        x += (DT / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        if k and k % 5000 == 0:
            print(f"step={k}/{n_steps-1} elapsed_s={time.perf_counter()-start:.1f}", flush=True)
    t = (n_steps - 1) * DT
    zero_u = np.zeros((n, 2, 2)); _, pb, ps = rhs(x, zero_u, t, p, aux=True)
    ref = reference(t, p); log_metrics(x, ref, tau, pb, ps, acc, first=False)
    if trace is not None:
        trace[snap] = np.column_stack((x[:, 9:16], pb, ps, tau)).astype("float32"); trace.flush()
    metrics = []
    for i, run in enumerate(draws):
        metrics.append({
            "evidence_label": "SIMULATED", "runtime": "PYTHON_V3_REPLICATION",
            "controller_id": run["controller_id"], "scenario_id": run["scenario_id"],
            "seed": run["seed"], "run_id": run["run_id"],
            "position_rmse": math.sqrt(acc["pos_sum"][i] / n_steps),
            "position_max": acc["pos_max"][i],
            "heading_rmse": math.sqrt(acc["head_sum"][i] / n_steps),
            "cross_track_rmse": math.sqrt(acc["cross_sum"][i] / n_steps),
            "distance_m": acc["distance"][i], "energy_J": acc["energy"][i],
            "energy_Wh_per_m": acc["energy"][i] / 3600.0 / max(acc["distance"][i], 1e-9),
            "slip_energy_J": acc["slip_energy"][i], "min_vdc_V": acc["min_vdc"][i],
            "current_rms_A": math.sqrt(acc["current_sum"][i] / n_steps),
            "torque_rms_Nm": math.sqrt(acc["torque_sum"][i] / (2.0 * n_steps)),
            "saturation_fraction": acc["sat_count"][i] / (2.0 * n_steps),
            "violation_magnitude": acc["violation_sum"][i] / (2.0 * n_steps),
            "fallback_fraction": 0.0, "numerical_failure": int(not np.all(np.isfinite(x[i]))),
            "sample_period_s": DT, "task_time_s": t_end,
        })
    print(f"simulated_runs={n} elapsed_s={time.perf_counter()-start:.1f}")
    return draws, metrics


def write_csv(path: Path, rows: list[dict]):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader(); writer.writerows(rows)


def read_csv_with_numbers(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    for row in rows:
        for key, value in tuple(row.items()):
            try:
                row[key] = float(value)
            except (TypeError, ValueError):
                pass
    return rows


def percentile(values, q):
    return float(np.percentile(np.asarray(values, float), q))


def wilcoxon_two_sided(differences) -> float:
    """Two-sided paired Wilcoxon p-value without a SciPy dependency."""
    diff = np.asarray(differences, dtype=float)
    diff = diff[np.isfinite(diff) & (diff != 0.0)]
    n = len(diff)
    if n == 0:
        return 1.0

    absolute = np.abs(diff)
    order = np.argsort(absolute, kind="mergesort")
    ranks = np.empty(n, dtype=float)
    tie_sizes = []
    start = 0
    while start < n:
        end = start + 1
        while end < n and absolute[order[end]] == absolute[order[start]]:
            end += 1
        ranks[order[start:end]] = 0.5 * (start + 1 + end)
        tie_sizes.append(end - start)
        start = end

    w_plus = float(np.sum(ranks[diff > 0.0]))
    if n <= 50 and all(size == 1 for size in tie_sizes):
        total_rank = n * (n + 1) // 2
        counts = np.zeros(total_rank + 1, dtype=np.int64)
        counts[0] = 1
        reached = 0
        for rank in range(1, n + 1):
            counts[rank:reached + rank + 1] += counts[:reached + 1]
            reached += rank
        lower = min(w_plus, total_rank - w_plus)
        return min(1.0, 2.0 * float(np.sum(counts[:int(math.floor(lower)) + 1])) / (2.0 ** n))

    mean = n * (n + 1) / 4.0
    variance = n * (n + 1) * (2 * n + 1) / 24.0
    variance -= sum(size ** 3 - size for size in tie_sizes) / 48.0
    if variance <= 0.0:
        return 1.0
    z = max(0.0, abs(w_plus - mean) - 0.5) / math.sqrt(variance)
    return math.erfc(z / math.sqrt(2.0))


def holm(values: list[float]) -> list[float]:
    arr = np.asarray(values, float); out = np.full(len(arr), np.nan)
    finite = np.flatnonzero(np.isfinite(arr)); order = finite[np.argsort(arr[finite])]; running = 0.0
    for rank, idx in enumerate(order):
        running = max(running, (len(order) - rank) * arr[idx]); out[idx] = min(1.0, running)
    return out.tolist()


def analyze(draws: list[dict], metrics: list[dict]):
    write_csv(PROCESSED / "metrics_confirmatory_v3.csv", metrics)
    scenario_rows = []
    for draw in draws:
        row = {key: value for key, value in draw.items() if key not in {"controller_code"}}
        scenario_rows.append(row)
    write_csv(RAW / "scenario_registry_v3.csv", scenario_rows)
    index = {(str(r["scenario_id"]), str(r["controller_id"]), int(r["seed"])): r for r in metrics}
    overall = []
    for c in CONTROLLERS:
        rows = [r for r in metrics if r["controller_id"] == c]
        overall.append({"controller_id": c, "n": len(rows),
                        "position_rmse_median": np.median([r["position_rmse"] for r in rows]),
                        "energy_Wh_per_m_median": np.median([r["energy_Wh_per_m"] for r in rows]),
                        "slip_energy_J_median": np.median([r["slip_energy_J"] for r in rows]),
                        "failure_rate": np.mean([r["numerical_failure"] for r in rows]),
                        "fallback_rate": np.mean([r["fallback_fraction"] for r in rows])})
    write_csv(ANALYSIS / "confirmatory_summary_overall_v3.csv", overall)
    by_scenario = []
    for s in SCENARIOS:
        for c in CONTROLLERS:
            rows = [r for r in metrics if r["scenario_id"] == s and r["controller_id"] == c]
            by_scenario.append({"scenario_id": s, "controller_id": c, "n": len(rows),
                "position_rmse_median": np.median([r["position_rmse"] for r in rows]),
                "position_rmse_p95": percentile([r["position_rmse"] for r in rows], 95),
                "energy_Wh_per_m_median": np.median([r["energy_Wh_per_m"] for r in rows]),
                "slip_energy_J_median": np.median([r["slip_energy_J"] for r in rows]),
                "min_vdc_median": np.median([r["min_vdc_V"] for r in rows]),
                "failure_rate": np.mean([r["numerical_failure"] for r in rows]),
                "fallback_rate": np.mean([r["fallback_fraction"] for r in rows])})
    write_csv(ANALYSIS / "confirmatory_summary_by_scenario_v3.csv", by_scenario)
    rng = np.random.default_rng(20260925); stats = []
    for s in SCENARIOS:
        seeds = seeds_for(s)
        for base, cand in (("B2", "P"), ("B2", "B3"), ("B2", "B4")):
            for metric in ("position_rmse", "energy_Wh_per_m", "slip_energy_J"):
                diff = np.array([float(index[(s, cand, seed)][metric]) - float(index[(s, base, seed)][metric]) for seed in seeds])
                boot = np.median(diff[rng.integers(0, len(diff), size=(10000, len(diff)))], axis=1)
                pval = np.nan if s == "S1" else wilcoxon_two_sided(diff)
                ref = abs(np.median([float(index[(s, base, seed)][metric]) for seed in seeds]))
                md = float(np.median(diff))
                threshold = md <= ({"position_rmse": 0.05, "energy_Wh_per_m": -0.05, "slip_energy_J": -0.10}[metric]) * ref
                stats.append({"scenario_id": s, "baseline": base, "candidate": cand, "metric": metric,
                    "n_pairs": len(diff), "median_difference": md,
                    "ci95_low": percentile(boot, 2.5), "ci95_high": percentile(boot, 97.5),
                    "wilcoxon_p": pval, "paired_sign_effect": (np.sum(diff > 0)-np.sum(diff < 0))/len(diff),
                    "threshold_pass": bool(threshold), "evidence_label": "SIMULATED"})
    for cand in ("P", "B3", "B4"):
        for metric in ("position_rmse", "energy_Wh_per_m", "slip_energy_J"):
            ids = [i for i, r in enumerate(stats) if r["candidate"] == cand and r["metric"] == metric]
            adjusted = holm([float(stats[i]["wilcoxon_p"]) for i in ids])
            for i, value in zip(ids, adjusted): stats[i]["holm_p"] = value
    write_csv(ANALYSIS / "paired_bootstrap_confirmatory_v3.csv", stats)
    varied_inputs = (
        "path_speed", "vdc_scale", "mass_scale", "inertia_scale", "t1", "t2",
        "aux_W", "relief", "mu0", "mu_l_final", "mu_r_final", "mu_l_mean",
        "mu_r_mean", "mu_l_amp", "mu_r_amp", "force_amp", "moment_amp", "phase",
    )
    for s in SCENARIOS[1:]:
        scenario_draws = {int(r["seed"]): r for r in draws if r["scenario_id"] == s}
        signatures = {
            tuple(round(float(row[key]), 12) for key in varied_inputs)
            for row in scenario_draws.values()
        }
        if len(signatures) <= 1:
            raise RuntimeError(f"Scenario input variation audit failed for {s}")
        for c in CONTROLLERS:
            rows = [r for r in metrics if r["scenario_id"] == s and r["controller_id"] == c]
            output_signatures = {
                tuple(round(float(r[key]), 12) for key in (
                    "position_rmse", "energy_Wh_per_m", "slip_energy_J", "min_vdc_V"
                ))
                for r in rows
            }
            if len(output_signatures) <= 1:
                raise RuntimeError(f"Seed variation audit failed for {s}/{c}")
    if any(int(r["numerical_failure"]) for r in metrics):
        raise RuntimeError("Numerical failure detected in V3")
    # S1 cross-runtime audit against the retained MATLAB V2 calculations.
    v2_path = PROCESSED / "metrics_confirmatory_v2.csv"
    if v2_path.exists():
        with v2_path.open(encoding="utf-8") as handle:
            v2 = list(csv.DictReader(handle))
        diffs = []
        for row in v2:
            if row["scenario_id"] == "S1":
                key = ("S1", row["controller_id"], int(float(row["seed"])))
                for metric in ("position_rmse", "energy_Wh_per_m", "slip_energy_J"):
                    a = float(index[key][metric]); b = float(row[metric]); diffs.append(abs(a-b)/max(abs(b),1e-12))
        max_rel = max(diffs)
        (ANALYSIS / "cross_runtime_s1_audit_v3.txt").write_text(f"max_relative_difference={max_rel:.8g}\n", encoding="ascii")
        if max_rel > 0.02:
            raise RuntimeError(f"Python/MATLAB S1 cross-runtime difference too large: {max_rel}")
    create_outputs(metrics, overall, by_scenario, stats)
    meta = {"evidence_label": "SIMULATED", "runtime": "PYTHON_V3_REPLICATION", "run_count": len(metrics),
            "plant_step_s": DT, "outer_period_s": DT*OUTER_STEPS, "prediction_horizon": 3,
            "optimizer_iterations": 8, "trace_columns": ["X","Y","psi","v","yaw_rate","omega_l","omega_r","p_battery","p_slip","tau_l","tau_r"]}
    (RAW / "metadata_v3.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")


def create_outputs(metrics, overall, by_scenario, stats):
    lookup = {r["controller_id"]: r for r in overall}
    (REPORTS / "v3_overall_table_rows.tex").write_text("\n".join(
        f"{c} & {lookup[c]['position_rmse_median']:.4f} & {lookup[c]['energy_Wh_per_m_median']:.4f} & {lookup[c]['slip_energy_J_median']:.4f} \\\\" for c in CONTROLLERS) + "\n", encoding="ascii")
    primary = {(r["scenario_id"], r["metric"]): r for r in stats if r["baseline"]=="B2" and r["candidate"]=="P"}
    (REPORTS / "v3_paired_table_rows.tex").write_text("\n".join(
        f"{s} & {primary[(s,'position_rmse')]['median_difference']:+.4f} & {primary[(s,'energy_Wh_per_m')]['median_difference']:+.4f} & {primary[(s,'slip_energy_J')]['median_difference']:+.4f} \\\\" for s in SCENARIOS) + "\n", encoding="ascii")
    macro = [
        f"\\renewcommand{{\\PPosMedian}}{{{lookup['P']['position_rmse_median']:.4f}}}",
        f"\\renewcommand{{\\BTwoPosMedian}}{{{lookup['B2']['position_rmse_median']:.4f}}}",
        f"\\renewcommand{{\\PEnergyMedian}}{{{lookup['P']['energy_Wh_per_m_median']:.4f}}}",
        f"\\renewcommand{{\\BTwoEnergyMedian}}{{{lookup['B2']['energy_Wh_per_m_median']:.4f}}}",
        f"\\renewcommand{{\\PSlipMedian}}{{{lookup['P']['slip_energy_J_median']:.4f}}}",
        f"\\renewcommand{{\\BTwoSlipMedian}}{{{lookup['B2']['slip_energy_J_median']:.4f}}}",
    ]
    (REPORTS / "v3_result_macros.tex").write_text("\n".join(macro)+"\n", encoding="ascii")
    FIGURES.mkdir(parents=True, exist_ok=True)
    colors = {"B0":"#222222","B1":"#E69F00","B2":"#56B4E9","B3":"#009E73","B4":"#D55E00","P":"#0072B2"}
    fig, axes = plt.subplots(1,3,figsize=(7.1,2.55))
    for ax, metric, label in zip(axes,("position_rmse","energy_Wh_per_m","slip_energy_J"),("Position RMSE (m)","Energy per distance (Wh/m)","Slip energy (J)")):
        groups = [np.array([float(r[metric]) for r in metrics if r["controller_id"]==c]) for c in CONTROLLERS]
        artists = ax.boxplot(groups, positions=range(6), widths=.62, patch_artist=True,
                             showfliers=False, whis=(5, 95),
                             medianprops={"color": "black", "linewidth": 1.1},
                             whiskerprops={"color": "black", "linewidth": .8},
                             capprops={"color": "black", "linewidth": .8})
        for patch, controller in zip(artists["boxes"], CONTROLLERS):
            patch.set_facecolor(colors[controller]); patch.set_edgecolor("black"); patch.set_linewidth(.7)
        ax.set_xticks(range(6),CONTROLLERS); ax.set_ylabel(label); ax.grid(axis="y",color="#dddddd",linewidth=.5); ax.set_axisbelow(True)
    fig.tight_layout(); fig.savefig(FIGURES/"fig_confirmatory_controller_comparison_v3.pdf"); fig.savefig(FIGURES/"fig_confirmatory_controller_comparison_v3.png",dpi=300); plt.close(fig)
    s6={r["controller_id"]:r for r in by_scenario if r["scenario_id"]=="S6"}
    fig,ax=plt.subplots(figsize=(3.8,2.8))
    label_offsets = {"B0": (4, 3), "B1": (4, -10), "B2": (8, -4),
                     "B3": (8, -15), "B4": (4, 0), "P": (4, 3)}
    for c in CONTROLLERS:
        ax.scatter(s6[c]["energy_Wh_per_m_median"],s6[c]["position_rmse_median"],c=colors[c],s=34,edgecolor="white"); ax.annotate(c,(s6[c]["energy_Wh_per_m_median"],s6[c]["position_rmse_median"]),xytext=label_offsets[c],textcoords="offset points")
    ax.set_xlabel("Energy per distance (Wh/m)"); ax.set_ylabel("Position RMSE (m)"); ax.set_title("SIMULATED joint-disturbance S6"); fig.tight_layout(); fig.savefig(FIGURES/"fig_confirmatory_pareto_S6_v3.pdf"); fig.savefig(FIGURES/"fig_confirmatory_pareto_S6_v3.png",dpi=300); plt.close(fig)
    heat=np.array([[100*primary[(s,m)]["median_difference"]/{"position_rmse":next(r["position_rmse_median"] for r in by_scenario if r["scenario_id"]==s and r["controller_id"]=="B2"),"energy_Wh_per_m":next(r["energy_Wh_per_m_median"] for r in by_scenario if r["scenario_id"]==s and r["controller_id"]=="B2"),"slip_energy_J":next(r["slip_energy_J_median"] for r in by_scenario if r["scenario_id"]==s and r["controller_id"]=="B2")}[m] for s in SCENARIOS] for m in ("position_rmse","energy_Wh_per_m","slip_energy_J")])
    fig,ax=plt.subplots(figsize=(6.1,2.1)); im=ax.imshow(heat,cmap="RdBu_r",vmin=-50,vmax=50,aspect="auto"); ax.set_xticks(range(7),SCENARIOS); ax.set_yticks(range(3),("Position RMSE","Energy/distance","Slip energy"))
    for i in range(3):
        for j in range(7): ax.text(j,i,f"{heat[i,j]:+.1f}%",ha="center",va="center",fontsize=7,color="white" if abs(heat[i,j])>30 else "black")
    fig.colorbar(im,ax=ax,label="P relative to B2 (%)",shrink=.85); fig.tight_layout(); fig.savefig(FIGURES/"fig_p_vs_b2_scenario_heatmap_v3.pdf"); fig.savefig(FIGURES/"fig_p_vs_b2_scenario_heatmap_v3.png",dpi=300); plt.close(fig)
    (FIGURES/"FIGURE_PROVENANCE.md").write_text("All figures are SIMULATED and generated from metrics_confirmatory_v3.csv by the Python V3 replication. No measured, HIL, or hardware data are used.\n",encoding="utf-8")


def analyze_long_mission(draws: list[dict], metrics: list[dict]):
    if len(metrics) != 378 or len({r["run_id"] for r in metrics}) != 378:
        raise RuntimeError("Long-mission run matrix integrity failure")
    if any(int(r["numerical_failure"]) for r in metrics):
        raise RuntimeError("Numerical failure detected in long-mission stress check")
    write_csv(PROCESSED / "metrics_long_mission_v3.csv", metrics)
    summary = []
    for scenario in SCENARIOS:
        for controller in CONTROLLERS:
            rows = [r for r in metrics if r["scenario_id"] == scenario and r["controller_id"] == controller]
            summary.append({
                "scenario_id": scenario, "controller_id": controller, "n": len(rows),
                "position_rmse_median": np.median([r["position_rmse"] for r in rows]),
                "energy_Wh_per_m_median": np.median([r["energy_Wh_per_m"] for r in rows]),
                "slip_energy_J_median": np.median([r["slip_energy_J"] for r in rows]),
                "min_vdc_median": np.median([r["min_vdc_V"] for r in rows]),
                "failure_rate": np.mean([r["numerical_failure"] for r in rows]),
                "fallback_rate": np.mean([r["fallback_fraction"] for r in rows]),
            })
    write_csv(ANALYSIS / "long_mission_summary_v3.csv", summary)
    index = {(str(r["scenario_id"]), str(r["controller_id"]), int(r["seed"])): r for r in metrics}
    effects = []
    for scenario in SCENARIOS:
        seeds = seeds_for(scenario) if scenario == "S1" else seeds_for(scenario)[:10]
        for metric in ("position_rmse", "energy_Wh_per_m", "slip_energy_J"):
            baseline = np.array([float(index[(scenario, "B2", seed)][metric]) for seed in seeds])
            candidate = np.array([float(index[(scenario, "P", seed)][metric]) for seed in seeds])
            median_difference = float(np.median(candidate - baseline))
            effects.append({
                "scenario_id": scenario, "metric": metric, "n_pairs": len(seeds),
                "median_difference": median_difference,
                "relative_to_b2_percent": 100.0 * median_difference / max(abs(float(np.median(baseline))), 1e-12),
                "evidence_label": "SIMULATED", "analysis_role": "DESCRIPTIVE_LONG_MISSION_STRESS_CHECK",
            })
    write_csv(ANALYSIS / "long_mission_p_vs_b2_v3.csv", effects)
    (RAW / "long_mission_metadata_v3.json").write_text(json.dumps({
        "evidence_label": "SIMULATED", "runtime": "PYTHON_V3_REPLICATION",
        "run_count": len(metrics), "task_time_s": 20.0,
        "role": "post-confirmatory descriptive stress check",
        "seed_policy": "S1 all three paths; first ten registered seeds for S2-S7",
    }, indent=2), encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(); parser.add_argument("--smoke",action="store_true"); parser.add_argument("--render-existing",action="store_true"); parser.add_argument("--long-mission",action="store_true"); args=parser.parse_args()
    if args.render_existing:
        create_outputs(
            read_csv_with_numbers(PROCESSED / "metrics_confirmatory_v3.csv"),
            read_csv_with_numbers(ANALYSIS / "confirmatory_summary_overall_v3.csv"),
            read_csv_with_numbers(ANALYSIS / "confirmatory_summary_by_scenario_v3.csv"),
            read_csv_with_numbers(ANALYSIS / "paired_bootstrap_confirmatory_v3.csv"),
        )
        print("V3 figures and report fragments regenerated from frozen CSV files", flush=True)
        return
    if args.long_mission:
        print("V3 20 s long-mission stress check starting", flush=True)
        run_set = build_long_mission_runs()
        draws, metrics = simulate(False, run_set=run_set, t_end_override=20.0, write_trace=False)
        analyze_long_mission(draws, metrics)
        print("Long-mission analysis complete: 378 unique SIMULATED runs", flush=True)
        return
    print(f"V3 Python simulation starting (smoke={args.smoke})", flush=True)
    draws,metrics=simulate(args.smoke)
    if args.smoke:
        print(json.dumps(metrics[:2],indent=2)); return
    if len(metrics)!=1518 or len({r["run_id"] for r in metrics})!=1518: raise RuntimeError("V3 run matrix integrity failure")
    analyze(draws,metrics)
    print("V3 analysis complete: 1518 unique SIMULATED runs")


if __name__ == "__main__":
    main()
