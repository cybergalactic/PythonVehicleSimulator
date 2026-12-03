#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
The pytest for 'test_crossflow_drag.py' can be run in the terminal using:
1) cd <path of the Python Vehicle Simulator installation>
2) pytest -k crossflow -v
"""

import importlib
import math

import numpy as np

from python_vehicle_simulator.lib.gnc import crossFlowDrag, Hoerner
from python_vehicle_simulator.vehicles import otter

RHO = 1026  # water density used internally by crossFlowDrag


def test_pure_sway_force_matches_analytic_integral():
    """In pure sway (v != 0, r = 0) the cross-flow term |v + x*r|(v + x*r)
    reduces to the constant |v|v, so the strip integral has the closed form
    Y = -1/2 * rho * T * Cd_2D * |v|v * L. A quadrature spanning exactly
    [-L/2, L/2] reproduces this to machine precision."""
    L, B, T = 1.6, 0.19, 0.19
    v = 0.8
    nu_r = np.array([0, v, 0, 0, 0, 0], float)

    Y_true = -0.5 * RHO * T * Hoerner(B, T) * abs(v) * v * L
    tau = crossFlowDrag(L, B, T, nu_r)

    assert math.isclose(tau[1], Y_true, rel_tol=1e-9)


def test_pure_yaw_moment_matches_analytic_integral():
    """In pure yaw (v = 0, r != 0) the sway integrand |x*r|(x*r) is odd in x,
    so the net sway force vanishes by symmetry, while the moment integrand
    x * |x*r|(x*r) = |r|r * |x|^3 gives the closed form
    N = -1/2 * rho * T * Cd_2D * |r|r * integral(|x|^3) = -... * L^4/32.
    The 1% tolerance covers the midpoint-rule discretization error
    (about 0.5% at n = 20, dominated by the |x|^3 kink at x = 0)."""
    L, B, T = 1.6, 0.19, 0.19
    r = 0.5
    nu_r = np.array([0, 0, 0, 0, 0, r], float)

    N_true = -0.5 * RHO * T * Hoerner(B, T) * abs(r) * r * L**4 / 32
    tau = crossFlowDrag(L, B, T, nu_r)

    assert abs(tau[1]) < 1e-9
    assert math.isclose(tau[5], N_true, rel_tol=0.01)


def test_pure_pitch_moment_uses_beam_as_strip_width():
    L, B, T = 2.0, 0.25, 0.195
    q = 0.5
    nu_r = np.array([0, 0, 0, 0, q, 0], float)

    tau = crossFlowDrag(L, B, T, nu_r, include_vertical=True)
    M_true = -0.5 * RHO * B * Hoerner(B, T) * abs(q) * q * L**4 / 32

    assert abs(tau[2]) < 1e-9
    assert math.isclose(tau[4], M_true, rel_tol=0.01)


def test_otter_crossflow_sums_both_pontoons_at_craft_origin(monkeypatch):
    vehicle = otter()
    eta = np.zeros(6)
    nu = np.array([0, 0.8, 0.3, 0.25, 0, 0], float)
    u = np.zeros(vehicle.dimU)
    dt = 0.02

    nu_with_drag, _ = vehicle.dynamics(eta, nu.copy(), u.copy(), u, dt)
    otter_module = importlib.import_module("python_vehicle_simulator.vehicles.otter")
    monkeypatch.setattr(otter_module, "crossFlowDrag", lambda *args, **kwargs: np.zeros(6))
    nu_without_drag, _ = vehicle.dynamics(eta, nu.copy(), u.copy(), u, dt)
    tau = vehicle.M @ (nu_with_drag - nu_without_drag) / dt

    scale = 0.5 * vehicle.rho * Hoerner(vehicle.B_pont, vehicle.T) * vehicle.L
    y_pont = np.array([-0.395, 0.395])
    w_pont = nu[2] + y_pont * nu[3]
    Y = -2 * scale * vehicle.T * nu[1] * abs(nu[1])
    Z_pont = -scale * vehicle.B_pont * w_pont * np.abs(w_pont)

    np.testing.assert_allclose(tau, [0, Y, Z_pont.sum(), y_pont @ Z_pont, 0, 0], atol=1e-10)
