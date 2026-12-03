import math

import numpy as np
import pytest

from python_vehicle_simulator.lib.gnc import attitudeEuler, ssa
from python_vehicle_simulator.vehicles import remus100, torpedo


@pytest.mark.parametrize("vehicle_class", [remus100, torpedo])
@pytest.mark.parametrize(
    ("yaw_deg", "heading_deg", "turn_deg"),
    [
        (-179.0, 180.0, -1.0),
        (179.0, -179.0, 2.0),
        (1080.0, 0.0, 0.0),
        (-1080.0, 0.0, 0.0),
        (1080.0 + 179.0, -179.0, 2.0),
        (-1080.0 - 179.0, 180.0, -1.0),
    ],
)
def test_yaw_reference_takes_shortest_turn(vehicle_class, yaw_deg, heading_deg, turn_deg):
    vehicle = vehicle_class("depthHeadingAutopilot", r_psi=heading_deg)
    eta = np.zeros(6)
    nu = np.zeros(6)
    eta[5] = math.radians(yaw_deg)
    sampleTime = 0.02

    u_control = vehicle.depthHeadingAutopilot(eta, nu, sampleTime)

    assert u_control[0] == pytest.approx(0.0)
    assert vehicle.psi_d == pytest.approx(eta[5])
    assert vehicle.a_d == pytest.approx(sampleTime * vehicle.wn_d**3 * math.radians(turn_deg))


@pytest.mark.parametrize("vehicle_class", [remus100, torpedo])
@pytest.mark.parametrize(("yaw_deg", "heading_deg"), [(-179.0, 180.0), (1080.0, 0.0)])
def test_heading_startup_does_not_turn_away_from_setpoint(vehicle_class, yaw_deg, heading_deg):
    vehicle = vehicle_class("depthHeadingAutopilot", r_psi=heading_deg, r_rpm=1000)
    eta = np.zeros(6)
    eta[5] = math.radians(yaw_deg)
    nu = np.array([1.5, 0.0, 0.0, 0.0, 0.0, 0.0])
    u_actual = np.zeros(vehicle.dimU)
    sampleTime = 0.02

    for _ in range(1500):
        u_control = vehicle.depthHeadingAutopilot(eta, nu, sampleTime)
        nu, u_actual = vehicle.dynamics(eta, nu, u_actual, u_control, sampleTime)
        attitudeEuler(eta, nu, sampleTime)

        assert abs(eta[5] - math.radians(yaw_deg)) < math.radians(2.0)

    assert abs(ssa(eta[5] - math.radians(heading_deg))) < math.radians(0.75)


@pytest.mark.parametrize("vehicle_class", [remus100, torpedo])
def test_heading_controller_is_invariant_to_full_turn_offset(vehicle_class):
    vehicle = vehicle_class("depthHeadingAutopilot", r_psi=179.0)
    offset_vehicle = vehicle_class("depthHeadingAutopilot", r_psi=179.0)
    eta = np.zeros(6)
    eta[5] = math.radians(178.0)
    nu = np.zeros(6)
    sampleTime = 0.02

    for _ in range(100):
        vehicle.depthHeadingAutopilot(eta, nu, sampleTime)
        offset_vehicle.depthHeadingAutopilot(eta, nu, sampleTime)

    # Change the LOS heading across the branch cut and express the same
    # physical yaw with three additional turns in one controller's input.
    offset_eta = eta.copy()
    offset_eta[5] += 3 * math.tau
    vehicle.ref_psi = offset_vehicle.ref_psi = -179.0
    for _ in range(100):
        u_control = vehicle.depthHeadingAutopilot(eta, nu, sampleTime)
        offset_control = offset_vehicle.depthHeadingAutopilot(offset_eta, nu, sampleTime)

        assert offset_control == pytest.approx(u_control)
        assert offset_vehicle.a_d == pytest.approx(vehicle.a_d)
        assert offset_vehicle.psi_d - vehicle.psi_d == pytest.approx(3 * math.tau)
