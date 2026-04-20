"""Tests for scenario registry and short closed-loop sanity runs."""
import numpy as np
import pytest
from src.scenarios import ScenarioID, get_scenario, ALL_SCENARIOS
from src.types import VehicleConfig, ControllerConfig, SimConfig
from src.experiments import run_experiment


def test_all_scenarios_instantiate():
    for sid in ALL_SCENARIOS:
        s = get_scenario(sid)
        assert s.duration > 0
        assert s.ref_fn is not None


def test_hover_sanity_2s():
    """2-second hover: no NaN in position or errors."""
    scenario = get_scenario(ScenarioID.NOMINAL_HOVER)
    vehicle = VehicleConfig()
    ctrl = ControllerConfig()
    sim = SimConfig(dt=0.02, duration=2.0)
    res = run_experiment(scenario, vehicle, ctrl, sim)
    assert not np.any(np.isnan(res["e_p"])), "NaN in e_p"
    assert not np.any(np.isinf(res["p"])),  "Inf in p"


def test_baseline_sinusoid_5s():
    """5-second baseline sinusoid: no NaN."""
    scenario = get_scenario(ScenarioID.BASELINE_SINUSOID)
    vehicle = VehicleConfig()
    ctrl = ControllerConfig()
    sim = SimConfig(dt=0.02, duration=5.0)
    res = run_experiment(scenario, vehicle, ctrl, sim)
    assert not np.any(np.isnan(res["e_p"]))


def test_mass_step_scenario_payload_event():
    s = get_scenario(ScenarioID.MASS_STEP_HOVER)
    assert len(s.payload_events) == 1
    assert s.payload_events[0].delta_mass > 0


def test_mass_step_trajectory_two_events():
    s = get_scenario(ScenarioID.MASS_STEP_TRAJECTORY)
    assert len(s.payload_events) == 2


def test_figure8_sanity_5s():
    """5-second figure-8: no NaN."""
    scenario = get_scenario(ScenarioID.FIGURE8)
    vehicle = VehicleConfig()
    ctrl = ControllerConfig()
    sim = SimConfig(dt=0.02, duration=5.0)
    res = run_experiment(scenario, vehicle, ctrl, sim)
    assert not np.any(np.isnan(res["e_p"]))


@pytest.mark.parametrize("robust,param", [
    ("none", 0.0),
    ("deadzone", 0.03),
    ("sigma", 0.01),
])
def test_robust_modes_no_nan(robust, param):
    """Wind disturbance scenario with each robust method: no NaN."""
    scenario = get_scenario(ScenarioID.WIND_DISTURBANCE)
    vehicle = VehicleConfig()
    ctrl = ControllerConfig()
    sim = SimConfig(dt=0.02, duration=3.0)
    res = run_experiment(scenario, vehicle, ctrl, sim, robust=robust,
                         robust_param=param)
    assert not np.any(np.isnan(res["e_p"]))
