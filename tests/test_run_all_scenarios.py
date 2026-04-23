from src.scenarios import ALL_SCENARIOS, ScenarioID
from scripts.run_all_scenarios import build_benchmark_runs
from src.sim.run_scenario import resolve_robust_param


def test_build_benchmark_runs_full_grid():
    runs = build_benchmark_runs()
    assert len(runs) == len(ALL_SCENARIOS) * 3

    methods = {robust for _, robust in runs}
    assert methods == {"none", "deadzone", "sigma"}

    for sid in ALL_SCENARIOS:
        sid_runs = [robust for rsid, robust in runs if rsid == sid]
        assert "none" in sid_runs
        assert "deadzone" in sid_runs
        assert "sigma" in sid_runs


def test_resolve_robust_param_from_config():
    robust_cfg = {
        "3": {"epsilon": 0.05, "alpha": 0.02},
    }
    assert resolve_robust_param(ScenarioID.FIGURE8, "none", robust_cfg) == 0.0
    assert resolve_robust_param(ScenarioID.FIGURE8, "deadzone", robust_cfg) == 0.05
    assert resolve_robust_param(ScenarioID.FIGURE8, "sigma", robust_cfg) == 0.02
