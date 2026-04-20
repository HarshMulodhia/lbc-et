from src.scenarios import ALL_SCENARIOS
from scripts.run_all_scenarios import build_benchmark_runs


def test_build_benchmark_runs_full_grid():
    runs = build_benchmark_runs(deadzone_epsilon=0.03, sigma_value=0.01)
    assert len(runs) == len(ALL_SCENARIOS) * 3

    methods = {robust for _, robust, _ in runs}
    assert methods == {"none", "deadzone", "sigma"}

    for sid in ALL_SCENARIOS:
        sid_runs = [(robust, param) for rsid, robust, param in runs if rsid == sid]
        assert ("none", 0.0) in sid_runs
        assert ("deadzone", 0.03) in sid_runs
        assert ("sigma", 0.01) in sid_runs
