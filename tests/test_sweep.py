import pandas as pd
import pytest

from fastsim import replay, run_sweep


def test_loss_rate_and_delay_p95_specs():
    assert run_sweep.loss_rate("none") == 0.0
    assert run_sweep.loss_rate("bernoulli:0.2") == 0.2
    assert run_sweep.loss_rate("ge:0.006,0.3") == pytest.approx(0.006 / 0.306)
    assert run_sweep.delay_p95("lognormal:0.1,0.3") == 0.3


def test_rate_ci_brackets_the_rate():
    p, lo, hi = run_sweep._rate_ci([True] * 3 + [False] * 7)
    assert p == 0.3 and lo < 0.3 < hi
    assert run_sweep._rate_ci([False] * 10)[1] == 0.0


def test_grids_expand_with_params_and_unique_rows():
    rows = run_sweep.expand(run_sweep.GRIDS["tau_max"])
    assert len(rows) == 4 * 7 * 10
    assert {r["params"]["network.tau_max"] for r in rows} == {0.25, 0.5, 0.75, 1.0}
    assert [r["row"] for r in rows] == list(range(len(rows)))


def test_sweep_row_replays_with_its_param_override(tmp_path, monkeypatch, capsys):
    grid = {"scenario": ["corridor_2"], "variant": ["full"], "params": [{"network.tau_max": 0.3}],
            "delay": ["const:0.05"], "loss": ["none"], "seed": [1]}
    monkeypatch.setitem(run_sweep.GRIDS, "tiny", grid)
    run_sweep.main(["--name", "tiny", "--out", str(tmp_path), "--workers", "1"])
    out = tmp_path / "tiny"
    df = pd.read_parquet(out / "results.parquet")
    assert df["p_network.tau_max"].tolist() == [0.3]
    assert (out / "params.yaml").exists()
    capsys.readouterr()
    replay.main([str(out), "--row", "0"])
    assert "DIFF" not in capsys.readouterr().out
