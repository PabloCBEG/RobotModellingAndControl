import json

import numpy as np
import pytest

from rmc.cli import main
from rmc.simulation import SimulationError, simulate_open_loop
from rmc.studies import circle_study, control_study


def test_open_loop_initial_acceleration_is_free_fall(dyn):
    q0 = np.array([0.2, -0.4, 0.1])
    res = simulate_open_loop(dyn, lambda t, q, qd: np.zeros(3), q0, np.zeros(3), 0.1,
                             n_samples=11)
    expected = np.linalg.solve(dyn.actuated_mass_matrix(q0), -dyn.gravity_torque(q0))
    np.testing.assert_allclose(res.qdd[0], expected, rtol=1e-10)
    with pytest.raises(ValueError):
        simulate_open_loop(dyn, lambda t, q, qd: np.zeros(3), q0, np.zeros(3), 0.0)


def test_non_finite_torque_rejected(dyn):
    with pytest.raises(SimulationError, match="tau must be finite"):
        simulate_open_loop(dyn, lambda t, q, qd: np.full(3, np.inf), [0, 0, 0], [0, 0, 0], 0.1)


def test_unstable_feedback_reported(dyn):
    with pytest.raises(SimulationError):
        simulate_open_loop(dyn, lambda t, q, qd: 1e9 * qd + 1e9 * q, [0.01, 0, 0], [0, 0, 0], 5.0)


def test_circle_study_task_a5(kin):
    s = circle_study(kin, n_points=72)
    assert s.points.shape == (72, 3) and s.q.shape == (72, 3)
    assert s.roundtrip_error < 1e-12
    assert s.min_abs_det > 0.5  # path keeps clear of singularities
    np.testing.assert_allclose(s.points[:, 2], 2.0)


@pytest.mark.slow
def test_control_study_task_d4(params):
    study = control_study(params, durations=(1.0,), n_samples=201)
    rows = {r["controller"]: r for r in study.table()}
    assert set(rows) == {"PD", "PD + gravity compensation", "PID", "Computed torque"}
    assert np.abs(rows["Computed torque"]["max_abs_error"]).max() < 1e-7
    assert np.abs(rows["PD"]["final_error"]).max() > 1e-2
    assert np.abs(rows["PID"]["final_error"]).max() < 1e-3


def run_cli(capsys, *argv):
    code = main(list(argv))
    return code, capsys.readouterr()


def test_cli_fk_ik_dynamics(capsys):
    code, out = run_cli(capsys, "fk", "0 0 0")
    assert code == 0 and json.loads(out.out)["position_m"] == [-1.0, -1.0, 2.0]
    code, out = run_cli(capsys, "ik", "-1.15 -1.15 2.15")
    data = json.loads(out.out)
    assert code == 0 and data["n_solutions"] == 4 and data["fk_check_max_error_m"] < 1e-12
    code, out = run_cli(capsys, "dynamics", "0 0 0", "0 0 0")
    assert code == 0 and len(json.loads(out.out)["mass_matrix_actuated"]) == 3


def test_cli_rejects_bad_input(capsys):
    with pytest.raises(SystemExit):
        main(["fk", "1 2"])


def test_cli_report(tmp_path, capsys):
    pytest.importorskip("matplotlib")
    code, out = run_cli(capsys, "report", "--out", str(tmp_path), "--durations", "1.0")
    assert code == 0
    assert (tmp_path / "summary.json").exists()
    assert (tmp_path / "circle_A5.png").exists() and (tmp_path / "control_T1s.png").exists()
