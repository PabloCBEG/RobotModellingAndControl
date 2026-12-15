"""Command-line interface: ``rmc <command> ...`` (run ``rmc -h`` for help)."""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from pathlib import Path

import numpy as np

from .dynamics import ArmDynamics
from .kinematics import ArmKinematics
from .parameters import default_parameters


def _floats(text: str) -> list[float]:
    try:
        values = [float(v) for v in text.replace(",", " ").split()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"expected numbers, got {text!r}") from exc
    if len(values) != 3:
        raise argparse.ArgumentTypeError("expected exactly three values")
    return values


def _fmt(a: np.ndarray) -> list[float]:
    return [float(f"{v:.10g}") for v in np.atleast_1d(a)]


def cmd_fk(args: argparse.Namespace) -> dict:
    kin = ArmKinematics(default_parameters().dimensions)
    pose = kin.forward(args.q)
    return {
        "q": args.q,
        "position_m": _fmt(pose.position),
        "euler_zxz_rad": _fmt(pose.euler_zxz),
        "gimbal_lock": pose.gimbal_lock,
        "jacobian_det": kin.jacobian_determinant(args.q),
        "singularities": kin.singularity(args.q),
    }


def cmd_ik(args: argparse.Namespace) -> dict:
    kin = ArmKinematics(default_parameters().dimensions)
    sols = kin.inverse(args.p)
    return {
        "p": args.p,
        "n_solutions": int(sols.shape[0]),
        "solutions": [_fmt(s) for s in sols],
        "fk_check_max_error_m": float(
            np.max(np.abs(kin.position(sols) - args.p)) if len(sols) else 0.0
        ),
    }


def cmd_dynamics(args: argparse.Namespace) -> dict:
    dyn = ArmDynamics(default_parameters())
    q, qd = np.asarray(args.q), np.asarray(args.qd)
    return {
        "q": args.q,
        "qd": args.qd,
        "mass_matrix_actuated": [_fmt(r) for r in dyn.actuated_mass_matrix(q)],
        "coriolis_torque": _fmt(dyn.coriolis_torque(q, qd)),
        "friction_torque": _fmt(dyn.friction_torque(qd)),
        "gravity_torque": _fmt(dyn.gravity_torque(q)),
    }


def cmd_report(args: argparse.Namespace) -> dict:
    """Run the coursework studies and write figures + a JSON summary."""
    from . import plotting
    from .studies import circle_study, control_study

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    params = default_parameters()
    kin = ArmKinematics(params.dimensions)

    fig = plotting.plot_arm(kin, [0.0, 0.0, 0.0])
    fig.axes[0].set_title("HOME configuration")
    fig.savefig(out / "arm_home.png", dpi=120)

    circle = circle_study(kin, n_points=args.circle_points)
    plotting.plot_circle_study(circle).savefig(out / "circle_A5.png", dpi=120)

    study = control_study(params, durations=tuple(args.durations), wn=args.wn)
    for name, f in plotting.plot_control_study(study):
        f.savefig(out / f"{name}.png", dpi=120)

    summary = {
        "circle": {
            "n_points": int(circle.points.shape[0]),
            "roundtrip_error_m": circle.roundtrip_error,
            "min_abs_jacobian_det": circle.min_abs_det,
        },
        "control": {
            "q_goal": _fmt(study.q_goal),
            "wn_rad_s": args.wn,
            "runs": [
                {k: (_fmt(v) if isinstance(v, np.ndarray) else v) for k, v in row.items()}
                for row in study.table()
            ],
        },
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    return {"output_dir": str(out), **summary}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="rmc", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("fk", help="forward kinematics, Euler ZXZ angles and singularity check")
    p.add_argument("q", type=_floats, help="'q1 q2 q3' (rad, rad, m)")
    p.set_defaults(func=cmd_fk)

    p = sub.add_parser("ik", help="all inverse-kinematics solutions for a position")
    p.add_argument("p", type=_floats, help="'x y z' in metres (base frame)")
    p.set_defaults(func=cmd_ik)

    p = sub.add_parser("dynamics", help="evaluate M, C q̇, friction and gravity terms")
    p.add_argument("q", type=_floats)
    p.add_argument("qd", type=_floats)
    p.set_defaults(func=cmd_dynamics)

    p = sub.add_parser("report", help="run circle (A5) and control (D4) studies, save figures")
    p.add_argument("--out", default="results", help="output directory")
    p.add_argument("--wn", type=float, default=10.0, help="closed-loop bandwidth [rad/s]")
    p.add_argument("--durations", type=float, nargs="+", default=[0.5, 1.0, 2.0, 4.0])
    p.add_argument("--circle-points", type=int, default=72)
    p.set_defaults(func=cmd_report)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        result = args.func(args)
    except ValueError as exc:  # includes WorkspaceError
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
