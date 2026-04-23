"""Plotting functions for simulation results.

Provides:
  - Legacy plots matching original main.py output (plot_q1b, plot_q1c, etc.)
  - New paper-quality plots: 3D trajectory, attitude errors, parameter estimates,
    control effort distributions, per-axis position errors.
"""
from __future__ import annotations
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
from pathlib import Path
from numpy.typing import NDArray

plt.rcParams.update({
    "text.usetex": False,
    "font.family": "serif",
    "mathtext.fontset": "cm",
    "font.size": 12,
    "axes.labelsize": 12,
    "legend.fontsize": 10,
})


def _save(fig: plt.Figure, path: Path) -> None:
    fig.tight_layout()
    out = Path(path)
    if out.suffix.lower() != ".pdf":
        out = out.with_suffix(".pdf")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, format="pdf", bbox_inches="tight")
    plt.close(fig)


# ── Legacy plots (matching original main.py) ────────────────────────────────

def plot_q1b(res: dict, out_dir: Path, fname: str = "q1b_mrac.pdf") -> None:
    t = res["t"]
    fig, axes = plt.subplots(4, 1, figsize=(10, 12), sharex=True)
    fig.suptitle(
        r"Problem 1(b): Quadrotor Flatness + MRAC ($\sigma=(x,y,z,\psi)^\top$)",
        fontsize=13,
    )
    axes[0].plot(t, res["p"][:, 2], color="steelblue", label=r"$z$ (plant)")
    axes[0].plot(t, res["p_d"][:, 2], color="tomato", ls="--", label=r"$z_d$")
    axes[0].set_ylabel(r"Altitude $z$ (m)")
    axes[0].legend(loc="best"); axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, res["e"], color="purple", label=r"$e_z = z-z_d$")
    axes[1].set_ylabel(r"Altitude Error (m)")
    axes[1].legend(loc="best"); axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, res["param_err"], color="darkorange", label=r"$\|\tilde\theta\|$")
    axes[2].set_ylabel("Parameter Error Norm")
    axes[2].legend(loc="best"); axes[2].grid(True, alpha=0.3)

    axes[3].plot(t, res["u"], color="seagreen", label=r"$T_{cmd}$")
    axes[3].set_ylabel(r"Thrust Command (N)")
    axes[3].set_xlabel("Time (s)")
    axes[3].legend(loc="best"); axes[3].grid(True, alpha=0.3)

    _save(fig, out_dir / fname)


def plot_q1c(results_dict: dict, out_dir: Path) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(r"Problem 1(c): Effect of Adaptation Gain $\Gamma_T$", fontsize=13)
    colors = plt.cm.tab10(np.linspace(0, 0.6, len(results_dict)))
    for (gamma, res), color in zip(results_dict.items(), colors):
        lbl = rf"$\Gamma_T = {gamma}$"
        axes[0].plot(res["t"], res["e"], color=color, label=lbl, alpha=0.85)
        axes[1].plot(res["t"], res["param_err"], color=color, label=lbl, alpha=0.85)
        axes[2].plot(res["t"], res["u"], color=color, label=lbl, alpha=0.85)
    axes[0].set_ylabel(r"Altitude Error $e_z$ (m)")
    axes[0].legend(loc="best", fontsize=9); axes[0].grid(True, alpha=0.3)
    axes[1].set_ylabel("Parameter Error Norm")
    axes[1].legend(loc="best", fontsize=9); axes[1].grid(True, alpha=0.3)
    axes[2].set_ylabel(r"Thrust Command $T_{cmd}$ (N)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="upper right", fontsize=9); axes[2].grid(True, alpha=0.3)
    _save(fig, out_dir / "q1c_gain_comparison.pdf")


def plot_q2_single(res: dict, title: str, fname: str, out_dir: Path) -> None:
    t = res["t"]
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    fig.suptitle(title, fontsize=13)
    axes[0].plot(t, res["e"], color="purple", label=r"$e_z = z-z_d$")
    axes[0].set_ylabel(r"Altitude Error (m)")
    axes[0].legend(loc="best"); axes[0].grid(True, alpha=0.3)
    axes[1].plot(t, res["param_err"], color="darkorange", label="Parameter Error Norm")
    axes[1].set_ylabel("Parameter Error Norm")
    axes[1].legend(loc="best"); axes[1].grid(True, alpha=0.3)
    axes[2].plot(t, res["u"], color="seagreen", label=r"$T_{cmd}$")
    axes[2].set_ylabel(r"Thrust Command (N)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="best"); axes[2].grid(True, alpha=0.3)
    _save(fig, out_dir / fname)


def plot_q2_comparison(
    results_dict: dict, title: str, fname: str, out_dir: Path
) -> None:
    styles = {
        "Drift (no robust)": ("purple", "-"),
        "Dead-zone": ("steelblue", "--"),
        r"$\sigma$-mod": ("tomato", "-."),
    }
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(title, fontsize=13)
    for (label, res), (color, ls) in zip(results_dict.items(), styles.values()):
        axes[0].plot(res["t"], res["e"], color=color, ls=ls, label=label, alpha=0.9)
        axes[1].plot(res["t"], res["param_err"], color=color, ls=ls, label=label, alpha=0.9)
        axes[2].plot(res["t"], res["u"], color=color, ls=ls, label=label, alpha=0.9)
    axes[0].set_ylabel(r"Altitude Error (m)")
    axes[0].legend(loc="best", fontsize=9); axes[0].grid(True, alpha=0.3)
    axes[1].set_ylabel("Parameter Error Norm")
    axes[1].legend(loc="best", fontsize=9); axes[1].grid(True, alpha=0.3)
    axes[2].set_ylabel(r"Thrust Command (N)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="best", fontsize=9); axes[2].grid(True, alpha=0.3)
    _save(fig, out_dir / fname)


def plot_q2d(
    results_dict: dict, title: str, param_name: str, fname: str, out_dir: Path
) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(title, fontsize=13)
    colors = plt.cm.viridis(np.linspace(0, 0.9, len(results_dict)))
    linestyles = ["-", "--", "-.", ":", "-", "--"]
    for i, ((val, res), color) in enumerate(zip(results_dict.items(), colors)):
        lbl = "$\\" + param_name + f" = {val}$"
        ls = linestyles[i % len(linestyles)]
        axes[0].plot(res["t"], res["e"], color=color, ls=ls, label=lbl, alpha=0.85)
        axes[1].plot(res["t"], res["param_err"], color=color, ls=ls, label=lbl, alpha=0.85)
        axes[2].plot(res["t"], res["u"], color=color, ls=ls, label=lbl, alpha=0.85)
    axes[0].set_ylabel(r"Altitude Error (m)")
    axes[0].legend(loc="best", fontsize=9); axes[0].grid(True, alpha=0.3)
    axes[1].set_ylabel("Parameter Error Norm")
    axes[1].legend(loc="best", fontsize=9); axes[1].grid(True, alpha=0.3)
    axes[2].set_ylabel(r"Thrust Command (N)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="best", fontsize=9); axes[2].grid(True, alpha=0.3)
    _save(fig, out_dir / fname)


# ── New paper-quality plots ──────────────────────────────────────────────────

def plot_trajectory_3d(
    res: dict, title: str, fname: str, out_dir: Path
) -> None:
    """3D trajectory: actual p vs desired p_d."""
    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection="3d")
    p = res["p"]
    pd = res["p_d"]
    ax.plot(p[:, 0], p[:, 1], p[:, 2], color="steelblue",
            label=r"Actual $p$", linewidth=1.5)
    ax.plot(pd[:, 0], pd[:, 1], pd[:, 2], color="tomato", ls="--",
            label=r"Desired $p_d$", linewidth=1.5)
    ax.set_xlabel("$x$ (m)"); ax.set_ylabel("$y$ (m)"); ax.set_zlabel("$z$ (m)")
    ax.set_title(title, fontsize=13)
    ax.legend(loc="best", fontsize=9)
    _save(fig, out_dir / fname)


def plot_attitude_errors(
    res: dict, title: str, fname: str, out_dir: Path
) -> None:
    """Attitude error norms ‖e_R‖ and ‖e_Ω‖ over time."""
    t = res["t"]
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.suptitle(title, fontsize=13)
    axes[0].plot(t, res["e_R_norm"], color="darkorange", label=r"$\|e_R\|$")
    axes[0].set_ylabel(r"Attitude Error $\|e_R\|$")
    axes[0].legend(loc="best"); axes[0].grid(True, alpha=0.3)
    axes[1].plot(t, res["e_Omega_norm"], color="teal", label=r"$\|e_\Omega\|$ (rad/s)")
    axes[1].set_ylabel(r"Rate Error $\|e_\Omega\|$ (rad/s)")
    axes[1].set_xlabel("Time (s)")
    axes[1].legend(loc="best"); axes[1].grid(True, alpha=0.3)
    _save(fig, out_dir / fname)


def plot_parameter_estimates(
    res: dict,
    true_mass: float,
    true_inertia: NDArray,
    title: str,
    fname: str,
    out_dir: Path,
) -> None:
    """Parameter estimate trajectories vs true values."""
    t = res["t"]
    m_hat = 1.0 / res["theta_T_hist"]
    J_hat = 1.0 / res["theta_R_hist"]   # (n, 3)

    fig, axes = plt.subplots(4, 1, figsize=(10, 12), sharex=True)
    fig.suptitle(title, fontsize=13)

    axes[0].plot(t, m_hat, color="steelblue", label=r"$\hat{m}$")
    axes[0].axhline(true_mass, color="tomato", ls="--", label=r"$m_{\rm true}$")
    axes[0].set_ylabel("Mass estimate (kg)")
    axes[0].legend(loc="best"); axes[0].grid(True, alpha=0.3)

    labels = [r"$\hat{J}_{xx}$", r"$\hat{J}_{yy}$", r"$\hat{J}_{zz}$"]
    colors = ["darkorange", "seagreen", "purple"]
    for i in range(3):
        axes[i + 1].plot(t, J_hat[:, i], color=colors[i], label=labels[i])
        axes[i + 1].axhline(true_inertia[i], color="black", ls="--",
                            alpha=0.5, label="true")
        axes[i + 1].set_ylabel("Inertia estimate (kg·m²)")
        axes[i + 1].legend(loc="best", fontsize=9)
        axes[i + 1].grid(True, alpha=0.3)

    axes[-1].set_xlabel("Time (s)")
    _save(fig, out_dir / fname)


def plot_control_effort(
    res: dict, title: str, fname: str, out_dir: Path
) -> None:
    """Histograms of thrust and torque magnitude."""
    T_cmd = res["u"]
    tau_norm = np.linalg.norm(res["tau"], axis=1)
    fig, axes = plt.subplots(1, 2, figsize=(10, 5))
    fig.suptitle(title, fontsize=13)
    axes[0].hist(T_cmd, bins=40, color="steelblue", edgecolor="white", alpha=0.8)
    axes[0].set_xlabel(r"$T_{cmd}$ (N)")
    axes[0].set_ylabel("Count")
    axes[0].set_title("Thrust Distribution")
    axes[0].grid(True, alpha=0.3)
    axes[1].hist(tau_norm, bins=40, color="darkorange", edgecolor="white", alpha=0.8)
    axes[1].set_xlabel(r"$\|\tau_{cmd}\|$ (N·m)")
    axes[1].set_ylabel("Count")
    axes[1].set_title("Torque Magnitude Distribution")
    axes[1].grid(True, alpha=0.3)
    _save(fig, out_dir / fname)


def plot_position_errors_3axis(
    res: dict, title: str, fname: str, out_dir: Path
) -> None:
    """Per-axis position errors e_x, e_y, e_z."""
    t = res["t"]
    e_p = res["e_p"]
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    fig.suptitle(title, fontsize=13)
    labels = [r"$e_x$ (m)", r"$e_y$ (m)", r"$e_z$ (m)"]
    colors = ["steelblue", "seagreen", "tomato"]
    for i in range(3):
        axes[i].plot(t, e_p[:, i], color=colors[i], label=labels[i])
        axes[i].axhline(0, color="black", linewidth=0.5)
        axes[i].set_ylabel(labels[i])
        axes[i].legend(loc="best"); axes[i].grid(True, alpha=0.3)
    axes[-1].set_xlabel("Time (s)")
    _save(fig, out_dir / fname)
