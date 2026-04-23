import numpy as np
import matplotlib.pyplot as plt
import scipy.linalg
from pathlib import Path

plt.rcParams.update({
    "text.usetex": False,
    "font.family": "serif",
    "mathtext.fontset": "cm",
    "font.size": 12,
    "axes.labelsize": 12,
    "legend.fontsize": 10,
})


def _skew(v):
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ])


def _vee(S):
    return np.array([S[2, 1], S[0, 2], S[1, 0]])


def _unit(v, eps=1e-9):
    n = np.linalg.norm(v)
    if n < eps:
        return np.array([0.0, 0.0, 1.0]), eps
    return v / n, n


def _orthonormalize(R):
    U, _, Vt = np.linalg.svd(R)
    Rn = U @ Vt
    if np.linalg.det(Rn) < 0:
        U[:, -1] *= -1.0
        Rn = U @ Vt
    return Rn


def _flat_reference(t):
    w1, w2, w3, wy = 0.35, 0.23, 0.29, 0.17

    p_d = np.array([
        1.0 * np.sin(w1 * t),
        0.8 * np.sin(w2 * t + 0.4),
        1.2 + 0.35 * np.sin(w3 * t),
    ])

    v_d = np.array([
        1.0 * w1 * np.cos(w1 * t),
        0.8 * w2 * np.cos(w2 * t + 0.4),
        0.35 * w3 * np.cos(w3 * t),
    ])

    a_d = np.array([
        -1.0 * (w1 ** 2) * np.sin(w1 * t),
        -0.8 * (w2 ** 2) * np.sin(w2 * t + 0.4),
        -0.35 * (w3 ** 2) * np.sin(w3 * t),
    ])

    j_d = np.array([
        -1.0 * (w1 ** 3) * np.cos(w1 * t),
        -0.8 * (w2 ** 3) * np.cos(w2 * t + 0.4),
        -0.35 * (w3 ** 3) * np.cos(w3 * t),
    ])

    s_d = np.array([
        1.0 * (w1 ** 4) * np.sin(w1 * t),
        0.8 * (w2 ** 4) * np.sin(w2 * t + 0.4),
        0.35 * (w3 ** 4) * np.sin(w3 * t),
    ])

    psi_d = 0.35 * np.sin(wy * t)
    dpsi_d = 0.35 * wy * np.cos(wy * t)
    ddpsi_d = -0.35 * (wy ** 2) * np.sin(wy * t)

    return dict(
        p_d=p_d,
        v_d=v_d,
        a_d=a_d,
        j_d=j_d,
        s_d=s_d,
        psi_d=psi_d,
        dpsi_d=dpsi_d,
        ddpsi_d=ddpsi_d,
    )


def _flatness_map(ref, mass):
    ez = np.array([0.0, 0.0, 1.0])
    g = 9.81

    t_d = ref["a_d"] + g * ez
    z_B_d, t_norm = _unit(t_d)
    T_ff = mass * t_norm

    h_d = np.array([np.cos(ref["psi_d"]), np.sin(ref["psi_d"]), 0.0])
    y_seed = np.cross(z_B_d, h_d)
    y_B_d, y_norm = _unit(y_seed)
    if y_norm < 1e-8:
        y_B_d = np.array([0.0, 1.0, 0.0])
    x_B_d = np.cross(y_B_d, z_B_d)
    x_B_d, _ = _unit(x_B_d)

    R_d = np.column_stack([x_B_d, y_B_d, z_B_d])
    R_d = _orthonormalize(R_d)

    return dict(T_ff=T_ff, R_d=R_d, t_d=t_d)


class MRAC:
    def __init__(self, gamma_x=2.0, gamma_r=1.0, gamma_theta=1.0):
        # True plant parameters (unknown to controller)
        self.theta_T_true = 1.0 / 1.85
        self.theta_R_true = 1.0 / np.array([0.032, 0.034, 0.055])

        # Nominal parameters used in feedforward and initial estimates
        self.m_nom = 1.50
        self.J_nom = np.diag([0.028, 0.030, 0.045])

        # Reference model parameters
        self.wn = 1.8
        self.zeta = 0.85
        self.KP_p = (self.wn ** 2) * np.eye(3)
        self.KD_p = (2.0 * self.zeta * self.wn) * np.eye(3)

        # 6D translational reference model matrix A_m,p and input matrix B_m,p
        A2 = np.array([[0.0, 1.0], [-self.wn ** 2, -2.0 * self.zeta * self.wn]])
        self.Am_p = scipy.linalg.block_diag(A2, A2, A2)
        self.Bm_p = np.vstack((np.zeros((3, 3)), np.eye(3)))

        # Lyapunov equation A^T P + P A = -Q
        Q = np.diag([3.0, 3.0, 3.0, 1.0, 1.0, 1.0])
        self.P_p = scipy.linalg.solve_continuous_lyapunov(self.Am_p.T, -Q)

        # Rotational gains
        self.KR = np.diag([5.0, 5.0, 3.0])
        self.KOmega = np.diag([2.0, 2.0, 1.4])

        # Adaptation gains
        self.Gamma_x = float(gamma_x)
        self.Gamma_r = float(gamma_r)
        self.Gamma_theta = float(gamma_theta)

        # Projection bounds (inverse mass and inverse inertia)
        self.theta_T_min = 1.0 / 3.0
        self.theta_T_max = 1.0 / 0.7
        self.theta_R_min = 1.0 / np.array([0.070, 0.070, 0.100])
        self.theta_R_max = 1.0 / np.array([0.010, 0.010, 0.015])

        # Simulation horizon
        self.dt = 0.01
        self.T = 40.0

    def _disturbance(self, disturbance_fn, tk):
        if disturbance_fn is None:
            return np.zeros(3), np.zeros(3)

        out = disturbance_fn(tk)
        if np.isscalar(out):
            return np.array([0.0, 0.0, float(out)]), np.zeros(3)
        if isinstance(out, tuple) and len(out) == 2:
            return np.asarray(out[0], dtype=float), np.asarray(out[1], dtype=float)

        arr = np.asarray(out, dtype=float)
        if arr.shape == (3,):
            return arr, np.zeros(3)
        return np.zeros(3), np.zeros(3)

    def simulate(self, disturbance_fn=None, robust_method=None, robust_param=0.0):
        n = int(self.T / self.dt) + 1
        t = np.linspace(0.0, self.T, n)

        # State histories
        p = np.zeros((n, 3))
        v = np.zeros((n, 3))
        Omega = np.zeros((n, 3))
        R_hist = np.zeros((n, 3, 3))

        # Desired histories
        p_d_hist = np.zeros((n, 3))
        R_d_hist = np.zeros((n, 3, 3))

        # Input and parameter histories
        T_cmd = np.zeros(n)
        tau_cmd = np.zeros((n, 3))
        theta_T_hist = np.zeros(n)
        theta_R_hist = np.zeros((n, 3))

        # Errors
        e_p_hist = np.zeros((n, 3))
        e_v_hist = np.zeros((n, 3))
        e_R_hist = np.zeros((n, 3))
        e_Omega_hist = np.zeros((n, 3))

        # Initial conditions
        p[0] = np.array([0.0, 0.0, 0.9])
        v[0] = np.array([0.0, 0.0, 0.0])
        Omega[0] = np.array([0.0, 0.0, 0.0])
        R_hist[0] = np.eye(3)

        theta_T_hat = 1.0 / self.m_nom
        theta_R_hat = 1.0 / np.diag(self.J_nom)

        ez = np.array([0.0, 0.0, 1.0])
        g = 9.81
        J_true = np.diag(1.0 / self.theta_R_true)

        for k in range(n):
            tk = t[k]
            ref = _flat_reference(tk)
            ff = _flatness_map(ref, mass=self.m_nom)

            # Numerical desired angular rates from R_d derivatives
            ref_n1 = _flat_reference(min(tk + self.dt, self.T))
            ff_n1 = _flatness_map(ref_n1, mass=self.m_nom)
            R_d = ff["R_d"]
            R_d_n1 = ff_n1["R_d"]

            R_d_dot = (R_d_n1 - R_d) / self.dt
            Omega_d = _vee(R_d.T @ R_d_dot)

            ref_n2 = _flat_reference(min(tk + 2.0 * self.dt, self.T))
            ff_n2 = _flatness_map(ref_n2, mass=self.m_nom)
            R_d_n2 = ff_n2["R_d"]
            R_d_dot_n1 = (R_d_n2 - R_d_n1) / self.dt
            Omega_d_n1 = _vee(R_d_n1.T @ R_d_dot_n1)
            dOmega_d = (Omega_d_n1 - Omega_d) / self.dt

            p_d_hist[k] = ref["p_d"]
            R_d_hist[k] = R_d

            pk = p[k]
            vk = v[k]
            Rk = R_hist[k]
            Omegak = Omega[k]

            # Translational errors
            e_p = pk - ref["p_d"]
            e_v = vk - ref["v_d"]

            # Geometric rotational errors
            e_R = 0.5 * _vee(R_d.T @ Rk - Rk.T @ R_d)
            e_Omega = Omegak - Rk.T @ R_d @ Omega_d

            # Flatness + feedback command
            a_fb = -self.KP_p @ e_p - self.KD_p @ e_v
            t_cmd = ref["a_d"] + a_fb + g * ez
            _, t_cmd_norm = _unit(t_cmd)
            T_k = t_cmd_norm / max(theta_T_hat, self.theta_T_min)

            # Rotational command (feedforward + geometric feedback)
            J_hat = np.diag(1.0 / np.clip(theta_R_hat, self.theta_R_min, self.theta_R_max))
            tau_ff = J_hat @ dOmega_d + np.cross(Omega_d, J_hat @ Omega_d)
            tau_fb = -self.KR @ e_R - self.KOmega @ e_Omega
            tau_k = tau_ff + tau_fb

            # Store controls and estimates
            T_cmd[k] = T_k
            tau_cmd[k] = tau_k
            theta_T_hist[k] = theta_T_hat
            theta_R_hist[k] = theta_R_hat

            e_p_hist[k] = e_p
            e_v_hist[k] = e_v
            e_R_hist[k] = e_R
            e_Omega_hist[k] = e_Omega

            if k < n - 1:
                x_T = np.hstack((e_p, e_v))
                psi_T = self.Bm_p.T @ (self.P_p @ x_T)
                phi_T = T_k * (Rk @ ez)

                # MRAC updates (translational + rotational)
                theta_T_dot = self.Gamma_x * float(phi_T @ psi_T)
                phi_R = tau_k - np.cross(Omegak, J_hat @ Omegak)
                theta_R_dot = self.Gamma_r * phi_R * e_Omega

                # Robust modifications
                if robust_method == "deadzone":
                    if np.linalg.norm(x_T) <= robust_param:
                        theta_T_dot = 0.0
                    if np.linalg.norm(np.hstack((e_R, e_Omega))) <= robust_param:
                        theta_R_dot[:] = 0.0
                elif robust_method == "sigma":
                    sigma = float(robust_param)
                    theta_T_dot -= sigma * self.Gamma_x * theta_T_hat
                    theta_R_dot -= sigma * self.Gamma_r * theta_R_hat

                # Integrate estimates + projection bounds
                theta_T_hat = np.clip(
                    theta_T_hat + self.dt * theta_T_dot,
                    self.theta_T_min,
                    self.theta_T_max,
                )
                theta_R_hat = np.clip(
                    theta_R_hat + self.dt * theta_R_dot,
                    self.theta_R_min,
                    self.theta_R_max,
                )

                # Disturbances
                d_p, d_tau = self._disturbance(disturbance_fn, tk)

                # Plant integration
                a_k = -g * ez + self.theta_T_true * (T_k * (Rk @ ez)) + d_p
                p[k + 1] = pk + self.dt * vk
                v[k + 1] = vk + self.dt * a_k

                rot_rhs = -np.cross(Omegak, J_true @ Omegak) + tau_k + d_tau
                Omega_dot = self.theta_R_true * rot_rhs
                Omega[k + 1] = Omegak + self.dt * Omega_dot

                R_dot = Rk @ _skew(Omegak)
                R_hist[k + 1] = _orthonormalize(Rk + self.dt * R_dot)

        e_z = p[:, 2] - p_d_hist[:, 2]
        e_R_norm = np.linalg.norm(e_R_hist, axis=1)
        e_Omega_norm = np.linalg.norm(e_Omega_hist, axis=1)

        err_T = np.abs(theta_T_hist - self.theta_T_true)
        err_R = np.linalg.norm(theta_R_hist - self.theta_R_true, axis=1)
        param_err = np.sqrt(err_T ** 2 + err_R ** 2)

        # Maintain legacy keys while adding quadrotor-focused outputs
        return dict(
            t=t,
            x=np.column_stack([p[:, 2], v[:, 2]]),
            xm=np.column_stack([p_d_hist[:, 2], np.gradient(p_d_hist[:, 2], self.dt)]),
            e=e_z,
            u=T_cmd,
            param_err=param_err,
            r=p_d_hist[:, 2],
            Kx_hist=np.column_stack([theta_T_hist, np.linalg.norm(theta_R_hist, axis=1)]),
            Kr_hist=theta_T_hist,
            Theta_hist=theta_R_hist,
            p=p,
            v=v,
            p_d=p_d_hist,
            R=R_hist,
            R_d=R_d_hist,
            tau=tau_cmd,
            e_p=e_p_hist,
            e_v=e_v_hist,
            e_R=e_R_hist,
            e_R_norm=e_R_norm,
            e_Omega_norm=e_Omega_norm,
            theta_T_hist=theta_T_hist,
            theta_R_hist=theta_R_hist,
        )


def _save(fig, path):
    fig.tight_layout()
    path = path.with_suffix(".pdf")
    fig.savefig(path, format="pdf", bbox_inches="tight")
    plt.close(fig)


def plot_q1b(res, out_dir):
    t = res["t"]
    fig, axes = plt.subplots(4, 1, figsize=(10, 12), sharex=True)
    fig.suptitle(
        r"Problem 1(b): Quadrotor Flatness + MRAC ($\sigma=(x,y,z,\psi)^\top$)",
        fontsize=13,
    )

    axes[0].plot(t, res["p"][:, 2], color="steelblue", label=r"$z$ (plant)")
    axes[0].plot(t, res["p_d"][:, 2], color="tomato", linestyle="--", label=r"$z_d$")
    axes[0].set_ylabel(r"Altitude $z$ (m)")
    axes[0].legend(loc="best")
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, res["e"], color="purple", label=r"$e_z = z-z_d$")
    axes[1].set_ylabel(r"Altitude Error (m)")
    axes[1].legend(loc="best")
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, res["param_err"], color="darkorange", label=r"$\|\tilde\theta\|$")
    axes[2].set_ylabel("Parameter Error Norm")
    axes[2].legend(loc="best")
    axes[2].grid(True, alpha=0.3)

    axes[3].plot(t, res["u"], color="seagreen", label=r"$T_{cmd}$")
    axes[3].set_ylabel(r"Thrust Command (N)")
    axes[3].set_xlabel("Time (s)")
    axes[3].legend(loc="best")
    axes[3].grid(True, alpha=0.3)

    _save(fig, out_dir / "q1b_mrac.pdf")


def plot_q1c(results_dict, out_dir):
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(r"Problem 1(c): Effect of Adaptation Gain $\Gamma_T$", fontsize=13)

    colors = plt.cm.tab10(np.linspace(0, 0.6, len(results_dict)))

    for (gamma, res), color in zip(results_dict.items(), colors):
        lbl = rf"$\Gamma_T = {gamma}$"
        axes[0].plot(res["t"], res["e"], color=color, label=lbl, alpha=0.85)
        axes[1].plot(res["t"], res["param_err"], color=color, label=lbl, alpha=0.85)
        axes[2].plot(res["t"], res["u"], color=color, label=lbl, alpha=0.85)

    axes[0].set_ylabel(r"Altitude Error $e_z$ (m)")
    axes[0].legend(loc="best", fontsize=9)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel("Parameter Error Norm")
    axes[1].legend(loc="best", fontsize=9)
    axes[1].grid(True, alpha=0.3)

    axes[2].set_ylabel(r"Thrust Command $T_{cmd}$ (N)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="upper right", fontsize=9)
    axes[2].grid(True, alpha=0.3)

    _save(fig, out_dir / "q1c_gain_comparison.pdf")


def plot_q2_single(res, title, fname, out_dir):
    t = res["t"]
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    fig.suptitle(title, fontsize=13)

    axes[0].plot(t, res["e"], color="purple", label=r"$e_z = z-z_d$")
    axes[0].set_ylabel(r"Altitude Error (m)")
    axes[0].legend(loc="best")
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, res["param_err"], color="darkorange", label="Parameter Error Norm")
    axes[1].set_ylabel("Parameter Error Norm")
    axes[1].legend(loc="best")
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, res["u"], color="seagreen", label=r"$T_{cmd}$")
    axes[2].set_ylabel(r"Thrust Command (N)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="best")
    axes[2].grid(True, alpha=0.3)

    _save(fig, out_dir / fname)


def plot_q2_comparison(results_dict, title, fname, out_dir):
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
    axes[0].legend(loc="best", fontsize=9)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel("Parameter Error Norm")
    axes[1].legend(loc="best", fontsize=9)
    axes[1].grid(True, alpha=0.3)

    axes[2].set_ylabel(r"Thrust Command (N)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="best", fontsize=9)
    axes[2].grid(True, alpha=0.3)

    _save(fig, out_dir / fname)


def plot_q2d(results_dict, title, param_name, fname, out_dir):
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(title, fontsize=13)

    colors = plt.cm.viridis(np.linspace(0, 0.9, len(results_dict)))
    linestyles = ["-", "--", "-.", ":", "-", "--"]

    for i, ((val, res), color) in enumerate(zip(results_dict.items(), colors)):
        lbl = "$\\" + param_name + f" = {val}$"
        ls = linestyles[i % len(linestyles)]
        axes[0].plot(res["t"], res["e"], color=color, linestyle=ls, label=lbl, alpha=0.85)
        axes[1].plot(res["t"], res["param_err"], color=color, linestyle=ls, label=lbl, alpha=0.85)
        axes[2].plot(res["t"], res["u"], color=color, linestyle=ls, label=lbl, alpha=0.85)

    axes[0].set_ylabel(r"Altitude Error (m)")
    axes[0].legend(loc="best", fontsize=9)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel("Parameter Error Norm")
    axes[1].legend(loc="best", fontsize=9)
    axes[1].grid(True, alpha=0.3)

    axes[2].set_ylabel(r"Thrust Command (N)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend(loc="best", fontsize=9)
    axes[2].grid(True, alpha=0.3)

    _save(fig, out_dir / fname)


if __name__ == "__main__":
    out_dir = Path("plots")
    out_dir.mkdir(exist_ok=True)

    print("Problem 1(b): Simulating quadrotor flatness + baseline MRAC ...")
    mrac_baseline = MRAC(gamma_x=2.0, gamma_r=1.0, gamma_theta=1.0)
    res_1b = mrac_baseline.simulate()
    plot_q1b(res_1b, out_dir)

    print("Problem 1(c): Simulating multiple adaptation gains ...")
    gamma_values = [0.5, 1.0, 2.0, 4.0, 8.0]
    results_1c = {}
    for g in gamma_values:
        print(f"  Gamma_T = {g} ...")
        m = MRAC(gamma_x=float(g), gamma_r=1.0, gamma_theta=1.0)
        results_1c[g] = m.simulate()
    plot_q1c(results_1c, out_dir)

    dist_fn = lambda tt: (
        np.array([
            0.08 * np.sin(0.8 * tt),
            0.06 * np.cos(0.7 * tt),
            0.10 * np.sin(1.3 * tt),
        ]),
        np.array([
            0.015 * np.sin(1.1 * tt),
            0.015 * np.cos(0.9 * tt),
            0.010 * np.sin(1.7 * tt),
        ]),
    )
    mrac_p2 = MRAC(gamma_x=2.0, gamma_r=1.0, gamma_theta=1.0)

    print("Problem 2(a): Simulating parameter drift (disturbance, no robust mod) ...")
    res_drift = mrac_p2.simulate(disturbance_fn=dist_fn)
    plot_q2_single(
        res_drift,
        title=r"Problem 2(a): Flatness+MRAC Drift Case (Disturbance, No Robust Mod)",
        fname="q2a_drift.pdf",
        out_dir=out_dir,
    )

    print("Problem 2(c): Simulating dead-zone modification ...")
    res_dz = mrac_p2.simulate(disturbance_fn=dist_fn, robust_method="deadzone", robust_param=0.35)
    plot_q2_single(
        res_dz,
        title=r"Problem 2(c): Dead-Zone Modification ($\varepsilon = 0.35$)",
        fname="q2c_deadzone.pdf",
        out_dir=out_dir,
    )

    print("Problem 2(c): Simulating sigma-modification ...")
    res_sigma = mrac_p2.simulate(disturbance_fn=dist_fn, robust_method="sigma", robust_param=0.03)
    plot_q2_single(
        res_sigma,
        title=r"Problem 2(c): $\sigma$-Modification ($\sigma = 0.03$)",
        fname="q2c_sigma.pdf",
        out_dir=out_dir,
    )

    print("Problem 2: Comparison plot (drift vs dead-zone vs sigma) ...")
    plot_q2_comparison(
        results_dict={
            "Drift (no robust)": res_drift,
            "Dead-zone": res_dz,
            r"$\sigma$-mod": res_sigma,
        },
        title="Problem 2: Comparison of Robust Methods (with disturbance)",
        fname="q2_comparison_disturbance.pdf",
        out_dir=out_dir,
    )

    print("Problem 2(d): Param study for dead-zone and sigma-mod...")
    eps_values = [0.05, 0.1, 0.2, 0.35, 0.6]
    res_dz_study = {}
    for eps in eps_values:
        res_dz_study[eps] = mrac_p2.simulate(
            disturbance_fn=dist_fn, robust_method="deadzone", robust_param=eps
        )
    plot_q2d(
        res_dz_study,
        r"Problem 2(d): Dead-Zone Performance vs $\varepsilon$",
        "varepsilon",
        "q2d_deadzone_study.pdf",
        out_dir,
    )

    sigma_values = [0.005, 0.01, 0.03, 0.05, 0.08]
    res_sigma_study = {}
    for sig in sigma_values:
        res_sigma_study[sig] = mrac_p2.simulate(
            disturbance_fn=dist_fn, robust_method="sigma", robust_param=sig
        )
    plot_q2d(
        res_sigma_study,
        r"Problem 2(d): $\sigma$-Mod Performance vs $\sigma$",
        "sigma",
        "q2d_sigma_study.pdf",
        out_dir,
    )

    print("Problem 2(e): Disturbance-free comparison ...")
    res_nodist_baseline = mrac_p2.simulate()
    res_nodist_dz = mrac_p2.simulate(robust_method="deadzone", robust_param=0.1)
    res_nodist_sigma = mrac_p2.simulate(robust_method="sigma", robust_param=0.02)
    plot_q2_comparison(
        results_dict={
            "Baseline (no dist.)": res_nodist_baseline,
            "Dead-zone": res_nodist_dz,
            r"$\sigma$-mod": res_nodist_sigma,
        },
        title="Problem 2(e): Robust Methods in Disturbance-Free Case",
        fname="q2e_nodisturbance_comparison.pdf",
        out_dir=out_dir,
    )
