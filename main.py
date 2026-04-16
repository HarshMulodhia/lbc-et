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
    "legend.fontsize": 10
})


class MRAC:
    def __init__(self, gamma_x=100.0, gamma_r=100.0, gamma_theta=100.0):
        # Plant parameters
        self.theta = np.array([-0.018, 0.015, -0.062, 0.009, 0.021, 0.75])
        self.A = np.array([[0.0, 1.0], [self.theta[0], self.theta[1]]])
        self.B = np.array([0.0, 1.0])
        self.Lambda = self.theta[5]; self.sign_Lambda = np.sign(self.Lambda)

        # Reference model parameters
        self.wn = 1.0; self.zeta = 0.7
        self.Am = np.array([[0.0, 1.0], [-self.wn**2,  -2.0*self.zeta*self.wn]])
        self.Bm = np.array([0.0, self.wn**2])

        # Adaptation gains
        self.Gamma_x = gamma_x * np.eye(2)
        self.Gamma_r = gamma_r
        self.Gamma_theta = gamma_theta * np.eye(3)

        # Lyapunov equation: Am^T P + P Am = -Q
        Q = np.diag([1, 10])
        self.P = scipy.linalg.solve_continuous_lyapunov(self.Am.T, -Q)
        self.PB = self.P @ self.B

        # Ideal gains from matching conditions
        self.Kx_ideal = np.array([
            -(self.wn**2  + self.theta[0]) / self.Lambda,
            -(2.0*self.zeta*self.wn + self.theta[1]) / self.Lambda,
        ])
        self.Kr_ideal = self.wn**2 / self.Lambda
        self.Theta_ideal = self.theta[2:5] / self.Lambda

        # Simulation time-step
        self.dt = 0.002; self.T  = 150.0

    def simulate(self, disturbance_fn=None, robust_method=None, robust_param=0.0):
        n = int(self.T / self.dt) + 1; t = np.linspace(0.0, self.T, n)
        r_cmd  = 0.18 * np.sin(t)

        # State histories
        x = np.zeros((n, 2)); xm = np.zeros((n, 2)); u = np.zeros(n)

        # Parameter estimate histories
        Kx_hist = np.zeros((n, 2)); Kr_hist = np.zeros(n); Theta_hist = np.zeros((n, 3))

        # Initial parameter estimates (zero: unknown plant)
        Kx_hat = np.zeros(2); Kr_hat = 0.0; Theta_hat = np.zeros(3)

        # Reference model initial conditions
        phi_m, p_m = 0.0, 0.0

        for k in range(n):
            phi, p = x[k]; x_vec = np.array([phi, p]); r = r_cmd[k]

            # Store reference model state
            xm[k] = [phi_m, p_m]

            # Tracking error
            e_vec = x_vec - np.array([phi_m, p_m])
            ePB = np.dot(e_vec, self.PB)

            # Nonlinear regressor: Phi(x) = [|phi| p,  |p| p,  phi^3]^T
            Phi_x = np.array([abs(phi)*p, abs(p)*p, phi**3])

            # Control law: u = Kx_hat^T x + Kr_hat r - Theta_hat^T Phi(x)
            delta_a = (np.dot(Kx_hat, x_vec) + Kr_hat * r - np.dot(Theta_hat, Phi_x))
            #delta_a = np.clip(delta_a, -10.0, 10.0)
            u[k] = delta_a

            # Store current parameter estimates
            Kx_hist[k] = Kx_hat; Kr_hist[k] = Kr_hat; Theta_hist[k] = Theta_hat

            if k < n - 1:
                # Baseline update laws
                Kx_dot = -self.Gamma_x @ x_vec * ePB * self.sign_Lambda
                Kr_dot = -self.Gamma_r * r * ePB * self.sign_Lambda
                Theta_dot = self.Gamma_theta @ Phi_x * ePB * self.sign_Lambda

                # Robust modifications
                if robust_method == 'deadzone':
                    # Stop adaptation when augmented error is within eps-ball
                    if abs(ePB) <= robust_param:
                        Kx_dot = np.zeros(2); Kr_dot = 0.0; Theta_dot = np.zeros(3)

                elif robust_method == 'sigma':
                    # sigma-modification: leakage term prevents drift
                    sigma = robust_param
                    Kx_dot -= sigma * self.Gamma_x @ Kx_hat
                    Kr_dot -= sigma * self.Gamma_r * Kr_hat
                    Theta_dot -= sigma * self.Gamma_theta @ Theta_hat

                # Euler integration of parameters 
                Kx_hat += self.dt * Kx_dot
                Kr_hat += self.dt * Kr_dot
                Theta_hat += self.dt * Theta_dot

                # Disturbance
                d = 0.0 if disturbance_fn is None else disturbance_fn(t[k])

                # Plant integration (Euler)
                phi_dot = p
                p_dot = (self.theta[0]*phi + self.theta[1]*p
                           + (self.theta[2]*abs(phi) + self.theta[3]*abs(p))*p
                           + self.theta[4]*(phi**3) + self.theta[5]*delta_a + d)
                x[k+1, 0] = phi + self.dt * phi_dot
                x[k+1, 1] = p + self.dt * p_dot

                # Reference model integration (Euler)
                phi_m_dot = p_m
                p_m_dot = (-self.wn**2 * phi_m - 2.0*self.zeta*self.wn * p_m + self.wn**2 * r)
                phi_m += self.dt * phi_m_dot
                p_m += self.dt * p_m_dot

        # Tracking error (phi channel)
        e = x[:, 0] - xm[:, 0]

        # Total parameter estimation error norm
        err_Kx = np.linalg.norm(Kx_hist - self.Kx_ideal, axis=1)
        err_Kr = np.abs(Kr_hist - self.Kr_ideal)
        err_Theta = np.linalg.norm(Theta_hist - self.Theta_ideal, axis=1)
        param_err = np.sqrt(err_Kx**2 + err_Kr**2 + err_Theta**2)

        return dict(
            t=t, x=x, xm=xm, e=e, u=u, param_err=param_err, r=r_cmd,
            Kx_hist=Kx_hist, Kr_hist=Kr_hist, Theta_hist=Theta_hist
        )

def _save(fig, path):
    fig.tight_layout()
    path = path.with_suffix('.pdf')
    fig.savefig(path, format='pdf', bbox_inches='tight')
    plt.close(fig)

def plot_q1b(res, out_dir):
    t = res['t']
    fig, axes = plt.subplots(4, 1, figsize=(10, 12), sharex=True)
    fig.suptitle(r'Problem 1(b): MRAC Simulation ($\phi_{\rm cmd} = 0.18\sin t$, $\Gamma = 100$)',
                 fontsize=13)

    axes[0].plot(t, res['x'][:, 0], color='steelblue', label=r'$\phi$ (plant)')
    axes[0].plot(t, res['xm'][:, 0], color='tomato', linestyle='--',
                 label=r'$\phi_m$ (reference model)')
    axes[0].set_ylabel(r'Roll Angle $\phi$ (rad)')
    axes[0].legend(loc='best')
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, res['e'], color='purple', label=r'$e = \phi - \phi_m$')
    axes[1].set_ylabel(r'Tracking Error $e$ (rad)')
    axes[1].legend(loc='best')
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, res['param_err'], color='darkorange',
                 label=r'$(\|\tilde{K}_x\|^2 + \tilde{K}_r^2 + \|\tilde{\Theta}\|^2)^{1/2}$')
    axes[2].set_ylabel('Parameter Estimation Error Norm')
    axes[2].legend(loc='best')
    axes[2].grid(True, alpha=0.3)

    axes[3].plot(t, res['u'], color='seagreen', label=r'$\delta_a$ (aileron)')
    axes[3].set_ylabel(r'Aileron Input $\delta_a$ (rad)')
    axes[3].set_xlabel('Time (s)')
    axes[3].legend(loc='best')
    axes[3].grid(True, alpha=0.3)

    _save(fig, out_dir / 'q1b_mrac.pdf')

def plot_q1c(results_dict, out_dir):
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle('Problem 1(c): Effect of Adaptation Gain $\\Gamma$', fontsize=13)

    colors = plt.cm.tab10(np.linspace(0, 0.6, len(results_dict)))

    for (gamma, res), color in zip(results_dict.items(), colors):
        lbl = rf'$\Gamma = {gamma}$'
        axes[0].plot(res['t'], res['e'], color=color, label=lbl, alpha=0.85)
        axes[1].plot(res['t'], res['param_err'], color=color, label=lbl, alpha=0.85)
        axes[2].plot(res['t'], res['u'], color=color, label=lbl, alpha=0.85)

    axes[0].set_ylabel(r'Tracking Error $e$ (rad)')
    axes[0].legend(loc='best', fontsize=9)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel('Parameter Estimation Error Norm')
    axes[1].legend(loc='best', fontsize=9)
    axes[1].grid(True, alpha=0.3)

    axes[2].set_ylabel(r'Aileron Input $\delta_a$ (rad)')
    axes[2].set_xlabel('Time (s)')
    axes[2].legend(loc='upper right', fontsize=9)
    axes[2].grid(True, alpha=0.3)

    _save(fig, out_dir / 'q1c_gain_comparison.pdf')

def plot_q2_single(res, title, fname, out_dir):
    t = res['t']
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    fig.suptitle(title, fontsize=13)

    axes[0].plot(t, res['e'], color='purple', label=r'$e = \phi - \phi_m$')
    axes[0].set_ylabel(r'Tracking Error $e$ (rad)')
    axes[0].legend(loc='best')
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(t, res['param_err'], color='darkorange',
                 label='Parameter Estimation Error Norm')
    axes[1].set_ylabel('Parameter Estimation Error Norm')
    axes[1].legend(loc='best')
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, res['u'], color='seagreen', label=r'$\delta_a$ (aileron)')
    axes[2].set_ylabel(r'Aileron Input $\delta_a$ (rad)')
    axes[2].set_xlabel('Time (s)')
    axes[2].legend(loc='best')
    axes[2].grid(True, alpha=0.3)

    _save(fig, out_dir / fname)

def plot_q2_comparison(results_dict, title, fname, out_dir):
    styles = {
        'Drift (no robust)': ('purple',    '-'),
        'Dead-zone': ('steelblue', '--'),
        r'$\sigma$-mod': ('tomato',    '-.'),
    }
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(title, fontsize=13)

    for (label, res), (color, ls) in zip(results_dict.items(), styles.values()):
        axes[0].plot(res['t'], res['e'], color=color, ls=ls, label=label, alpha=0.9)
        axes[1].plot(res['t'], res['param_err'], color=color, ls=ls, label=label, alpha=0.9)
        axes[2].plot(res['t'], res['u'], color=color, ls=ls, label=label, alpha=0.9)

    axes[0].set_ylabel(r'Tracking Error $e$ (rad)')
    axes[0].legend(loc='best', fontsize=9)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel('Parameter Estimation Error Norm')
    axes[1].legend(loc='best', fontsize=9)
    axes[1].grid(True, alpha=0.3)

    axes[2].set_ylabel(r'Aileron Input $\delta_a$ (rad)')
    axes[2].set_xlabel('Time (s)')
    axes[2].legend(loc='best', fontsize=9)
    axes[2].grid(True, alpha=0.3)

    _save(fig, out_dir / fname)

def plot_q2d(results_dict, title, param_name, fname, out_dir):
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)
    fig.suptitle(title, fontsize=13)

    colors = plt.cm.viridis(np.linspace(0, 0.9, len(results_dict)))
    linestyles = ['-', '--', '-.', ':', '-', '--']

    for i, ((val, res), color) in enumerate(zip(results_dict.items(), colors)):
        lbl = "$\\" + param_name + f" = {val}$"
        ls = linestyles[i % len(linestyles)]
        axes[0].plot(res['t'], res['e'], color=color, linestyle=ls, label=lbl, alpha=0.85)
        axes[1].plot(res['t'], res['param_err'], color=color, linestyle=ls, label=lbl, alpha=0.85)
        axes[2].plot(res['t'], res['u'], color=color, linestyle=ls, label=lbl, alpha=0.85)

    axes[0].set_ylabel(r'Tracking Error $e$ (rad)')
    axes[0].legend(loc='best', fontsize=9)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel('Parameter Error Norm')
    axes[1].legend(loc='best', fontsize=9)
    axes[1].grid(True, alpha=0.3)

    axes[2].set_ylabel(r'Aileron Input $\delta_a$ (rad)')
    axes[2].set_xlabel('Time (s)')
    axes[2].legend(loc='best', fontsize=9)
    axes[2].grid(True, alpha=0.3)

    _save(fig, out_dir / fname)

if __name__ == '__main__':
    out_dir = Path('plots')
    out_dir.mkdir(exist_ok=True)

    print("Problem 1(b): Simulating baseline MRAC (Gamma = 100) ...")
    mrac_baseline = MRAC(gamma_x=100.0, gamma_r=100.0, gamma_theta=100.0)
    res_1b = mrac_baseline.simulate()
    plot_q1b(res_1b, out_dir)

    print("Problem 1(c): Simulating multiple adaptation gains ...")
    gamma_values = [1, 5, 20, 50, 100, 150]
    results_1c = {}
    for g in gamma_values:
        print(f"  Gamma = {g} ...")
        m = MRAC(gamma_x=float(g), gamma_r=float(g), gamma_theta=float(g))
        results_1c[g] = m.simulate()
    plot_q1c(results_1c, out_dir)

    dist_fn = lambda t: 0.5 * np.sin(2.0 * t) + 0.1
    mrac_p2 = MRAC(gamma_x=100.0, gamma_r=100.0, gamma_theta=100.0)

    # 2(a): parameter drift: disturbance ON, no robust modification
    print("Problem 2(a): Simulating parameter drift (disturbance, no robust mod) ...")
    res_drift = mrac_p2.simulate(disturbance_fn=dist_fn)
    plot_q2_single(res_drift,
                   title=r'Problem 2(a): Parameter Drift: Disturbance, No Robust Mod',
                   fname='q2a_drift.pdf', out_dir=out_dir)

    # 2(c): dead-zone modification
    print("Problem 2(c): Simulating dead-zone modification ...")
    res_dz = mrac_p2.simulate(disturbance_fn=dist_fn, robust_method='deadzone', robust_param=0.3)
    plot_q2_single(res_dz,
                   title=r'Problem 2(c): Dead-Zone Modification ($\varepsilon = 0.3$)',
                   fname='q2c_deadzone.pdf', out_dir=out_dir)

    # 2(c): sigma-modification
    print("Problem 2(c): Simulating sigma-modification ...")
    res_sigma = mrac_p2.simulate(disturbance_fn=dist_fn, robust_method='sigma', robust_param=0.01)
    plot_q2_single(res_sigma,
                   title=r'Problem 2(c): $\sigma$-Modification ($\sigma = 0.01$)',
                   fname='q2c_sigma.pdf', out_dir=out_dir)

    # Comparison: all three disturbance cases overlaid
    print("Problem 2: Comparison plot (drift vs dead-zone vs sigma) ...")
    plot_q2_comparison(
        results_dict={
            'Drift (no robust)': res_drift,
            'Dead-zone': res_dz,
            r'$\sigma$-mod': res_sigma,
        },
        title='Problem 2: Comparison of Robust Methods (with disturbance)',
        fname='q2_comparison_disturbance.pdf', out_dir=out_dir,
    )

    # 2(d): Param study
    print("Problem 2(d): Param study for dead-zone and sigma-mod...")
    eps_values = [0.01, 0.05, 0.1, 0.3, 1.0]
    res_dz_study = {}
    for eps in eps_values:
        res_dz_study[eps] = mrac_p2.simulate(disturbance_fn=dist_fn, robust_method='deadzone', robust_param=eps)
    plot_q2d(res_dz_study, r'Problem 2(d): Dead-Zone Performance vs $\varepsilon$', 'varepsilon', 'q2d_deadzone_study.pdf', out_dir)

    sigma_values = [0.01, 0.05, 0.1, 0.5, 1.0]
    res_sigma_study = {}
    for sig in sigma_values:
        res_sigma_study[sig] = mrac_p2.simulate(disturbance_fn=dist_fn, robust_method='sigma', robust_param=sig)
    plot_q2d(res_sigma_study, r'Problem 2(d): $\sigma$-Mod Performance vs $\sigma$', 'sigma', 'q2d_sigma_study.pdf', out_dir)

    # 2(e): compare robust methods in the disturbance-FREE case
    print("Problem 2(e): Disturbance-free comparison ...")
    res_nodist_baseline = mrac_p2.simulate()
    res_nodist_dz = mrac_p2.simulate(robust_method='deadzone', robust_param=0.03)
    res_nodist_sigma = mrac_p2.simulate(robust_method='sigma', robust_param=0.01)
    plot_q2_comparison(
        results_dict={
            'Baseline (no dist.)': res_nodist_baseline,
            'Dead-zone': res_nodist_dz,
            r'$\sigma$-mod': res_nodist_sigma,
        },
        title='Problem 2(e): Comparison of Robust Methods with No Disturbance Case',
        fname='q2e_nodisturbance_comparison.pdf', out_dir=out_dir,
    )
