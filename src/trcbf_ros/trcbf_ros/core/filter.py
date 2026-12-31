"""Safety filters on (xhat, P): one row per obstacle plus the input set (paper eq:trcbf_qp).

Obstacle j (center c_j, radius rho_j = r_j + r_car):  h_j(x) = ||p - c_j||^2 - rho_j^2, so with
x = xhat + e:  h_j = h0 + q^T e + 1/2 e^T H e,  q = (2(phat - c_j), 0),  H = diag(2, 2, 0)  (PSD, so
the TRS is in the regular or interior case; a flat direction along theta is handled by trs.py).

TRCBF row for the certificate on (xhat, c P) (Theorem 1 with Corollary 2's margin):

    x* = xhat + e*,  grad = nabla h(x*) = (2(p* - c_j), 0),  P_c = c P,  w = P_c^{-1} e*
    P_c_dot = c_dot P + c (Q + sum_i u_i (D_i P + P D_i^T))
    a_i = grad^T g_i(xhat) - lam* w^T [c (D_i P + P D_i^T)] w
    b   = lam* w^T [c_dot P + c Q] w - alpha(B - psi) + psi_dot,       row:  a^T u >= b
    (a^T u - b - alpha(B - psi) + psi_dot is the derivative of B(xhat, c P) along the observer; test_core checks it.)
    psi = psi_dot = 0 without the reset reference of Corollary 2 (core/margin.py ResetReference).

alpha(B) (alpha_form; every form has slope k_alpha at B = 0 and is k_alpha B for B < 0):
    'linear'  k_alpha B
    'sat'     k_alpha B / (1 + k_alpha B / a)            = a B / (b + B), b = a / k_alpha; -> a far away
    'sqrt'    k_alpha B / sqrt(1 + k_alpha^2 B / a^2)    -> a sqrt(B) far away: d sqrt(B)/dt >= -a/2,
                                                           an approach-speed limit a/2 [m/s] far away
with a = alpha_a. All three are extended class-K, so Theorem 1 holds unchanged (B enters the row as
a number).

Speed-dependent process noise (optional): Q(v) = Q + |v| Q_v (error grows with the distance driven).
On each cone |v| is linear in u (v on the forward cone, -v on the reverse cone), so Q(v) keeps the
form G_cov + sum_i u_i G_cov,i of the paper (eq:obs_abstract) cone by cone, and the row stays one
linear row per cone: with s_v = lam* c w^T Q_v w >= 0 (ObstacleInfo.s_v),
    forward cone  a_v - s_v,     reverse cone  a_v + s_v      (b unchanged).

Methods:
  'none'     only the input set (u_des clipped to U)
  'nominal'  CBF at the estimate: a = R_d(thetahat)^T 2(phat - c_j), b = -alpha(h_j(xhat))
  'trcbf'    the row above (margin on or off is decided by the caller through c, c_dot)
  'ball'     TRCBF-ball baseline: the TRCBF row with P replaced by the ball lam_1 I, lam_1 the largest
             eigenvalue of the position block P_pp (a heading variance [rad^2] never becomes a
             radius [m^2]). The row is dB/dt of the ball value with d lam_1/dt = v_1^T P_dot v_1
             (v_1 the top eigenvector of P_pp, zero heading component). No margin (c = 1).
  'mrcbf'    MR-CBF baseline: one second-order cone per obstacle (core/mrcbf.py). eps from the same confidence
             ellipsoid (the ball around it). No margin. Linear alpha, pose state, disc at the control point.
  'cccbf'    CC-CBF baseline: one second-order cone per obstacle row, the first-order Gaussian chance constraint
             Pr(CBF condition) >= gamma (core/cccbf.py), z_gamma = Phi^{-1}(gamma) of the same gamma. No margin.
             Linear alpha.
  'cccbf_eta' the same rows with z = sqrt(eta), the radius of TRCBF's confidence ellipsoid (2.80 at gamma 0.95, 3 dof)
             instead of z_gamma (1.64): CC-CBF with the margin of TRCBF, so that a difference between the two is not
             the size of the margin (2026-12-03).
  'bcbf'     BCBF baseline: CBF condition on the value of the linearized barrier under the belief, h_j(xhat) -
             sqrt(eta) sqrt(g^T P g), including P_dot (core/bcbf.py, 2026-12-31). No margin. Pose state.
  All methods share the input set (cones, steering window, speed deadband with the stop candidate), the cost and the
  solver: Clarabel called directly, one tolerance, one acceptance test (core/conic.py, pip install clarabel). Before
  2026-12-31 the SOCP baselines went through cvxpy and the QP methods used the exact projection of core/qp.py.
  compiled = True builds the obstacle rows of trcbf, mrcbf, cccbf, cccbf_eta and bcbf with numba (core/compiled.py),
  so that the solve times compare as in the timing study of the paper; the rows are the same to roundoff.

Cost: (v - v_des)^2 + w_omega (omega - omega_des)^2 (steering cost weight w_omega; 1 = plain
projection). solver = 'exact' (tests only) solves the QP methods with qp.project, after scaling the omega
axis by sqrt(w_omega).

Input set U: the forward cone
    v_min <= v <= v_max,   v tan(delta_lo) / L <= omega <= v tan(delta_hi) / L   (v_min >= 0)
and, with reverse, also the reverse cone
    -v_rev <= v <= 0,      v tan(delta_hi) / L <= omega <= v tan(delta_lo) / L,
both meaning delta_lo <= delta <= delta_hi for delta = atan(omega L / v); at v = 0 they force
omega = 0 (the car cannot turn in place). The union of the two cones (a bow tie through the origin)
is not convex, so the problem is solved on each cone and the cheaper feasible solution is kept
(ties: forward). delta_lo/hi (from the controller) combine the servo limit and the servo rate limit
around the last command, so the published input is exactly the solution (no clipping after it).

Speed deadband v_dead > 0 (optional): the VESC speed controller does not drive the motor for
|command| below its minimum ERPM (s_pid_min_erpm / speed_to_erpm_gain), so 0 < |v| < v_dead is not
an input the car executes. U is then  {0} U {forward cone, v >= v_dead} U {reverse cone,
v <= -v_dead}: the cones start at v_dead and the stop u = 0 is a third candidate, feasible iff every
row holds at u = 0 (b_j <= 0, conic.CHECK_TOL); the cheapest feasible candidate is kept (ties: forward,
reverse, stop). The stop costs at most v_des^2 + w omega_des^2 and the reverse cone at least
(v_des + v_dead)^2, so near an obstacle a feasible stop wins over backing up, and it can last: at rest
xhat does not move and B changes only through P.
v_dead = 0 is the input set above.

Discs and the lifted state (2026-12-02): every entry of `obstacles` is one barrier row, a disc of the
car at distance ell along the body axis from P against one obstacle, rho = r_j + r_disc. Its centre is
M x with M = [I_2  0] (pose state, ell = 0 only) or M = [I_2  ell I_2] (lifted state
z = (p, cos theta, sin theta), model.py), so h = ||M x - c_j||^2 - rho^2 is quadratic in the state with
H = 2 M^T M, q = 2 M^T (M xhat - c_j), grad = 2 M^T (M x* - c_j); the rows above are unchanged. For
ell = 0 on the pose state these are exactly the numbers of the single disc. ball, mrcbf and bcbf are
written for the pose state only.

Logged per obstacle: ObstacleInfo.B is the value the filter enforced -- B(xhat, c P) for trcbf,
the ball value for ball, the linearized value for bcbf, h_j(xhat) for nominal, nan for none, mrcbf and cccbf. robust_values() gives
B(xhat, P) for every method.
"""

import math
import time
from dataclasses import dataclass, field

import numpy as np

from trcbf_ros.core import conic, qp
from trcbf_ros.core.bcbf import bcbf_row
from trcbf_ros.core.model import N_LIFT, N_STATE, d_matrices, disc_map, g_matrix, model_fns
from trcbf_ros.core.trs import TRSWorkspace

H_OBS = np.diag([2.0, 2.0, 0.0])
CASE_CODE = {'interior': 0, 'regular': 1, 'hard': 2, 'hard_multi': 3, 'nominal': -1, 'mrcbf': -2, 'cccbf': -3,
             'cccbf_eta': -4, 'bcbf': -5}
METHODS = ('none', 'nominal', 'trcbf', 'ball', 'mrcbf', 'cccbf', 'cccbf_eta', 'bcbf')
SOCP_METHODS = ('mrcbf', 'cccbf', 'cccbf_eta')
ALPHA_FORMS = ('linear', 'sat', 'sqrt')
SOLVERS = ('clarabel', 'exact')      # exact: QP methods only (tests; the car until 2026-12-22)
N_INPUT_ROWS = conic.N_INPUT_ROWS
ACTIVE_TOL = 1e-6                   # a row counts as active below this relative slack (log column n_active)
CONE_FORWARD, CONE_REVERSE, CONE_NONE, CONE_STOP = 1, -1, 0, 2


@dataclass
class Obstacle:
    cx: float
    cy: float
    rho: float              # r_j + r_car (r_j + r_disc for a disc off the control point)
    ell: float = 0.0        # disc centre at P + ell (cos theta, sin theta) [m] (lifted state if != 0)
    r_disc: float = math.nan  # radius of the car's disc (r_car for the single disc), for logging/markers


@dataclass
class ObstacleInfo:
    B: float = math.nan          # value the filter enforced (see the module docstring)
    lam: float = math.nan
    case: int = -1
    x_star: np.ndarray = field(default_factory=lambda: np.full(3, math.nan))
    s_v: float = 0.0             # speed-noise coefficient: a_v -= s_v (forward), += s_v (reverse)


@dataclass
class FilterResult:
    u: np.ndarray
    feasible: bool
    obstacles: list
    n_active: int
    solve_time: float
    cone: int = CONE_NONE        # CONE_FORWARD, CONE_REVERSE, CONE_STOP (deadband), CONE_NONE if infeasible
    iterations: int = 0          # Clarabel iterations, the larger of the two input cones
    solver_odd: bool = False     # a cone ended neither Solved nor PrimalInfeasible (early stop, tolerance not met)


class SafetyFilter:

    def __init__(self, obstacles, method, d, L, k_alpha, eta, v_min, v_max, delta_max,
                 w_omega=1.0, reverse=False, v_rev=0.0, v_dead=0.0, alpha_form='linear', alpha_a=0.0,
                 lifted=False, gamma=None, solver='clarabel', compiled=False):
        if method not in METHODS:
            raise ValueError(f'method must be one of {METHODS}, got {method!r}')
        if alpha_form not in ALPHA_FORMS:
            raise ValueError(f'alpha_form must be one of {ALPHA_FORMS}, got {alpha_form!r}')
        if alpha_form != 'linear' and not (math.isfinite(alpha_a) and alpha_a > 0.0):
            raise ValueError(f'alpha_form {alpha_form!r} needs alpha_a > 0, got {alpha_a}')
        if alpha_form != 'linear' and method in SOCP_METHODS:
            raise ValueError(f'{method} is implemented for the linear alpha only')
        if method == 'cccbf' and not (gamma is not None and 0.0 < gamma < 1.0):
            raise ValueError(f'cccbf needs the confidence level gamma in (0, 1), got {gamma}')
        if v_min < 0.0:
            raise ValueError('v_min must be >= 0 (reverse driving is the reverse cone)')
        if not (math.isfinite(w_omega) and w_omega > 0.0):
            raise ValueError(f'w_omega must be > 0, got {w_omega}')
        if not v_rev >= 0.0:
            raise ValueError(f'v_rev must be >= 0, got {v_rev}')
        if not (math.isfinite(v_dead) and 0.0 <= v_dead < v_max):
            raise ValueError(f'need 0 <= v_dead < v_max, got {v_dead}')
        if solver not in SOLVERS or (solver == 'exact' and method in SOCP_METHODS):
            raise ValueError(f'solver must be one of {SOLVERS} (exact: QP methods only), got {solver!r}')
        if lifted and method in ('ball', 'mrcbf', 'bcbf'):
            raise ValueError(f'{method} is written for the pose state, not the lifted state')
        self.obstacles = list(obstacles)
        self.lifted = bool(lifted)
        self.n = N_LIFT if self.lifted else N_STATE
        self._maps()                         # a disc off P on the pose state raises here
        self._g, self._D = model_fns(self.lifted)
        self.method = method
        self.d, self.L = float(d), float(L)
        self.k_alpha, self.eta = float(k_alpha), float(eta)
        self.alpha_form, self.alpha_a = alpha_form, float(alpha_a)
        self.v_min, self.v_max = float(v_min), float(v_max)
        self.delta_max = float(delta_max)
        self.w_omega, self.reverse, self.v_rev = float(w_omega), bool(reverse), float(v_rev)
        self.v_dead = float(v_dead)
        # the reverse cone is empty when its speed limit is inside the deadband
        self.cones = (True, False) if self.reverse and self.v_rev >= self.v_dead else (True,)
        self.z = None
        if method == 'cccbf':
            from trcbf_ros.core.margin import norm_ppf
            self.z = norm_ppf(float(gamma))
        elif method in ('cccbf_eta', 'bcbf'):
            self.z = math.sqrt(self.eta)  # TRCBF's ellipsoid radius in standard deviations
        if method == 'mrcbf' and any(float(ob.ell) != 0.0 for ob in self.obstacles):
            raise ValueError('mrcbf is written for the disc at the control point (ell = 0)')
        self.solver = solver
        self._iterations, self._odd = 0, False
        self._conic = None
        if solver == 'clarabel' and method != 'none':
            self._conic = self._build_conic(len(self.obstacles))
        self._kern = None
        # the kernels cover the pose state, discs at the control point and linear alpha; solver_name() logs what ran
        if (compiled and method not in ('none', 'nominal', 'ball') and self._conic is not None and not self.lifted
                and alpha_form == 'linear' and all(float(ob.ell) == 0.0 for ob in self.obstacles)):
            self._kern = self._load_kernels()
        if self._conic is not None:          # one full solve here: imports, library loading and compiling are not timed
            x = np.zeros(self.n)
            x[0] = max([ob.cx + 2.0 * ob.rho for ob in self.obstacles], default=1.0)
            x[2] = 1.0 if self.lifted else 0.2
            self.solve(np.array([0.5, 0.0]), x, 1e-3 * np.eye(self.n), Q=1e-4 * np.eye(self.n), Q_v=1e-3 * np.eye(self.n))

    def _load_kernels(self):
        """The compiled rows (core/compiled.py)."""
        from trcbf_ros.core import compiled
        if not compiled.available():
            raise ImportError('compiled: true needs numba: pip install "numba==0.60.0" "numpy<2" (or compiled: false)')
        return compiled

    def solver_name(self):
        """For the run log, e.g. 'clarabel 0.11.1 tol 1e-09, rows numba 0.60.0, mrcbf euclid 12-31' (all methods)."""
        from trcbf_ros.core.mrcbf import VERSION
        if self._conic is None:
            return 'exact'
        rows = 'python' if self._kern is None else f'numba {self._kern.nb.__version__}'
        return f'clarabel {self._conic.version} tol {conic.TOL:g}, rows {rows}, {VERSION}'

    def _build_conic(self, n_ob):
        if self.method not in SOCP_METHODS:
            return conic.ConicFilter(self.w_omega, n_lin=n_ob)
        if self.method == 'mrcbf':
            from trcbf_ros.core.mrcbf import SOC_DIM
            return conic.ConicFilter(self.w_omega, n_soc=n_ob, m=SOC_DIM)
        from trcbf_ros.core.cccbf import soc_dim
        return conic.ConicFilter(self.w_omega, n_soc=n_ob, m=soc_dim(self.lifted))

    # ------------------------------------------------------------------
    def alpha(self, B):
        """alpha(B) of the module docstring (extended class-K, slope k_alpha at 0)."""
        kB = self.k_alpha * float(B)
        if self.alpha_form == 'linear' or kB <= 0.0:
            return kB
        if self.alpha_form == 'sat':
            return kB / (1.0 + kB / self.alpha_a)
        return kB / math.sqrt(1.0 + kB * self.k_alpha / self.alpha_a ** 2)

    def input_rows(self, lo=None, hi=None, forward=True):
        """Rows A u >= b of the forward (or reverse) cone for the steering window [lo, hi]
        (default: the steering limit)."""
        lo = -self.delta_max if lo is None else max(-self.delta_max, lo)
        hi = self.delta_max if hi is None else min(self.delta_max, hi)
        if lo > hi:
            raise ValueError(f'empty steering window [{lo}, {hi}]')
        if forward:
            A = [[1.0, 0.0], [-1.0, 0.0],
                 [math.tan(hi) / self.L, -1.0],
                 [-math.tan(lo) / self.L, 1.0]]
            b = [max(self.v_min, self.v_dead), -self.v_max, 0.0, 0.0]
        else:
            A = [[-1.0, 0.0], [1.0, 0.0],
                 [-math.tan(hi) / self.L, 1.0],
                 [math.tan(lo) / self.L, -1.0]]
            b = [self.v_dead, -self.v_rev, 0.0, 0.0]
        return A, b

    def _maps(self):
        """M of every barrier row (filter.obstacles may be replaced after construction)."""
        return [disc_map(float(ob.ell), self.lifted) for ob in self.obstacles]

    def _workspaces(self, P, maps):
        """One TRS workspace per disc offset (H = 2 M^T M depends on ell only)."""
        ws = {}
        for ob, M in zip(self.obstacles, maps, strict=True):
            if float(ob.ell) not in ws:
                ws[float(ob.ell)] = TRSWorkspace(2.0 * M.T @ M, P)
        return ws

    def nominal_rows(self, xhat):
        G = self._g(xhat, self.d)
        A, b, infos = [], [], []
        for ob, M in zip(self.obstacles, self._maps(), strict=True):
            m = M @ xhat - (ob.cx, ob.cy)
            h = float(m @ m - ob.rho ** 2)
            A.append(2.0 * m @ (M @ G))
            b.append(-self.alpha(h))
            infos.append(ObstacleInfo(B=h, case=CASE_CODE['nominal'], x_star=xhat.copy()))
        return A, b, infos

    def robust_values(self, xhat, P):
        """B_j(xhat, P) = min over E_gamma(P) of h_j, for logging (paper eq:B)."""
        maps = self._maps()
        ws = self._workspaces(P, maps)
        out = []
        for ob, M in zip(self.obstacles, maps, strict=True):
            m = M @ xhat - (ob.cx, ob.cy)
            q = 2.0 * M.T @ m
            out.append(float(m @ m - ob.rho ** 2) + ws[float(ob.ell)].solve(q, self.eta).value)
        return out

    def trcbf_rows(self, xhat, P, c, c_dot, Q, Q_v=None, psi=None, psi_dot=None):
        """TRCBF rows for v >= 0 with Q(v) = Q + |v| Q_v folded in by project() through
        ObstacleInfo.s_v (module docstring). Q_v None: constant Q. psi, psi_dot (one per obstacle):
        the reset reference, alpha(B) -> alpha(B - psi) - psi_dot; None: 0."""
        n_ob = len(self.obstacles)
        psi = np.zeros(n_ob) if psi is None else np.asarray(psi, dtype=float)
        psi_dot = np.zeros(n_ob) if psi_dot is None else np.asarray(psi_dot, dtype=float)
        Pc = c * P
        maps = self._maps()
        ws = self._workspaces(Pc, maps)
        G = self._g(xhat, self.d)
        D = self._D(xhat, self.d)
        Pdot_u = [c * (Di @ P + P @ Di.T) for Di in D]
        Pdot_0 = c_dot * P + c * Q
        A, b, infos = [], [], []
        for j, (ob, M) in enumerate(zip(self.obstacles, maps, strict=True)):
            m = M @ xhat - (ob.cx, ob.cy)
            h0 = float(m @ m - ob.rho ** 2)
            q = 2.0 * M.T @ m
            res = ws[float(ob.ell)].solve(q, self.eta)
            B = h0 + res.value
            e = res.e
            x_star = xhat + e
            grad = 2.0 * M.T @ (M @ x_star - (ob.cx, ob.cy))
            w = np.linalg.solve(Pc, e)
            a = np.array([grad @ G[:, i] - res.lam * (w @ Pdot_u[i] @ w) for i in range(2)])
            A.append(a)
            b.append(res.lam * (w @ Pdot_0 @ w) - self.alpha(B - psi[j]) + psi_dot[j])
            s_v = 0.0 if Q_v is None else float(res.lam * c * (w @ Q_v @ w))
            infos.append(ObstacleInfo(B=B, lam=res.lam, case=CASE_CODE.get(res.case, 9),
                                      x_star=x_star, s_v=s_v))
        return A, b, infos

    def ball_rows(self, xhat, P, Q, Q_v=None):
        """TRCBF-ball rows: B on the ball lam_1 I. With the Lagrangian convention of trs.py the
        value depends on lam_1 through  dB/d lam_1 = -lam* ||e*||^2 / lam_1^2."""
        lam_all, V = np.linalg.eigh(P[:2, :2])
        lam1, v1 = float(lam_all[-1]), np.array([V[0, -1], V[1, -1], 0.0])
        ws = TRSWorkspace(H_OBS, lam1 * np.eye(3))
        G = g_matrix(xhat[2], self.d)
        D = d_matrices(xhat[2], self.d)
        ldot_u = [float(v1 @ (Di @ P + P @ Di.T) @ v1) for Di in D]
        ldot_0 = float(v1 @ Q @ v1)
        ldot_v = 0.0 if Q_v is None else float(v1 @ Q_v @ v1)
        A, b, infos = [], [], []
        for ob in self.obstacles:
            dp = xhat[:2] - (ob.cx, ob.cy)
            q = np.array([2.0 * dp[0], 2.0 * dp[1], 0.0])
            res = ws.solve(q, self.eta)
            B = float(dp @ dp - ob.rho ** 2) + res.value
            x_star = xhat + res.e
            grad = np.array([2.0 * (x_star[0] - ob.cx), 2.0 * (x_star[1] - ob.cy), 0.0])
            k = res.lam * float(res.e @ res.e) / lam1 ** 2
            A.append(np.array([grad @ G[:, i] - k * ldot_u[i] for i in range(2)]))
            b.append(k * ldot_0 - self.alpha(B))
            infos.append(ObstacleInfo(B=B, lam=res.lam, case=CASE_CODE.get(res.case, 9),
                                      x_star=x_star, s_v=k * ldot_v))
        return A, b, infos

    def bcbf_rows(self, xhat, P, Q, Q_v=None):
        """BCBF rows (core/bcbf.py), Q_v through ObstacleInfo.s_v as for trcbf."""
        G, D = self._g(xhat, self.d), self._D(xhat, self.d)
        A, b, infos = [], [], []
        for ob in self.obstacles:
            value, a, rhs, s_v = bcbf_row(ob, xhat, P, self.z, G, D, Q, Q_v, self.lifted)
            A.append(a)
            b.append(rhs - self.alpha(value))
            infos.append(ObstacleInfo(B=value, case=CASE_CODE['bcbf'], x_star=xhat.copy(), s_v=s_v))
        return A, b, infos

    # ------------------------------------------------------------------
    def project(self, u_des, A_ob, b_ob, lo=None, hi=None, s_v=None):
        """Weighted projection of u_des onto {A_ob u >= b_ob} within U (each cone, cheaper wins).

        s_v (one per row, optional): speed-noise coefficients, a_v - s_v on the forward cone and
        a_v + s_v on the reverse cone (module docstring).
        Returns (u, feasible, active rows of the chosen cone's problem, cone)."""
        u_des = np.asarray(u_des, dtype=float)
        A_ob = np.array([list(r) for r in A_ob], dtype=float).reshape(len(b_ob), 2)
        s_v = np.zeros(len(b_ob)) if s_v is None else np.asarray(s_v, dtype=float)
        if self._conic is not None:
            return self._project_conic(u_des, lo, hi, A_ob, np.asarray(b_ob, dtype=float), s_v)
        s = math.sqrt(self.w_omega)
        z_des = np.array([u_des[0], s * u_des[1]])
        best = (u_des.copy(), False, np.zeros(N_INPUT_ROWS + len(b_ob), dtype=bool), CONE_NONE)
        best_cost = math.inf
        for fwd in self.cones:
            A_in, b_in = self.input_rows(lo, hi, fwd)
            A_cone = A_ob.copy()
            A_cone[:, 0] += -s_v if fwd else s_v
            A = np.vstack([np.array(A_in, dtype=float), A_cone])
            b = np.array(b_in + list(b_ob), dtype=float)
            A[:, 1] /= s                     # z = (v, s omega): ||z - z_des||^2 is the weighted cost
            z, ok, active = qp.project(z_des, A, b)
            if not ok:
                continue
            u = np.array([z[0], z[1] / s])
            cost = (u[0] - u_des[0]) ** 2 + self.w_omega * (u[1] - u_des[1]) ** 2
            if cost < best_cost:
                best = (u, True, active, CONE_FORWARD if fwd else CONE_REVERSE)
                best_cost = cost
        b_arr = np.asarray(b_ob, dtype=float)
        if self.v_dead > 0.0 and np.all(b_arr <= qp.FEAS_TOL * np.maximum(1.0, np.abs(b_arr))):
            cost = u_des[0] ** 2 + self.w_omega * u_des[1] ** 2       # the stop u = 0
            if cost < best_cost:
                active = np.zeros(N_INPUT_ROWS + len(b_ob), dtype=bool)
                active[N_INPUT_ROWS:] = b_arr >= -qp.FEAS_TOL * np.maximum(1.0, np.abs(b_arr))
                best = (np.zeros(2), True, active, CONE_STOP)
        return best

    def _ob_array(self):
        return np.array([[ob.cx, ob.cy, ob.rho] for ob in self.obstacles], dtype=float).reshape(-1, 3)

    def _compiled_affine(self, xhat, P, c, c_dot, Q, Q_v, psi, psi_dot):
        """trcbf_rows / bcbf_rows from core/compiled.py; None if the TRS needs the interpreted path."""
        K, k = len(self.obstacles), self._kern
        xhat, P, Q = (np.ascontiguousarray(a, dtype=float) for a in (xhat, P, Q))
        Q_v = np.zeros((3, 3)) if Q_v is None else np.ascontiguousarray(Q_v, dtype=float)
        A, b, B, s_v = np.empty((K, 2)), np.empty(K), np.empty(K), np.empty(K)
        if self.method == 'bcbf':
            k.bcbf_rows(xhat, P, Q, Q_v, self.d, self.z, self.k_alpha, self._ob_array(), A, b, B, s_v)
            return A, b, [ObstacleInfo(B=B[j], case=CASE_CODE['bcbf'], x_star=xhat.copy(), s_v=s_v[j]) for j in range(K)]
        psi = np.zeros(K) if psi is None else np.ascontiguousarray(psi, dtype=float)
        psi_dot = np.zeros(K) if psi_dot is None else np.ascontiguousarray(psi_dot, dtype=float)
        lam, case, xs = np.empty(K), np.empty(K, dtype=np.int64), np.empty((K, 3))
        k.trcbf_rows(xhat, P, float(c), float(c_dot), Q, Q_v, self.d, self.eta, self.k_alpha, psi, psi_dot,
                     self._ob_array(), A, b, B, lam, case, xs, s_v)
        if np.any(case == k.CASE_FALLBACK):
            return None
        return A, b, [ObstacleInfo(B=B[j], lam=lam[j], case=int(case[j]), x_star=xs[j], s_v=s_v[j]) for j in range(K)]

    def _compiled_soc(self, xhat, P):
        """soc_rows from core/compiled.py."""
        K, k, m = len(self.obstacles), self._kern, self._conic.m
        xhat, P = np.ascontiguousarray(xhat, dtype=float), np.ascontiguousarray(P, dtype=float)
        C, d, e, f = np.zeros((K, m, 2)), np.zeros((K, m)), np.empty((K, 2)), np.empty(K)
        if self.method == 'mrcbf':
            k.mr_rows(xhat, P, self.d, self.eta, self.k_alpha, self._ob_array(), C, d, e, f)
        else:
            k.cc_rows(xhat, P, self.d, self.z, self.k_alpha, self._ob_array(), C, d, e, f)
        return [(C[j], d[j], e[j], float(f[j])) for j in range(K)]

    def soc_rows(self, xhat, P):
        """Second-order cone rows of the SOCP baselines."""
        if self.method == 'mrcbf':
            from trcbf_ros.core.mrcbf import mr_rows
            return mr_rows(self.obstacles, xhat, P, self.eta, self.k_alpha, self.d)
        from trcbf_ros.core.cccbf import cc_rows
        return cc_rows(self.obstacles, xhat, P, self.z, self.k_alpha, self.d, self.lifted)

    def _project_conic(self, u_des, lo, hi, A_ob=None, b_ob=None, s_v=None, socs=()):
        """The candidates of every method: each input cone, then the stop u = 0 when v_dead > 0 (feasible iff every
        obstacle row holds at u = 0); the cheapest feasible one is kept (ties: forward, reverse, stop). Same return
        as project()."""
        n_ob = len(socs) if socs else len(b_ob)
        lin = not socs and n_ob > 0
        program = self._conic
        if program.n_lin + program.n_soc != N_INPUT_ROWS + n_ob:   # rows replaced after construction (tests)
            program = self._conic = self._build_conic(n_ob)

        def cost_of(u):
            return (u[0] - u_des[0]) ** 2 + self.w_omega * (u[1] - u_des[1]) ** 2

        best, best_cost, best_A = (u_des.copy(), False, CONE_NONE), math.inf, None
        self._iterations, self._odd = 0, False
        for fwd in self.cones:
            A_in, b_in = self.input_rows(lo, hi, fwd)
            A, b = np.asarray(A_in, dtype=float), np.asarray(b_in, dtype=float)
            if lin:
                A_cone = A_ob.copy()
                A_cone[:, 0] += -s_v if fwd else s_v
                A, b = np.vstack([A, A_cone]), np.concatenate([b, b_ob])
            u, ok = program.solve(u_des, A, b, socs)
            self._iterations = max(self._iterations, program.iterations)
            self._odd |= program.status not in ('Solved', 'PrimalInfeasible')
            if ok and cost_of(u) < best_cost:
                best, best_cost, best_A = (u, True, CONE_FORWARD if fwd else CONE_REVERSE), cost_of(u), A
        zero = np.zeros(2)
        if self.v_dead > 0.0 and cost_of(zero) < best_cost and (
                conic.soc_ok(socs, zero) if socs else not n_ob or conic.lin_ok(A_ob, b_ob, zero)):
            best, best_A = (zero, True, CONE_STOP), None
        u, feasible, cone = best
        active = np.zeros(N_INPUT_ROWS + n_ob, dtype=bool)
        if feasible and n_ob:
            if socs:
                slack, scale = conic.soc_slack(socs, u), np.abs([row[3] for row in socs])
            else:
                slack = (A_ob if best_A is None else best_A[N_INPUT_ROWS:]) @ u - b_ob
                scale = np.abs(b_ob)
            active[N_INPUT_ROWS:] = np.abs(slack) <= ACTIVE_TOL * np.maximum(1.0, scale)
        return u, feasible, active, cone

    def solve(self, u_des, xhat, P, c=1.0, c_dot=0.0, Q=None, lo=None, hi=None, Q_v=None, psi=None,
              psi_dot=None):
        t0 = time.perf_counter()
        Q = np.zeros((self.n, self.n)) if Q is None else Q
        if self.method in SOCP_METHODS and self.obstacles:
            infos = [ObstacleInfo(case=CASE_CODE[self.method]) for _ in self.obstacles]  # no x*
            u, feasible, active, cone = self._project_conic(np.asarray(u_des, dtype=float), lo, hi,
                                                            socs=self.soc_rows(xhat, P) if self._kern is None
                                                            else self._compiled_soc(xhat, P))
            return FilterResult(u=u, feasible=feasible, obstacles=infos,
                                n_active=int(active[N_INPUT_ROWS:].sum()),
                                solve_time=time.perf_counter() - t0, cone=cone, iterations=self._iterations,
                            solver_odd=self._odd)
        rows = (self._compiled_affine(xhat, P, c, c_dot, Q, Q_v, psi, psi_dot)
                if self._kern is not None and self.obstacles else None)
        if rows is not None:
            Ab, bb, infos = rows
        elif self.method == 'nominal':
            Ab, bb, infos = self.nominal_rows(xhat)
        elif self.method == 'trcbf':
            Ab, bb, infos = self.trcbf_rows(xhat, P, c, c_dot, Q, Q_v, psi, psi_dot)
        elif self.method == 'ball':
            Ab, bb, infos = self.ball_rows(xhat, P, Q, Q_v)
        elif self.method == 'bcbf':
            Ab, bb, infos = self.bcbf_rows(xhat, P, Q, Q_v)
        else:                                # none, or a SOCP baseline without obstacles
            Ab, bb, infos = [], [], [ObstacleInfo() for _ in self.obstacles]
        u, feasible, active, cone = self.project(u_des, Ab, bb, lo, hi,
                                                 [i.s_v for i in infos] if len(bb) else None)
        return FilterResult(u=u, feasible=feasible, obstacles=infos,
                            n_active=int(active[N_INPUT_ROWS:].sum()),
                            solve_time=time.perf_counter() - t0, cone=cone, iterations=self._iterations,
                            solver_odd=self._odd)
