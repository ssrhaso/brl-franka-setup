"""Maps from commands to applied actions, and the exact evidence of each map.

A reading e_t is the block sum of the applied action that the sensor reads after block t. A map explains it from
the commands:

    e_t = M s_t(d) + b + noise,      s_t(d) = the sum of the commands that block t applies under a delay of d steps.

Five classes of map, each with six delays d = 0..5 (30 models):

    identity     e = s(d)                          0 parameters
    similarity   e = (p I + q J) s(d)              2 parameters: a turn and a gain (J turns by 90 degrees)
    reflection   e = (p I + q J) F s(d)            2 parameters: a mirror (F = diag(-1, 1)), then a turn and a gain
    linear       e = M s(d)                        4 parameters
    affine       e = M s(d) + b                    6 parameters (b: a drift of the block sum, b / 5 at each step)

Each class except reflection is centred on the identity. A conjugate normal-inverse-gamma prior gives each model a
closed-form evidence. Each reading t has its own noise shape R_t (from the sensor), and the fit whitens the reading
with R_t^-1/2.

Clip model. Where the actuator clips each applied value to [-1, 1], the effective commands of a map estimate (M, b)
make the linear model exact:

    c~ = M^-1 (clip(M c + b / 5) - b / 5),   so that   M c~ + b / 5 = clip(M c + b / 5).

A gain above 1 is not visible when the actions saturate, so the transform map is scaled to a largest singular value
of at most 1.
"""
from __future__ import annotations

import math

import numpy as np

BLOCK = 5                                      # control steps in one block (one step of the world model)
DELAYS = (0, 1, 2, 3, 4, 5)
CLASSES = ("identity", "similarity", "reflection", "linear", "affine")
N_PARAMS = {"identity": 0, "similarity": 2, "reflection": 2, "linear": 4, "affine": 6}
BETA0 = {"identity": np.zeros(0), "similarity": np.array([1.0, 0.0]), "reflection": np.array([0.0, 0.0]),
         "linear": np.array([1.0, 0.0, 0.0, 1.0]), "affine": np.array([1.0, 0.0, 0.0, 1.0, 0.0, 0.0])}
CLASS_WEIGHT = {"identity": 1.0, "similarity": 1.0, "reflection": 0.3, "linear": 0.5, "affine": 0.25}
DELAY_WEIGHT = 0.1                             # prior weight of each delay d > 0 against d = 0
MODELS = [(c, d) for c in CLASSES for d in DELAYS]

R_FLOOR, R_CEIL = 0.1, 1e3                     # the range of the eigenvalues of each noise shape R_t
MIN_DET = 0.05                                 # below this |det M| the clip model uses the raw sums
FIX_ITERS, FIX_TOL = 12, 2e-3                  # the fixed-point refits of the clip model
_LOG2PI = math.log(2.0 * math.pi)
_FLIP = np.array([-1.0, 1.0])


class Prior:
    """The conjugate prior, in raw block-sum units.

    s2: the expected squared norm of the block sum of a command. noise: the prior mean of the noise variance, as a
    fraction of s2. tau_map: the prior std of a map entry around the identity, at that noise. tau_bias: the prior std
    of the drift, as a fraction of sqrt(s2)."""

    def __init__(self, s2: float, noise: float = 0.01, a0: float = 2.0, tau_map: float = 1.0,
                 tau_bias: float = 0.1):
        self.s2 = float(s2)
        self.sigma0 = noise * self.s2
        self.a0 = float(a0)
        self.b0 = self.sigma0 * (self.a0 - 1.0)
        self.v_map = tau_map ** 2 / self.sigma0
        self.v_bias = tau_bias ** 2 * self.s2 / self.sigma0

    @classmethod
    def for_actions(cls, mean, std) -> "Prior":
        """The prior of a task whose raw actions have this mean and std (first two axes)."""
        mean, std = np.asarray(mean, np.float64)[:2], np.asarray(std, np.float64)[:2]
        return cls(float(BLOCK * (std ** 2).sum() + BLOCK ** 2 * (mean ** 2).sum()))

    def v0(self, cls: str) -> np.ndarray:
        v = np.full(N_PARAMS[cls], self.v_map)
        if cls == "affine":
            v[4:] = self.v_bias
        return v


def log_prior(models=MODELS, prior_identity: float = 0.5) -> np.ndarray:
    """The model prior: prior_identity on (identity, 0); the rest shared by CLASS_WEIGHT x DELAY_WEIGHT."""
    others = [i for i, (c, d) in enumerate(models) if not (c == "identity" and d == 0)]
    w = np.array([CLASS_WEIGHT[models[i][0]] * (1.0 if models[i][1] == 0 else DELAY_WEIGHT) for i in others])
    lp = np.full(len(models), -np.inf)
    lp[others] = np.log((1.0 - prior_identity) * w / w.sum())
    for i, (c, d) in enumerate(models):
        if c == "identity" and d == 0:
            lp[i] = math.log(prior_identity)
    return lp


def delayed_sums(cmd, prev) -> np.ndarray:
    """Raw command blocks cmd and the blocks before them prev [N, 5, 2] -> [6, N, 2]: the block sums of
    cat(prev, cmd)[5 - d : 10 - d] for each delay d."""
    cat = np.concatenate([np.asarray(prev, np.float64).reshape(-1, BLOCK, 2),
                          np.asarray(cmd, np.float64).reshape(-1, BLOCK, 2)], 1)
    return np.stack([cat[:, BLOCK - d: 2 * BLOCK - d].sum(1) for d in DELAYS], 0)


def design(cls: str, s: np.ndarray) -> np.ndarray:
    """The design matrix [2N, k] of a class for the command sums s [N, 2] (rows: x, then y of each reading)."""
    s = np.asarray(s, np.float64).reshape(-1, 2)
    n = s.shape[0]
    sx, sy = s[:, 0], s[:, 1]
    z, o = np.zeros(n), np.ones(n)
    if cls == "identity":
        return np.zeros((2 * n, 0))
    if cls in ("similarity", "reflection"):
        if cls == "reflection":
            sx = -sx
        rows_x, rows_y = np.stack([sx, -sy], 1), np.stack([sy, sx], 1)
    elif cls == "linear":
        rows_x, rows_y = np.stack([sx, sy, z, z], 1), np.stack([z, z, sx, sy], 1)
    elif cls == "affine":
        rows_x, rows_y = np.stack([sx, sy, z, z, o, z], 1), np.stack([z, z, sx, sy, z, o], 1)
    else:
        raise ValueError(f"unknown class {cls!r}")
    return np.stack([rows_x, rows_y], 1).reshape(2 * n, rows_x.shape[1])


def params_to_map(cls: str, beta: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(M [2, 2], b [2]) of a class for its parameters beta."""
    beta = np.asarray(beta, np.float64)
    if cls == "identity":
        return np.eye(2), np.zeros(2)
    if cls in ("similarity", "reflection"):
        p, q = beta
        m = np.array([[p, -q], [q, p]])
        return (m @ np.diag(_FLIP) if cls == "reflection" else m), np.zeros(2)
    m = np.array([[beta[0], beta[1]], [beta[2], beta[3]]])
    return m, (np.array([beta[4], beta[5]]) if cls == "affine" else np.zeros(2))


def whiteners(R) -> tuple[np.ndarray, np.ndarray]:
    """Noise shapes R [N, 2, 2] -> (W [N, 2, 2] with W R W^T = I, log det R [N]), eigenvalues in [R_FLOOR, R_CEIL]."""
    R = np.asarray(R, np.float64).reshape(-1, 2, 2)
    R = 0.5 * (R + np.swapaxes(R, 1, 2))
    lam, V = np.linalg.eigh(R)
    lam = np.clip(lam, R_FLOOR, R_CEIL)
    W = np.einsum("nij,nj,nkj->nik", V, 1.0 / np.sqrt(lam), V)
    return W, np.log(lam).sum(1)


def fit(cls: str, s, e, prior: Prior, R=None, weights=None, start=None) -> dict:
    """The posterior and the log evidence of one class on the command sums s [N, 2] and the readings e [N, 2].

    R [N, 2, 2]: the noise shape of each reading (None: the identity). weights [N] in [0, 1]: a reading counts as a
    fraction of an observation. start: an earlier fit (its "m" and "prec"), whose map posterior becomes the map prior;
    the noise prior stays the base one. Returns dict(logz, M, b, m, prec, an, bn)."""
    s = np.asarray(s, np.float64).reshape(-1, 2)
    e = np.asarray(e, np.float64).reshape(-1, 2)
    n, k = s.shape[0], N_PARAMS[cls]
    X = design(cls, s).reshape(n, 2, k)
    y = (e - (np.zeros_like(s) if cls == "reflection" else s)).reshape(n, 2)
    logdet_r = 0.0
    if R is not None and n:
        W, ld = whiteners(R)
        X = np.einsum("nij,njk->nik", W, X)
        y = np.einsum("nij,nj->ni", W, y)
        wts = np.ones(n) if weights is None else np.clip(np.asarray(weights, np.float64), 0.0, 1.0)
        logdet_r = float((wts * ld).sum())
    X, y = X.reshape(2 * n, k), y.reshape(-1)
    nobs = 2.0 * n
    if weights is not None:
        sw = np.repeat(np.sqrt(np.clip(np.asarray(weights, np.float64), 0.0, 1.0)), 2)
        X, y = X * sw[:, None], y * sw
        nobs = float((sw ** 2).sum())
    a0, b0 = prior.a0, prior.b0
    an = a0 + 0.5 * nobs
    if k == 0:
        bn = b0 + 0.5 * float(y @ y)
        logz = -0.5 * nobs * _LOG2PI + a0 * math.log(b0) - an * math.log(bn) + math.lgamma(an) - math.lgamma(a0)
        m, prec = np.zeros(0), np.zeros((0, 0))
    else:
        if start is None:
            m0, prec0 = np.zeros(k), np.diag(1.0 / prior.v0(cls))
        else:
            m0, prec0 = np.asarray(start["m"], np.float64), np.asarray(start["prec"], np.float64)
        yr = y - X @ m0
        prec = prec0 + X.T @ X
        rhs = X.T @ yr
        dm = np.linalg.solve(prec, rhs)
        bn = b0 + 0.5 * max(float(yr @ yr - dm @ rhs), 0.0)
        _, logdet = np.linalg.slogdet(prec)
        _, logdet0 = np.linalg.slogdet(prec0)
        logz = (-0.5 * nobs * _LOG2PI - 0.5 * logdet + 0.5 * logdet0 + a0 * math.log(b0) - an * math.log(bn)
                + math.lgamma(an) - math.lgamma(a0))
        m = m0 + dm
    M, b = params_to_map(cls, BETA0[cls] + m)
    return dict(logz=float(logz - 0.5 * logdet_r), M=M, b=b, m=m, prec=prec, an=an, bn=bn)


# ------------------------------------------------------------------------------------------------- the clip model
def transform_map(M) -> np.ndarray:
    """M scaled down to a largest singular value of at most 1."""
    M = np.asarray(M, np.float64)
    top = float(np.linalg.svd(M, compute_uv=False)[0])
    return M / top if top > 1.0 else M


def effective_sums(cmd, prev, M, b) -> np.ndarray:
    """[6, N, 2]: the delayed block sums of the effective commands of the transform map (M, b)."""
    cmd = np.asarray(cmd, np.float64).reshape(-1, BLOCK, 2)
    prev = np.asarray(prev, np.float64).reshape(-1, BLOCK, 2)
    M, b = np.asarray(M, np.float64), np.asarray(b, np.float64)
    if abs(np.linalg.det(M)) < MIN_DET:
        return delayed_sums(cmd, prev)
    Minv = np.linalg.inv(M)
    cat = np.concatenate([prev, cmd], 1)
    out = []
    for d in DELAYS:
        app = np.clip(cat[:, BLOCK - d:2 * BLOCK - d] @ M.T + b / BLOCK, -1.0, 1.0)
        out.append(((app - b / BLOCK) @ Minv.T).sum(1))
    return np.stack(out, 0)


def clipped_pred(cmd, prev, d: int, M, b) -> np.ndarray:
    """[N, 2]: the block sums of the clipped applied actions under the map (M, b) and the delay d."""
    cat = np.concatenate([np.asarray(prev, np.float64).reshape(-1, BLOCK, 2),
                          np.asarray(cmd, np.float64).reshape(-1, BLOCK, 2)], 1)
    win = cat[:, BLOCK - d:2 * BLOCK - d]
    return np.clip(win @ np.asarray(M, np.float64).T + np.asarray(b, np.float64) / BLOCK, -1.0, 1.0).sum(1)


# ------------------------------------------------------------------------------------------------- summaries
def smin(M) -> float:
    """The smallest singular value of a 2 x 2 map (its smallest gain in any direction)."""
    return float(np.linalg.svd(np.asarray(M, np.float64).reshape(2, 2), compute_uv=False)[-1])


def angle_gain(M) -> tuple[float, float, bool]:
    """(turn in degrees, gain, mirrored) of the turn-and-gain part of a 2 x 2 map."""
    M = np.asarray(M, np.float64)
    p, q = 0.5 * (M[0, 0] + M[1, 1]), 0.5 * (M[1, 0] - M[0, 1])
    return math.degrees(math.atan2(q, p)), math.hypot(p, q), bool(np.linalg.det(M) < 0)
