"""Closed-form joint solutions for the wire tip. Frame: shoulder axis at the origin, as in kin.py."""
import numpy as np, kin
L1, L2 = kin.AX[2][0][0], kin.AX[3][0][0] - kin.AX[2][0][0]
TY, DX, S1 = kin.TIP[1], kin.AX[5][0][0] - kin.AX[3][0][0], -kin.G["EZ"]
S2 = np.linalg.norm(kin.TIP - [kin.AX[5][0][0], TY, kin.G["EZ"]])
LIM = np.radians([[-170, 170], [-50, 218], [-133, -8], [-100, 175], [-180, 180], [-180, 180]])
wrap = lambda x: (x + np.pi) % (2 * np.pi) - np.pi
def ik(p, w, n=24, phis=None):
    """Every joint solution putting the wire tip at p pointing along unit w. The swing of the arm about the wire is free: n samples."""
    e1 = np.cross(w, [0, 0, 1.]); e1 = np.array([1., 0, 0]) if np.linalg.norm(e1) < 1e-6 else e1 / np.linalg.norm(e1); e2 = np.cross(w, e1)
    ph = np.arange(n) * 2 * np.pi / n if phis is None else np.atleast_1d(phis)
    a = (w + np.cos(ph)[:, None] * e1 + np.sin(ph)[:, None] * e2) / np.sqrt(2)                  # J6 axis, 45 degrees from the wire
    C = p - S2 * w - S1 * a; rho = np.hypot(C[:, 0], C[:, 1]); out = []
    with np.errstate(all="ignore"):
        for k in (0, 1):
            b, s = np.arctan2(C[:, 1], C[:, 0]), np.arcsin(TY / rho); q1 = wrap(b - s if k == 0 else b + s - np.pi)
            er = np.c_[np.cos(q1), np.sin(q1), 0 * q1]; y1 = np.c_[-np.sin(q1), np.cos(q1), 0 * q1]
            c = np.cross(y1, a); m = np.linalg.norm(c, axis=1)
            for sg in (1, -1):
                x4 = sg * c / m[:, None]; psi = np.arctan2(x4[:, 2], (x4 * er).sum(1))
                X, Zz = (C * er).sum(1) - DX * np.cos(psi), C[:, 2] - DX * np.sin(psi); D = (X**2 + Zz**2 - L1**2 - L2**2) / (2 * L1 * L2)
                z4 = np.cross(x4, y1); q5 = np.arctan2((a * y1).sum(1), -(a * z4).sum(1))
                y5 = np.cos(q5)[:, None] * y1 + np.sin(q5)[:, None] * z4; q6 = np.arctan2(-(y5 @ w), x4 @ w)
                for el in (1, -1):
                    q3 = el * np.arccos(D); q2 = np.arctan2(Zz, X) - np.arctan2(L2 * np.sin(q3), L1 + L2 * np.cos(q3))
                    q2 = (q2 + np.pi / 2) % (2 * np.pi) - np.pi / 2
                    out.append(np.c_[q1, q2, q3, (psi - q2 - q3 + np.radians(100)) % (2 * np.pi) - np.radians(100), q5, q6, ph, m, np.abs(D)])
    Q = np.concatenate(out); g = np.isfinite(Q).all(1) & (Q[:, 7] > .1) & (Q[:, 8] < .99) & ((Q[:, :6] >= LIM[:, 0]) & (Q[:, :6] <= LIM[:, 1])).all(1)
    return Q[g][:, :7]
if __name__ == "__main__":                                              # self-check: solutions must land on the target
    rng = np.random.default_rng(0); n = 0
    for _ in range(300):
        q = rng.uniform(LIM[:, 0], LIM[:, 1]); R, t = kin.fk(q)[-1]; p, w = R @ kin.TIP + t, R @ kin.WIRE
        for s in ik(p, w):
            R, t = kin.fk(s[:6])[-1]; assert np.linalg.norm(R @ kin.TIP + t - p) < 1e-9 and np.linalg.norm(R @ kin.WIRE - w) < 1e-9; n += 1
    print("ik ok,", n, "solutions checked")
