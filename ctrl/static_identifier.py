from __future__ import annotations

import csv
from datetime import datetime
import os
from pathlib import Path
import shutil
from typing import Callable

import numpy as np
import pinocchio as pin

from core.config import get_arm_spec, resource_path, writable_path

JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
TAU_NAMES = ["t_joint1", "t_joint2", "t_joint3", "t_joint4", "t_joint5", "t_joint6"]
DIR_NAMES = [f"dir_{n}" for n in JOINT_NAMES]

# 摩擦列 L2 范数低于此值视为未被激励（静态数据 q̇≈0，f_c 不可辨识）
FRICTION_EXCITE_TOL = 1e-5
# 同一姿态两侧落点的允许差 (rad)
PAIR_TOL = 0.06


def _build_reduced_model(urdf_path: str | Path) -> tuple[pin.Model, pin.Data, list[str]]:
    raw_model = pin.buildModelFromUrdf(os.fspath(Path(urdf_path)))
    if raw_model.nv > 6:
        lock_ids = list(range(7, raw_model.njoints))
        model = pin.buildReducedModel(raw_model, lock_ids, np.zeros(raw_model.nq))
    else:
        model = raw_model
    data = model.createData()
    names = [model.names[i] for i in range(1, model.njoints)]
    if len(names) != model.nv:
        names = [f"joint{i + 1}" for i in range(model.nv)]
    return model, data, names


def load_static_csv(csv_path: str | Path) -> dict:
    """加载实机静态采集 CSV，返回与辨识流程一致的数据字典。"""
    p = Path(csv_path)
    if not p.exists():
        raise FileNotFoundError(f"Static CSV not found: {p}")

    q_rows: list[list[float]] = []
    tau_rows: list[list[float]] = []
    dir_rows: list[list[float]] = []
    ts_rows: list[float] = []

    with open(p, "r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            raise ValueError(f"Empty CSV file: {p}")
        has_dir = all(k in reader.fieldnames for k in DIR_NAMES)
        for row in reader:
            try:
                q_rows.append([float(row[k]) for k in JOINT_NAMES])
                tau_rows.append([float(row[k]) for k in TAU_NAMES])
                if has_dir:
                    dir_rows.append([float(row[k]) for k in DIR_NAMES])
                ts_rows.append(float(row["timestamp"]) if "timestamp" in row and row["timestamp"] else 0.0)
            except (KeyError, ValueError):
                continue

    if not q_rows:
        raise ValueError(f"No valid data rows in CSV: {p}")

    q = np.asarray(q_rows, dtype=np.float64)
    tau = np.asarray(tau_rows, dtype=np.float64)
    dq = np.zeros_like(q)
    dt = 1.0
    if len(ts_rows) >= 2:
        diffs = np.diff(ts_rows)
        pos_diffs = diffs[diffs > 0.0]
        if pos_diffs.size > 0:
            dt = float(np.median(pos_diffs))

    out = {
        "q": q,
        "dq": dq,
        "tau": tau,
        "dt": dt,
        "traj_type": "hardware_static",
    }
    if has_dir and len(dir_rows) == len(q_rows):
        out["friction_sign"] = np.asarray(dir_rows, dtype=np.float64)
    return out


def gravity_params_from_model(model: pin.Model) -> np.ndarray:
    """提取模型静态重力名义惯性参数 [m, m*cx, m*cy, m*cz] * nv。"""
    params: list[float] = []
    for j in range(1, model.njoints):
        inert = model.inertias[j]
        m = float(inert.mass)
        mc = m * np.asarray(inert.lever, dtype=np.float64).reshape(3)
        params.extend([m, float(mc[0]), float(mc[1]), float(mc[2])])
    return np.asarray(params, dtype=np.float64)


def build_static_Y(
    model: pin.Model,
    data: pin.Data,
    q: np.ndarray,
    dq: np.ndarray,
    K_coulomb: float = 300.0,
) -> np.ndarray:
    """构建静态辨识回归矩阵 Y = [Y_g, Y_f]，形状 (N*nv, 4*nv + nv)。"""
    n_samples, nv = q.shape
    zeros = np.zeros(nv, dtype=np.float64)
    static_cols = [10 * i + j for i in range(nv) for j in range(4)]
    n_g = len(static_cols)

    Y = np.zeros((n_samples * nv, n_g + nv), dtype=np.float64)
    for k in range(n_samples):
        Y_full = pin.computeJointTorqueRegressor(model, data, q[k], zeros, zeros)
        r0 = k * nv
        Y[r0 : r0 + nv, :n_g] = Y_full[:, static_cols]
        Y[r0 : r0 + nv, n_g:] = np.diag(np.tanh(K_coulomb * dq[k]))
    return Y


def _cpqr_mgs(A: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """纯 NumPy 列主元改进 Gram-Schmidt QR 分解（零 BLAS 线程依赖，数值稳定）。"""
    M = np.asarray(A, dtype=np.float64).copy()
    m, n = M.shape
    k = min(m, n)
    Q = np.zeros((m, k), dtype=np.float64)
    R = np.zeros((k, n), dtype=np.float64)
    piv = np.arange(n, dtype=int)

    for j in range(k):
        # 列主元选择：找剩余列中 L2 范数最大的列
        col_norms_sq = np.einsum("ij,ij->j", M[:, j:], M[:, j:])
        p = j + int(np.argmax(col_norms_sq))
        if p != j:
            M[:, [j, p]] = M[:, [p, j]]
            R[:, [j, p]] = R[:, [p, j]]
            piv[[j, p]] = piv[[p, j]]

        v = M[:, j].copy()
        # 两次正交化（DGKS 再正交化，保证高精度）
        for _ in range(2):
            for i in range(j):
                qi = Q[:, i]
                proj = float(np.einsum("i,i->", qi, v))
                R[i, j] += proj
                v -= proj * qi

        rjj = float(np.sqrt(np.einsum("i,i->", v, v)))
        R[j, j] = rjj
        if rjj > 1e-15:
            q = v / rjj
            Q[:, j] = q
            if j + 1 < n:
                dots = np.einsum("i,ij->j", q, M[:, j + 1 :])
                R[j, j + 1 :] = dots
                M[:, j + 1 :] -= np.outer(q, dots)
    return Q, R, piv


def select_base_columns(Yg: np.ndarray, tol: float = 1e-8) -> tuple[np.ndarray, int, np.ndarray]:
    """列主元 QR 分解（CPQR）选取线性独立的重力基参数列索引。"""
    _, R, piv = _cpqr_mgs(Yg)
    diag = np.abs(np.diag(R))
    if diag.size == 0 or diag[0] <= 0.0:
        return np.array([], dtype=int), 0, diag
    rank = int(np.sum(diag > tol * diag[0]))
    idx_g = np.asarray(piv[:rank], dtype=int)
    return idx_g, rank, diag


def _solve_ols(A: np.ndarray, b: np.ndarray) -> np.ndarray:
    """通过列主元 QR + 回代求解最小二乘 min ||A x - b||_2。"""
    Q, R, piv = _cpqr_mgs(A)
    n = A.shape[1]
    diag = np.abs(np.diag(R))
    if diag.size == 0 or diag[0] <= 0.0:
        return np.zeros(n, dtype=np.float64)
    rank = int(np.sum(diag > 1e-12 * diag[0]))
    rhs = np.einsum("ij,i->j", Q[:, :rank], b)
    y = np.zeros(n, dtype=np.float64)
    for i in range(rank - 1, -1, -1):
        s = float(rhs[i] - np.einsum("j,j->", R[i, i + 1 : rank], y[i + 1 : rank]))
        y[i] = s / R[i, i]
    x = np.zeros(n, dtype=np.float64)
    x[piv] = y
    return x


def irls_huber(
    A: np.ndarray, b: np.ndarray, *, max_iter: int = 30, c: float = 1.345, tol: float = 1e-7
) -> tuple[np.ndarray, np.ndarray]:
    """Huber 迭代重加权最小二乘（IRLS）。"""
    x = _solve_ols(A, b)
    w = np.ones(len(b), dtype=np.float64)
    for _ in range(max_iter):
        r = b - np.einsum("ij,j->i", A, x)
        mad = float(np.median(np.abs(r - np.median(r))))
        scale = max(1.4826 * mad, 1e-6)
        u = np.abs(r) / (c * scale)
        w = np.where(u <= 1.0, 1.0, 1.0 / np.maximum(u, 1e-12))
        sw = np.sqrt(w)
        x_new = _solve_ols(A * sw[:, None], b * sw)
        diff = x_new - x
        if float(np.sqrt(np.einsum("i,i->", diff, diff))) <= tol * (1.0 + float(np.sqrt(np.einsum("i,i->", x, x)))):
            x = x_new
            break
        x = x_new
    return x, w


def robust_wls(
    A: np.ndarray, b: np.ndarray, *, nv: int = 6, k_mad: float = 3.5, max_iter: int = 5
) -> tuple[np.ndarray, dict]:
    """鲁棒加权最小二乘：Huber 初值 + 逐关节 MAD 离群剔除 + 方差倒数加权。"""
    x, _ = irls_huber(A, b)
    n_samples = len(b) // nv
    rejected_mask = np.zeros((n_samples, nv), dtype=bool)

    for _ in range(max_iter):
        resid = (b - np.einsum("ij,j->i", A, x)).reshape(n_samples, nv)
        sigma = np.zeros(nv, dtype=np.float64)
        for j in range(nv):
            rj = resid[:, j]
            med = float(np.median(rj))
            mad = float(np.median(np.abs(rj - med)))
            sigma[j] = max(1.4826 * mad, 1e-4)
            rejected_mask[:, j] = np.abs(rj - med) > (k_mad * sigma[j])

        inlier = ~rejected_mask
        # 若某关节全被误判剔除，保留全部样本
        for j in range(nv):
            if int(inlier[:, j].sum()) < max(4, n_samples // 5):
                inlier[:, j] = True
                rejected_mask[:, j] = False

        weights = np.where(inlier, 1.0 / np.maximum(sigma[None, :], 1e-4), 0.0).reshape(-1)
        sw = np.sqrt(weights)
        x_new = _solve_ols(A * sw[:, None], b * sw)
        diff = x_new - x
        if float(np.sqrt(np.einsum("i,i->", diff, diff))) <= 1e-7 * (1.0 + float(np.sqrt(np.einsum("i,i->", x, x)))):
            x = x_new
            break
        x = x_new

    sample_rejected = np.any(rejected_mask, axis=1)
    info = {
        "n_rejected": int(sample_rejected.sum()),
        "n_rejected_per_joint": rejected_mask.sum(axis=0).astype(int),
        "rejected_mask": sample_rejected,
    }
    return x, info


def save_validation_plot(
    t: np.ndarray,
    tau: np.ndarray,
    tau_hat: np.ndarray,
    resid: np.ndarray,
    outlier_mask: np.ndarray,
    method: str,
    fig_path: str | Path,
    *,
    names: list[str] | None = None,
    rmse: float | None = None,
    rmse_per_joint: np.ndarray | None = None,
) -> Path:
    """使用 PySide6 原生 QPainter 绘制高清静力学辨识验证图（实测 vs 预测 + 残差），零 matplotlib 依赖。"""
    from fluentpy.qt import QtCore, QtGui

    out_file = Path(fig_path)
    out_file.parent.mkdir(parents=True, exist_ok=True)

    nv = tau.shape[1]
    active = [
        j for j in range(nv)
        if max(float(np.abs(tau[:, j]).max()), float(np.abs(tau_hat[:, j]).max())) > 1e-9
    ]
    if not active:
        active = list(range(nv))
    nrow = len(active)

    img_w = 1360
    header_h = 56
    row_h = 185
    footer_h = 34
    img_h = header_h + nrow * row_h + footer_h

    img = QtGui.QImage(img_w, img_h, QtGui.QImage.Format.Format_ARGB32)
    img.fill(QtGui.QColor("#FFFFFF"))

    p = QtGui.QPainter(img)
    p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing, True)
    p.setRenderHint(QtGui.QPainter.RenderHint.TextAntialiasing, True)

    title_font = QtGui.QFont("Microsoft YaHei UI", 12, QtGui.QFont.Weight.Bold)
    sub_font = QtGui.QFont("Consolas", 9)
    label_font = QtGui.QFont("Consolas", 8)

    # 顶栏标题与图例
    p.setFont(title_font)
    p.setPen(QtGui.QColor("#1F2937"))
    rmse_txt = f"  |  Total RMSE = {rmse:.4f} N·m" if rmse is not None else ""
    p.drawText(
        QtCore.QRectF(24, 10, img_w - 48, 32),
        QtCore.Qt.AlignmentFlag.AlignLeft | QtCore.Qt.AlignmentFlag.AlignVCenter,
        f"Static Identification ({method}) — Measured vs Predicted & Residual{rmse_txt}",
    )

    # 图例
    p.setFont(sub_font)
    legend_x = img_w - 310
    p.setPen(QtGui.QPen(QtGui.QColor("#1F77B4"), 2.4))
    p.drawLine(legend_x, 26, legend_x + 24, 26)
    p.setPen(QtGui.QColor("#1F2937"))
    p.drawText(legend_x + 30, 30, "meas")

    dash_pen = QtGui.QPen(QtGui.QColor("#FF7F0E"), 2.0, QtCore.Qt.PenStyle.DashLine)
    p.setPen(dash_pen)
    p.drawLine(legend_x + 86, 26, legend_x + 110, 26)
    p.setPen(QtGui.QColor("#1F2937"))
    p.drawText(legend_x + 116, 30, "pred")

    p.setBrush(QtGui.QColor("#D62728"))
    p.setPen(QtCore.Qt.PenStyle.NoPen)
    p.drawEllipse(QtCore.QPointF(legend_x + 178, 26), 4.0, 4.0)
    p.setPen(QtGui.QColor("#1F2937"))
    p.drawText(legend_x + 188, 30, "outlier")

    t_min = float(t[0]) if len(t) > 0 else 0.0
    t_max = float(t[-1]) if len(t) > 1 and float(t[-1]) > t_min else t_min + 1.0

    left_x0, left_w = 88.0, 560.0
    right_x0, right_w = 738.0, 580.0

    def _draw_series_box(
        rect: QtCore.QRectF,
        y_series: list[tuple[np.ndarray, QtGui.QPen]],
        y_lim: float,
        title: str,
        scatter_mask: np.ndarray | None = None,
        scatter_y: np.ndarray | None = None,
    ) -> None:
        # 面板底色与边框
        p.setBrush(QtGui.QColor("#FAFAFC"))
        p.setPen(QtGui.QPen(QtGui.QColor("#D1D5DB"), 1.0))
        p.drawRect(rect)

        # 水平网格线 (-y_lim, 0, +y_lim)
        grid_pen = QtGui.QPen(QtGui.QColor("#E5E7EB"), 1.0, QtCore.Qt.PenStyle.DotLine)
        zero_pen = QtGui.QPen(QtGui.QColor("#CBD5E1"), 1.0)
        mid_y = rect.top() + rect.height() * 0.5
        p.setPen(zero_pen)
        p.drawLine(QtCore.QPointF(rect.left(), mid_y), QtCore.QPointF(rect.right(), mid_y))
        for frac in (0.25, 0.75):
            gy = rect.top() + rect.height() * frac
            p.setPen(grid_pen)
            p.drawLine(QtCore.QPointF(rect.left(), gy), QtCore.QPointF(rect.right(), gy))

        # Y 轴刻度文字
        p.setFont(label_font)
        p.setPen(QtGui.QColor("#4B5563"))
        p.drawText(
            QtCore.QRectF(rect.left() - 68, rect.top() - 6, 62, 16),
            QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter,
            f"{+y_lim:+.2f}",
        )
        p.drawText(
            QtCore.QRectF(rect.left() - 68, mid_y - 8, 62, 16),
            QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter,
            "0.00",
        )
        p.drawText(
            QtCore.QRectF(rect.left() - 68, rect.bottom() - 10, 62, 16),
            QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter,
            f"{-y_lim:+.2f}",
        )

        # 子图左上标题
        p.setFont(sub_font)
        p.setPen(QtGui.QColor("#111827"))
        p.drawText(
            QtCore.QRectF(rect.left() + 6, rect.top() - 20, rect.width() - 12, 18),
            QtCore.Qt.AlignmentFlag.AlignLeft | QtCore.Qt.AlignmentFlag.AlignVCenter,
            title,
        )

        # 曲线绘制
        n_pts = len(t)
        if n_pts >= 2:
            xs = rect.left() + (t - t_min) / (t_max - t_min) * rect.width()
            for vals, pen in y_series:
                path = QtGui.QPainterPath()
                ys = mid_y - np.clip(vals / y_lim, -1.0, 1.0) * (rect.height() * 0.46)
                path.moveTo(float(xs[0]), float(ys[0]))
                for idx_pt in range(1, n_pts):
                    path.lineTo(float(xs[idx_pt]), float(ys[idx_pt]))
                p.setPen(pen)
                p.setBrush(QtCore.Qt.BrushStyle.NoBrush)
                p.drawPath(path)

            if scatter_mask is not None and scatter_y is not None and np.any(scatter_mask):
                p.setBrush(QtGui.QColor("#D62728"))
                p.setPen(QtCore.Qt.PenStyle.NoPen)
                ys_out = mid_y - np.clip(scatter_y / y_lim, -1.0, 1.0) * (rect.height() * 0.46)
                for idx_pt in np.where(scatter_mask)[0]:
                    p.drawEllipse(QtCore.QPointF(float(xs[idx_pt]), float(ys_out[idx_pt])), 3.2, 3.2)

    pen_meas = QtGui.QPen(QtGui.QColor("#1F77B4"), 1.9)
    pen_pred = QtGui.QPen(QtGui.QColor("#FF7F0E"), 1.6, QtCore.Qt.PenStyle.DashLine)
    pen_res = QtGui.QPen(QtGui.QColor("#2563EB"), 1.4)

    for row, j in enumerate(active):
        label = names[j] if names is not None and j < len(names) else f"joint{j + 1}"
        y_top = header_h + row * row_h + 24.0
        box_h = row_h - 38.0

        scale_t = max(
            float(np.abs(tau[:, j]).max()),
            float(np.abs(tau_hat[:, j]).max()),
            0.05,
        ) * 1.08
        scale_r = max(float(np.abs(resid[:, j]).max()), 0.02) * 1.15

        rj_txt = (
            f" (RMSE={float(rmse_per_joint[j]):.4f} N·m)"
            if rmse_per_joint is not None and j < len(rmse_per_joint)
            else ""
        )
        _draw_series_box(
            QtCore.QRectF(left_x0, y_top, left_w, box_h),
            [(tau[:, j], pen_meas), (tau_hat[:, j], pen_pred)],
            scale_t,
            f"{label}  τ [N·m]{rj_txt}",
            scatter_mask=outlier_mask,
            scatter_y=tau[:, j],
        )
        _draw_series_box(
            QtCore.QRectF(right_x0, y_top, right_w, box_h),
            [(resid[:, j], pen_res)],
            scale_r,
            f"{label}  residual [N·m]",
        )

    # 底部 X 轴标签
    p.setFont(sub_font)
    p.setPen(QtGui.QColor("#4B5563"))
    p.drawText(
        QtCore.QRectF(left_x0, img_h - footer_h + 4, left_w, 22),
        QtCore.Qt.AlignmentFlag.AlignCenter,
        f"sample index / time ({len(t)} poses)",
    )
    p.drawText(
        QtCore.QRectF(right_x0, img_h - footer_h + 4, right_w, 22),
        QtCore.Qt.AlignmentFlag.AlignCenter,
        f"sample index / time ({len(t)} poses)",
    )
    p.end()

    if not img.save(str(out_file), "PNG"):
        raise RuntimeError(f"Failed to save validation chart PNG: {out_file}")
    return out_file


def run_static_identification(
    arm_type: str,
    csv_path: str | Path,
    urdf_path: str | Path,
    out_dir: str | Path,
    *,
    method: str = "robust_wls",
    k_coulomb: float = 300.0,
    use_offset: bool = True,
    use_row_scale: bool = True,
    joint_weights: list[float] | None = None,
    on_log: Callable[[str], None] | None = None,
) -> dict:
    """执行完整静力学参数辨识，输出带时间戳的 .npz 与验证图表 .png（不覆盖旧文件）。"""
    log = on_log if callable(on_log) else (lambda _m: None)
    arm_key = get_arm_spec(arm_type).key
    data_file = Path(csv_path)
    out_root = Path(out_dir)
    out_root.mkdir(parents=True, exist_ok=True)

    model, data, names = _build_reduced_model(urdf_path)
    nv = model.nv
    log(f"[IDENTIFY] Model={arm_key.upper()}, URDF={Path(urdf_path).name}, nv={nv}")

    ds = load_static_csv(data_file)
    q = np.asarray(ds["q"], dtype=np.float64)
    dq = np.asarray(ds["dq"], dtype=np.float64)
    tau = np.asarray(ds["tau"], dtype=np.float64)
    if q.shape[1] != nv or tau.shape[1] != nv:
        raise ValueError(f"Joint count mismatch: csv={q.shape[1]} != model nv={nv}")
    t = np.arange(q.shape[0], dtype=np.float64) * float(ds["dt"])
    log(f"[IDENTIFY] Loaded {data_file.name}: {len(t)} raw rows")

    # 双向采集：成对平均抵消静摩擦，并估算各关节静摩擦幅值
    signs = ds.get("friction_sign")
    f_c_static = np.zeros(nv, dtype=np.float64)
    if signs is not None and len(q) >= 2 and len(q) % 2 == 0:
        signs = np.asarray(signs, dtype=np.float64)
        pos_ok = np.all(np.abs(q[0::2] - q[1::2]) < PAIR_TOL, axis=1)
        dir_ok = np.all(signs[0::2] == -signs[1::2], axis=1)
        pairs_ok = pos_ok & dir_ok
        n_bad = int((~pairs_ok).sum())
        if pairs_ok.any():
            f_c_static = np.median(np.abs(0.5 * (tau[0::2] - tau[1::2])), axis=0)
        if pairs_ok.all():
            q = 0.5 * (q[0::2] + q[1::2])
            tau = 0.5 * (tau[0::2] + tau[1::2])
            dq = 0.5 * (dq[0::2] + dq[1::2])
            t = 0.5 * (t[0::2] + t[1::2])
            log(f"[IDENTIFY] Bidirectional pair average: {len(q) * 2} -> {len(q)} poses")
        else:
            log(f"[IDENTIFY][WARN] {n_bad}/{len(pairs_ok)} pairs mismatched; skipping pair average")
        log(f"[IDENTIFY] f_c_static (N·m): {np.round(f_c_static, 3).tolist()}")

    pi_g_true = gravity_params_from_model(model)
    n_g = pi_g_true.size

    Y = build_static_Y(model, data, q, dq, K_coulomb=k_coulomb)
    Yg = Y[:, :n_g]
    Yf = Y[:, n_g:]

    idx_g, rank_g, _diag = select_base_columns(Yg)
    log(f"[IDENTIFY] Gravity columns {n_g} -> {len(idx_g)} base params (rank={rank_g})")

    f_norms = np.array([float(np.sqrt(np.einsum("i,i->", Yf[:, j], Yf[:, j]))) for j in range(nv)])
    idx_f = np.where(f_norms > FRICTION_EXCITE_TOL)[0]

    n_poses = len(q)
    B = np.tile(np.eye(nv), (n_poses, 1)) if use_offset else np.zeros((n_poses * nv, 0))
    blocks = [Y[:, idx_g]]
    if idx_f.size:
        blocks.append(Yf[:, idx_f])
    if use_offset:
        blocks.append(B)
    Yb = np.hstack(blocks) if len(blocks) > 1 else blocks[0]
    pi_true_b = np.concatenate([pi_g_true[idx_g], np.zeros(Yb.shape[1] - len(idx_g))])

    tau_flat = tau.reshape(-1)
    jw = (
        np.asarray(joint_weights, dtype=np.float64)
        if joint_weights is not None
        else np.ones(nv, dtype=np.float64)
    )
    S_j = np.maximum(np.ptp(tau, axis=0), 0.2)
    joint_factor = jw if not use_row_scale else jw / S_j
    row_scale = np.tile(joint_factor, n_poses)
    Yb_s = Yb * row_scale[:, None]
    tau_s = tau_flat * row_scale

    outlier_mask = np.zeros(n_poses, dtype=bool)
    n_rejected = 0
    if method == "ols":
        pi_hat = _solve_ols(Yb_s, tau_s)
    elif method == "huber":
        pi_hat, _ = irls_huber(Yb_s, tau_s)
    else:
        pi_hat, info = robust_wls(Yb_s, tau_s, nv=nv)
        outlier_mask = np.asarray(info.get("rejected_mask", outlier_mask), dtype=bool)
        n_rejected = int(info.get("n_rejected", 0))

    tau_hat_flat = np.einsum("ij,j->i", Yb, pi_hat)
    resid = (tau_flat - tau_hat_flat).reshape(-1, nv)
    rmse = float(np.sqrt(np.mean(resid ** 2)))
    rmse_per_joint = np.sqrt(np.mean(resid ** 2, axis=0))
    inlier = ~outlier_mask
    rmse_in = float(np.sqrt(np.mean(resid[inlier] ** 2))) if inlier.any() else rmse

    log(f"[IDENTIFY] Method={method} | RMSE={rmse:.4f} N·m | Inlier RMSE={rmse_in:.4f} N·m | Rejected={n_rejected}/{n_poses}")
    log(
        "[IDENTIFY] Per-joint RMSE (N·m): "
        + ", ".join(f"J{j + 1}={rmse_per_joint[j]:.4f}" for j in range(nv))
    )

    at = len(idx_g) + idx_f.size
    offset = pi_hat[at : at + nv] if use_offset else np.zeros(nv, dtype=np.float64)

    # 只保留“默认”和“最新 1 份带时间戳”：新结果写入 <model>_static_latest_YYYYMMDD_HHMMSS.npz/.png 并清理旧 latest
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    stem = f"{arm_key}_static_latest_{stamp}"
    npz_path = out_root / f"{stem}.npz"
    png_path = out_root / f"{stem}.png"
    tmp_png = out_root / f"{stem}.png.tmp"
    tmp_npz = out_root / f"{stem}.npz.tmp"

    save_validation_plot(
        t,
        tau,
        tau_hat_flat.reshape(-1, nv),
        resid,
        outlier_mask,
        method,
        tmp_png,
        names=names,
        rmse=rmse,
        rmse_per_joint=rmse_per_joint,
    )
    os.replace(tmp_png, png_path)
    log(f"[IDENTIFY] Saved validation chart -> {png_path.name}")

    with open(tmp_npz, "wb") as f_npz:
        np.savez(
            f_npz,
            pi_hat=pi_hat,
            pi_true_b=pi_true_b,
            idx_g=idx_g,
            idx_f=idx_f,
            param_mode=np.array("base"),
            f_c_static=f_c_static,
            has_offset=np.array(use_offset),
            offset=offset,
            joint_weights=jw,
            rmse=rmse,
            rmse_in=rmse_in,
            rmse_per_joint=rmse_per_joint,
            joint_names=np.array(names),
            data_source=np.array(ds["traj_type"]),
            created_at=np.array(datetime.now().strftime("%Y-%m-%d %H:%M:%S")),
        )
    os.replace(tmp_npz, npz_path)
    _cleanup_old_latest_id_files(out_root, arm_key, keep_npz=npz_path, keep_png=png_path)
    log(f"[IDENTIFY] Saved latest static parameters -> {npz_path.name} (default untouched)")

    return {
        "arm_type": arm_key,
        "method": method,
        "csv_path": str(data_file),
        "npz_path": str(npz_path),
        "png_path": str(png_path),
        "rmse": rmse,
        "rmse_in": rmse_in,
        "rmse_per_joint": rmse_per_joint.tolist(),
        "n_poses": n_poses,
        "n_rejected": n_rejected,
    }


def _cleanup_old_latest_id_files(
    out_root: Path, arm_key: str, *, keep_npz: Path, keep_png: Path | None
) -> None:
    """清理旧的 *_static_latest* 辨识结果，只保留自带默认与最新 1 份带时间戳的结果。"""
    keep_set = {keep_npz.resolve()}
    if keep_png is not None:
        keep_set.add(keep_png.resolve())
    for ext in (".npz", ".png"):
        for p in out_root.glob(f"{arm_key}_static_latest*{ext}"):
            if p.resolve() not in keep_set:
                try:
                    p.unlink()
                except OSError:
                    pass


def format_file_timestamp(path: str | Path | None) -> str:
    """格式化文件的可读时间戳（优先从文件名 _YYYYMMDD_HHMMSS 解析，否则读取 mtime）。"""
    if path is None:
        return ""
    p = Path(path)
    parts = p.stem.split("_")
    if len(parts) >= 2 and len(parts[-2]) == 8 and len(parts[-1]) == 6 and parts[-2].isdigit() and parts[-1].isdigit():
        try:
            dt = datetime.strptime(f"{parts[-2]}_{parts[-1]}", "%Y%m%d_%H%M%S")
            return dt.strftime("%Y-%m-%d %H:%M:%S")
        except ValueError:
            pass
    if p.exists():
        try:
            return datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d %H:%M:%S")
        except OSError:
            return ""
    return ""


def resolve_active_static_paths(arm_type: str) -> tuple[Path, Path]:
    """解析自带默认静力学参数 .npz 与配套 .png 路径（永远保留原始默认文件，不被覆盖）。"""
    spec = get_arm_spec(arm_type)
    r_npz = resource_path(spec.gravity_npz)
    r_png = r_npz.with_suffix(".png")
    return r_npz, r_png


def resolve_applied_static_paths(arm_type: str) -> tuple[Path | None, Path | None]:
    """解析最新带时间戳的静力学辨识结果路径 (*_static_latest_*.npz/.png)，与默认文件并存。"""
    spec = get_arm_spec(arm_type)
    base_dir = writable_path(spec.gravity_npz).parent
    if not base_dir.exists():
        return None, None
    candidates = sorted(
        base_dir.glob(f"{spec.key}_static_latest*.npz"),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    if not candidates:
        return None, None
    latest_npz = candidates[0]
    latest_png = latest_npz.with_suffix(".png")
    return latest_npz, (latest_png if latest_png.exists() else None)


def find_latest_collected_csv(arm_type: str) -> Path | None:
    """查找当前型号最新的采集 CSV (*_joint_angles_latest_*.csv)。"""
    spec = get_arm_spec(arm_type)
    default_csv = Path(spec.static_out_csv)
    pattern = f"{default_csv.stem}_latest*{default_csv.suffix}"
    candidates: list[Path] = []
    for base_fn in (writable_path, resource_path):
        d = base_fn(default_csv).parent
        if not d.exists():
            continue
        for p in d.glob(pattern):
            try:
                if p.exists() and _csv_has_data_rows(p):
                    candidates.append(p)
            except OSError:
                continue
    if not candidates:
        return None
    candidates.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    return candidates[0]


def _csv_has_data_rows(p: Path) -> bool:
    try:
        with open(p, "r", encoding="utf-8", newline="") as f:
            reader = csv.reader(f)
            next(reader, None)  # header
            return next(reader, None) is not None
    except Exception:
        return False


def find_latest_new_csv(
    arm_type: str,
    *,
    session_csv: Path | None = None,
) -> Path | None:
    """检查是否存在可用于新辨识的采集 CSV（*_joint_angles_latest_*.csv）：

    1. 若本次会话已采集到有效 CSV，直接返回；
    2. 否则检查最新采集 CSV 是否存在且修改时间晚于默认/最新辨识 .npz。
    """
    if session_csv is not None and session_csv.exists() and _csv_has_data_rows(session_csv):
        return session_csv

    default_npz, _ = resolve_active_static_paths(arm_type)
    latest_npz, _ = resolve_applied_static_paths(arm_type)
    ref_mtime = default_npz.stat().st_mtime if default_npz.exists() else 0.0
    if latest_npz is not None and latest_npz.exists():
        ref_mtime = max(ref_mtime, latest_npz.stat().st_mtime)

    latest_csv = find_latest_collected_csv(arm_type)
    if latest_csv is not None:
        try:
            if latest_csv.stat().st_mtime > ref_mtime + 1e-3:
                return latest_csv
        except OSError:
            pass
    return None


def apply_static_result(
    arm_type: str, src_npz: str | Path, src_png: str | Path | None = None
) -> tuple[Path, Path]:
    """确认最新辨识结果文件已就绪（保留带时间戳文件名，绝不覆盖自带默认 .npz）。"""
    src_p = Path(src_npz)
    png_p = Path(src_png) if src_png is not None else src_p.with_suffix(".png")
    return src_p, png_p
