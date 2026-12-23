from __future__ import annotations

import os
from pathlib import Path
from typing import Callable

import numpy as np
import pinocchio as pin


def make_gravity(
    npz_path: str | Path,
    urdf: str | Path,
    include_bias: bool = True,
) -> Callable[[list[float] | np.ndarray], list[float]]:
    """根据实机辨识的静态重力基参数 (.npz) 构造纯重力前馈计算函数。

    返回函数签名: compute_gravity(q6) -> list[float] (6 关节力矩 Nm)
    公式: tau_g(q) = Y_g(q) @ pi_g (+ offset)
    """
    npz_file = Path(npz_path)
    urdf_file = Path(urdf)
    if not npz_file.exists():
        raise FileNotFoundError(f"找不到重力辨识参数文件: {npz_file}")
    if not urdf_file.exists():
        raise FileNotFoundError(f"找不到 URDF 文件: {urdf_file}")

    raw_model = pin.buildModelFromUrdf(os.fspath(urdf_file))
    if raw_model.nv > 6:
        lock_ids = list(range(7, raw_model.njoints))
        model = pin.buildReducedModel(raw_model, lock_ids, np.zeros(raw_model.nq))
    else:
        model = raw_model
    data = model.createData()
    nv = model.nv
    zeros = np.zeros(nv, dtype=np.float64)
    static_cols = [10 * i + j for i in range(nv) for j in range(4)]

    d = np.load(npz_file, allow_pickle=True)
    idx_g = np.asarray(d["idx_g"], dtype=int).reshape(-1)
    pi_hat = np.asarray(d["pi_hat"], dtype=np.float64).reshape(-1)
    pi_g = pi_hat[: len(idx_g)].copy()

    has_offset = bool(d["has_offset"]) if "has_offset" in d else False
    offset = (
        np.asarray(d["offset"], dtype=np.float64).reshape(nv)
        if (include_bias and has_offset and "offset" in d)
        else np.zeros(nv, dtype=np.float64)
    )

    def _compute(q6) -> list[float]:
        q = np.asarray(q6[:nv], dtype=np.float64)
        Y_full = pin.computeJointTorqueRegressor(model, data, q, zeros, zeros)
        Y_g = Y_full[:, static_cols][:, idx_g]
        tau = Y_g @ pi_g + offset
        return tau.tolist()

    return _compute
