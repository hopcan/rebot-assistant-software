from __future__ import annotations

import csv
from datetime import datetime
import os
from pathlib import Path
import time
from typing import Callable

import numpy as np

NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
TAU_NAMES = ["t_joint1", "t_joint2", "t_joint3", "t_joint4", "t_joint5", "t_joint6"]
DIR_NAMES = [f"dir_{n}" for n in NAMES]

DELTA = 0.10         # 双向采集的预偏移量 (rad)
MARGIN = 0.06        # 预偏移位形距实机限位的余量 (rad)
MIN_OFF = 0.03       # 预偏移有效下限 (rad)
MAX_POSES = 100      # 均匀抽样上限（0 表示采全部）
N_FRAMES = 50        # 稳定后采样帧数（50 * 0.02s = 1.0s）

V_TOL = 0.02         # DM 目标点判稳速度阈值 (rad/s)
POS_TOL = 0.02       # DM POS_VEL 目标点判稳位置误差阈值 (rad)
MIT_POS_TOL = 0.35   # MIT 模式允许重力下垂的防卡死位置容差 (rad)
RS_V_TOL = 0.08      # RS 目标点判稳速度阈值 (rad/s)
RS_PRE_V_TOL = 0.15  # RS 预偏移点粗判稳速度阈值 (rad/s)
RS_STEP_TOL = 0.003  # RS 相邻轮询位置变化阈值 (rad / 0.05s)
N_STILL = 4          # 目标点连续静止次数
PRE_V_TOL = 0.10     # DM 预偏移点粗判稳速度阈值 (rad/s)
PRE_POS_TOL = 0.05   # DM 预偏移点粗判稳位置误差阈值 (rad)
PRE_N_STILL = 2      # 预偏移点连续满足次数
POLL_DT = 0.05       # 判稳轮询间隔 (s)

# MIT 模式五次多项式中间插值参数（缓起缓停）
INTERP_DT = 0.02
INTERP_VMAX = 0.4
INTERP_AMAX = 0.8
QUINTIC_VMAX = 1.875
QUINTIC_AMAX = 5.773502691896258


def _has_mit_joint(handle) -> bool:
    return any(handle.motors[i + 1].use_mode == "MIT" for i in range(6))


def _current_q6(handle) -> np.ndarray:
    return np.array([handle.motors[i + 1].state.pos for i in range(6)], dtype=float)


def _send_q(handle, q6, qd6=None, on_step: Callable[[list[float]], None] | None = None) -> None:
    pos = [*[float(v) for v in q6[:6]], 0.0]
    vel = [*[float(v) for v in qd6[:6]], 0.0] if qd6 is not None else [0.0] * 7
    handle.move_to_joint_positions(positions=pos, velocity=vel)
    if callable(on_step):
        on_step(handle.return_joints_last_pos())


def _check_pause_and_interrupt(
    wait_if_paused: Callable[[], tuple[bool, float]] | None,
    should_interrupt: Callable[[], bool] | None,
) -> tuple[bool, float]:
    """检查暂停与结束信号，返回 (是否中断结束, 暂停耗时秒)。"""
    paused_dt = 0.0
    if callable(wait_if_paused):
        interrupted, paused_dt = wait_if_paused()
        if interrupted:
            return True, paused_dt
    if callable(should_interrupt) and should_interrupt():
        return True, paused_dt
    return False, paused_dt


def _sleep_interruptible(
    duration: float,
    wait_if_paused: Callable[[], tuple[bool, float]] | None,
    should_interrupt: Callable[[], bool] | None,
) -> tuple[bool, float]:
    """可响应暂停/结束的短睡眠，返回 (是否中断结束, 暂停耗时秒)。"""
    target_t = time.perf_counter() + max(0.0, duration)
    total_paused = 0.0
    while True:
        interrupted, paused_dt = _check_pause_and_interrupt(wait_if_paused, should_interrupt)
        if paused_dt > 0.0:
            total_paused += paused_dt
            target_t += paused_dt
        if interrupted:
            return True, total_paused
        remain = target_t - time.perf_counter()
        if remain <= 0.0:
            return False, total_paused
        time.sleep(min(remain, 0.01))


def move_interp(
    handle,
    q_start,
    q_end,
    *,
    vmax: float = INTERP_VMAX,
    amax: float = INTERP_AMAX,
    dt: float = INTERP_DT,
    min_t: float = 0.4,
    wait_if_paused: Callable[[], tuple[bool, float]] | None = None,
    should_interrupt: Callable[[], bool] | None = None,
    on_step: Callable[[list[float]], None] | None = None,
) -> bool:
    """五次多项式中间插值从 q_start 平滑过渡到 q_end。

    若中途被暂停并恢复，自动以当前真实关节角为新起点重新生成五次多项式（起止速度/加速度均为 0），
    确保位置和速度均无任何突变。
    """
    q0 = np.asarray(q_start, dtype=float).copy()
    q1 = np.asarray(q_end, dtype=float).copy()
    cur_min_t = float(min_t)

    while True:
        dq_span = q1 - q0
        delta = float(np.abs(dq_span).max())
        if delta < 1e-6:
            interrupted, _ = _check_pause_and_interrupt(wait_if_paused, should_interrupt)
            if interrupted:
                return False
            _send_q(handle, q1, on_step=on_step)
            return True

        T = max(
            cur_min_t,
            QUINTIC_VMAX * delta / max(vmax, 1e-3),
            float(np.sqrt(QUINTIC_AMAX * delta / max(amax, 1e-3))),
        )
        n_steps = max(2, int(np.ceil(T / dt)))
        t0 = time.perf_counter()
        replan = False
        last_cmd = q0.copy()

        for step in range(1, n_steps + 1):
            interrupted, paused_dt = _check_pause_and_interrupt(wait_if_paused, should_interrupt)
            if interrupted:
                return False
            if paused_dt > 0.0:
                # 暂停恢复后从上次保持的指令位姿重新起一段五次多项式，既无速度突变也不丢重力托举偏差
                q0 = last_cmd.copy()
                cur_min_t = 0.4
                replan = True
                break

            s = step / n_steps
            s2 = s * s
            s3 = s2 * s
            scale = 10.0 * s3 - 15.0 * s3 * s + 6.0 * s3 * s2
            dscale = (30.0 * s2 - 60.0 * s3 + 30.0 * s3 * s) / T
            last_cmd = q0 + scale * dq_span
            _send_q(handle, last_cmd, dscale * dq_span, on_step=on_step)

            remain = (t0 + step * dt) - time.perf_counter()
            if remain > 0.0:
                interrupted, paused_dt = _sleep_interruptible(
                    remain, wait_if_paused, should_interrupt
                )
                if interrupted:
                    return False
                if paused_dt > 0.0:
                    q0 = last_cmd.copy()
                    cur_min_t = 0.4
                    replan = True
                    break

        if not replan:
            return True


def settle(
    handle,
    pos,
    *,
    timeout: float = 8.0,
    pos_tol: float = POS_TOL,
    v_tol: float = V_TOL,
    n_still: int = N_STILL,
    poll_dt: float = POLL_DT,
    step_tol: float | None = None,
    wait_if_paused: Callable[[], tuple[bool, float]] | None = None,
    should_interrupt: Callable[[], bool] | None = None,
    on_step: Callable[[list[float]], None] | None = None,
    on_log: Callable[[str], None] | None = None,
) -> tuple[bool, bool]:
    """持续发指令等待稳定；返回 (是否稳定到位, 是否被中断结束)。"""
    target = np.asarray(pos[:6], dtype=float)
    start = time.perf_counter()
    n = 0
    q_prev = None
    last_dq = np.zeros(6)
    last_err = np.zeros(6)
    last_step = 0.0

    while True:
        interrupted, paused_dt = _check_pause_and_interrupt(wait_if_paused, should_interrupt)
        if paused_dt > 0.0:
            start += paused_dt
            n = 0
            q_prev = None
        if interrupted:
            return False, True

        if time.perf_counter() - start > timeout:
            if callable(on_log):
                msg = (
                    f"[STATIC_ID] settle timeout: max|vel|={np.abs(last_dq).max():.4f}(<{v_tol}), "
                    f"max|err|={np.abs(last_err).max():.4f}(<{pos_tol})"
                )
                if step_tol is not None:
                    msg += f", max|step|={last_step:.4f}(<{step_tol})"
                on_log(msg)
            return False, False

        _send_q(handle, target, on_step=on_step)
        dq = np.array([handle.motors[i + 1].state.vel for i in range(6)], dtype=float)
        q_now = _current_q6(handle)
        err_vec = target - q_now

        step_ok = True
        if step_tol is not None:
            if q_prev is None:
                step_ok = False
                last_step = float("inf")
            else:
                last_step = float(np.abs(q_now - q_prev).max())
                step_ok = last_step < step_tol
        q_prev = q_now
        last_dq = dq
        last_err = err_vec

        ok_now = (
            float(np.abs(dq).max()) < v_tol
            and float(np.abs(err_vec).max()) < pos_tol
            and step_ok
        )
        n = n + 1 if ok_now else 0
        if n >= n_still:
            return True, False

        interrupted, paused_dt = _sleep_interruptible(poll_dt, wait_if_paused, should_interrupt)
        if paused_dt > 0.0:
            start += paused_dt
            n = 0
            q_prev = None
        if interrupted:
            return False, True


def sample(
    handle,
    pos,
    *,
    n: int = N_FRAMES,
    dt: float = 0.02,
    wait_if_paused: Callable[[], tuple[bool, float]] | None = None,
    should_interrupt: Callable[[], bool] | None = None,
    on_step: Callable[[list[float]], None] | None = None,
) -> tuple[str, tuple[np.ndarray, np.ndarray, np.ndarray] | None]:
    """稳定后连续采 n 帧。

    返回:
    - ("ok", (mean_pos, mean_tau, std_tau))
    - ("paused", None)  -> 采样中途发生了暂停，调用方应重新 settle 并重采该组 50 帧
    - ("aborted", None) -> 收到提前结束/急停中断
    """
    target = np.asarray(pos[:6], dtype=float)
    buf_pos, buf_tau = [], []
    for _ in range(n):
        interrupted, paused_dt = _check_pause_and_interrupt(wait_if_paused, should_interrupt)
        if interrupted:
            return "aborted", None
        if paused_dt > 0.0:
            return "paused", None

        _send_q(handle, target, on_step=on_step)

        interrupted, paused_dt = _sleep_interruptible(dt, wait_if_paused, should_interrupt)
        if interrupted:
            return "aborted", None
        if paused_dt > 0.0:
            return "paused", None

        buf_pos.append([handle.motors[i + 1].state.pos for i in range(6)])
        buf_tau.append([handle.motors[i + 1].state.torq for i in range(6)])
    return (
        "ok",
        (
            np.mean(buf_pos, axis=0),
            np.mean(buf_tau, axis=0),
            np.std(buf_tau, axis=0),
        ),
    )


def _build_latest_csv_path(default_path: Path) -> Path:
    """最新采集文件名带时间戳 (*_latest_YYYYMMDD_HHMMSS.csv)，写入成功后自动清理旧的 latest，只保留默认与最新两份。"""
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return default_path.with_name(f"{default_path.stem}_latest_{stamp}{default_path.suffix}")


def _cleanup_old_latest_csvs(default_path: Path, keep_file: Path) -> None:
    pattern = f"{default_path.stem}_latest*{default_path.suffix}"
    for p in default_path.parent.glob(pattern):
        if p.resolve() != keep_file.resolve():
            try:
                p.unlink()
            except OSError:
                pass


def run_static_collection(
    handle,
    arm_type: str,
    plan_path: str | Path,
    out_path: str | Path,
    *,
    max_poses: int = MAX_POSES,
    vmax: float = INTERP_VMAX,
    wait_if_paused: Callable[[], tuple[bool, float]] | None = None,
    should_interrupt: Callable[[], bool] | None = None,
    on_step: Callable[[list[float]], None] | None = None,
    on_log: Callable[[str], None] | None = None,
    on_progress: Callable[[int, int], None] | None = None,
) -> tuple[bool, int, int, bool, Path]:
    """按机械臂型号（dm / rs）执行实机静态双向数据采集。

    - 只要任一关节处于 MIT 模式（包括 MIT 模式下的 DM 与 RS），强制启用五次多项式插值；
    - 仅保留自带默认 CSV 与最新采集 CSV（*_latest.csv）：采集过程写入 .tmp，
      只要采到有效数据对（n_ok > 0）即原子替换为 *_latest.csv，绝不覆盖默认 CSV；
    - 返回: (是否正常完成, 成功写入位姿对数, 总计划位姿数, 是否被提前结束, 实际保存文件路径)
    """
    log = on_log if callable(on_log) else (lambda _m: None)
    plan_file = Path(plan_path)
    default_file = Path(out_path)
    if not plan_file.exists():
        raise FileNotFoundError(f"Static plan CSV not found: {plan_file}")

    d = np.genfromtxt(plan_file, delimiter=",", names=True)
    order = np.atleast_1d(d["order"]).astype(int)
    q = np.column_stack([np.atleast_1d(d[f"q_{name}"]) for name in NAMES])[np.argsort(order)]
    if max_poses and len(q) > max_poses:
        idx_sub = np.linspace(0, len(q) - 1, max_poses, dtype=int)
        q = q[idx_sub]

    total = len(q)
    is_rs = (arm_type.strip().lower() == "rs")
    is_mit = _has_mit_joint(handle)
    use_interp = is_rs or is_mit

    pos_tol = MIT_POS_TOL if (is_rs or is_mit) else POS_TOL
    pre_pos_tol = MIT_POS_TOL if (is_rs or is_mit) else PRE_POS_TOL
    target_v_tol = RS_V_TOL if is_rs else V_TOL
    pre_v_tol = RS_PRE_V_TOL if is_rs else PRE_V_TOL
    target_step_tol = RS_STEP_TOL if is_rs else None

    handle.return_joints_last_pos()
    cur_q = _current_q6(handle)
    first_move = True

    default_file.parent.mkdir(parents=True, exist_ok=True)
    latest_file = _build_latest_csv_path(default_file)
    tmp_file = latest_file.with_suffix(latest_file.suffix + ".tmp")

    log(
        f"[STATIC_ID] Start collection: model={arm_type.upper()}, interp={'ON' if use_interp else 'OFF'}, "
        f"poses={total}, target={latest_file.name}"
    )
    if callable(on_progress):
        on_progress(0, total)

    def goto(target_q, is_first: bool = False, vmax_cap: float | None = None) -> bool:
        nonlocal cur_q
        if use_interp:
            v = vmax if vmax_cap is None else min(vmax, vmax_cap)
            ok_move = move_interp(
                handle,
                cur_q,
                target_q,
                vmax=v,
                min_t=3.0 if is_first else 0.4,
                wait_if_paused=wait_if_paused,
                should_interrupt=should_interrupt,
                on_step=on_step,
            )
            if not ok_move:
                return False
            cur_q = np.asarray(target_q, dtype=float)
            return True

        interrupted, _ = _check_pause_and_interrupt(wait_if_paused, should_interrupt)
        if interrupted:
            return False
        _send_q(handle, target_q, on_step=on_step)
        cur_q = np.asarray(target_q, dtype=float)
        return True

    n_ok = 0
    aborted = False

    with open(tmp_file, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["timestamp"] + NAMES + TAU_NAMES + DIR_NAMES)

        for k, q_pos in enumerate(q):
            interrupted, _ = _check_pause_and_interrupt(wait_if_paused, should_interrupt)
            if interrupted:
                aborted = True
                break

            pair_rows = []
            ok_pair = True
            for s in (+1.0, -1.0):
                interrupted, _ = _check_pause_and_interrupt(wait_if_paused, should_interrupt)
                if interrupted:
                    aborted = True
                    ok_pair = False
                    break

                pre = np.array(q_pos, dtype=float)
                for i in range(6):
                    lo = handle.motors[i + 1].pos_min + MARGIN
                    hi = handle.motors[i + 1].pos_max - MARGIN
                    pre[i] = min(max(q_pos[i] + s * DELTA, lo), hi)

                off = np.asarray(q_pos, dtype=float) - pre
                if np.any(np.sign(off) != -s) or np.any(np.abs(off) < MIN_OFF):
                    log(f"[STATIC_ID] k={k:03d} dir={-s:+.0f} pre-offset clamped by limit, skip pair")
                    ok_pair = False
                    break

                if not goto(pre, is_first=first_move):
                    aborted = True
                    ok_pair = False
                    break
                first_move = False

                settled, interrupted = settle(
                    handle,
                    pre,
                    pos_tol=pre_pos_tol,
                    v_tol=pre_v_tol,
                    n_still=PRE_N_STILL,
                    wait_if_paused=wait_if_paused,
                    should_interrupt=should_interrupt,
                    on_step=on_step,
                    on_log=log,
                )
                if interrupted:
                    aborted = True
                    ok_pair = False
                    break
                if not settled:
                    log(f"[STATIC_ID] k={k:03d} dir={-s:+.0f} pre-offset not settled, skip pair")
                    ok_pair = False
                    break

                # 目标点到位 + 采样循环：若 sample() 中途发生暂停恢复，重新 settle 并重采 50 帧保证数据纯净
                sampled_result = None
                while True:
                    if not goto(q_pos, vmax_cap=0.3):
                        aborted = True
                        ok_pair = False
                        break

                    settled, interrupted = settle(
                        handle,
                        q_pos,
                        pos_tol=pos_tol,
                        v_tol=target_v_tol,
                        step_tol=target_step_tol,
                        wait_if_paused=wait_if_paused,
                        should_interrupt=should_interrupt,
                        on_step=on_step,
                        on_log=log,
                    )
                    if interrupted:
                        aborted = True
                        ok_pair = False
                        break
                    if not settled:
                        log(f"[STATIC_ID] k={k:03d} dir={-s:+.0f} target not settled, skip pair")
                        ok_pair = False
                        break

                    status, payload = sample(
                        handle,
                        q_pos,
                        wait_if_paused=wait_if_paused,
                        should_interrupt=should_interrupt,
                        on_step=on_step,
                    )
                    if status == "aborted":
                        aborted = True
                        ok_pair = False
                        break
                    if status == "paused":
                        log(f"[STATIC_ID] k={k:03d} dir={-s:+.0f} paused during sample, re-settling & re-sampling")
                        continue
                    sampled_result = payload
                    break

                if not ok_pair or sampled_result is None:
                    break

                mean_pos, mean_tau, std_tau = sampled_result
                direction = np.sign(off)
                direction[direction == 0] = 1.0
                pair_rows.append((mean_pos, mean_tau, std_tau, direction))

            if aborted:
                break
            if ok_pair and len(pair_rows) == 2:
                for mean_pos, mean_tau, _std_tau, direction in pair_rows:
                    writer.writerow([time.time(), *mean_pos, *mean_tau, *direction])
                f.flush()
                n_ok += 1
                log(
                    f"[STATIC_ID] k={k + 1:03d}/{total} saved pair | "
                    f"tau_std={np.round(pair_rows[0][2], 3).tolist()} / "
                    f"{np.round(pair_rows[1][2], 3).tolist()}"
                )
            if callable(on_progress):
                on_progress(k + 1, total)

    if n_ok > 0:
        os.replace(tmp_file, latest_file)
        _cleanup_old_latest_csvs(default_file, latest_file)
    elif tmp_file.exists():
        try:
            tmp_file.unlink()
        except Exception:
            pass

    if aborted:
        log(
            f"[STATIC_ID] Collection stopped early ({n_ok}/{total} pairs -> {latest_file.name}), "
            "default CSV untouched, returning to Home..."
        )
        return False, n_ok, total, True, latest_file

    if n_ok > 0:
        log(
            f"[STATIC_ID] Collection finished: {n_ok}/{total} pairs ({2 * n_ok} rows) "
            f"saved to {latest_file.name} (default CSV untouched)"
        )
    else:
        log("[STATIC_ID] Collection finished with 0 valid pairs; existing CSV untouched")

    return True, n_ok, total, False, latest_file
