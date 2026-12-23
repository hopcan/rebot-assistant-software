from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import os
import queue
import re
import threading
import time
from typing import Any

import numpy as np
from fluentpy.qt import QtCore, Signal
from motorbridge import Controller

from core.config import get_arm_spec, resource_path, writable_path
from ctrl.gravity_compute import make_gravity
from ctrl.rebotArm_handle import reBotArm_handle
from ctrl.static_collector import MAX_POSES, run_static_collection

_PCAN_RE = re.compile(r"^PCAN_USBBUS(\d+)$", re.IGNORECASE)


class ArmMode(str, Enum):
    """机械臂控制线程统一模式枚举。"""

    IDLE = "idle"
    GRAVITY = "gravity"
    SET_ZERO = "set_zero"
    RETURN_ZERO = "return_zero"
    MOVE_JOINTS = "move_joints"
    EXEC_TRAJ = "exec_traj"
    COLLECT_STATIC = "collect_static"

    @classmethod
    def parse(cls, value: ArmMode | str | None) -> ArmMode:
        """将枚举、标准模式名或旧版 *_mode_on 别名统一解析为 ArmMode。"""
        if value is None:
            return cls.IDLE
        if isinstance(value, cls):
            return value
        key = str(value).strip().lower()
        if not key:
            return cls.IDLE
        if key in _LEGACY_MODE_ALIASES:
            return _LEGACY_MODE_ALIASES[key]
        return cls(key)


_LEGACY_MODE_ALIASES: dict[str, ArmMode] = {
    "gravity_on": ArmMode.GRAVITY,
    "gravity_mode_on": ArmMode.GRAVITY,
    "gravity_off": ArmMode.IDLE,
    "gravity_mode_off": ArmMode.IDLE,
    "set_zero_mode_on": ArmMode.SET_ZERO,
    "return_zero_pos_mode_on": ArmMode.RETURN_ZERO,
    "move_joints_mode_on": ArmMode.MOVE_JOINTS,
    "exec_traj_mode_on": ArmMode.EXEC_TRAJ,
}


@dataclass(frozen=True)
class ArmCommand:
    """统一的命令队列元素：所有模式切换与运动指令均封装为 (mode, payload)。"""

    mode: ArmMode
    payload: Any = None


def _normalize_channel(channel: str) -> str:
    """将 Windows PCAN_USBBUS1..8 映射为 motorbridge 所需的 can0..can7。"""
    ch = channel.strip()
    m = _PCAN_RE.match(ch)
    if m:
        return f"can{int(m.group(1)) - 1}"
    return ch


class ArmControlThread(QtCore.QThread):
    """机械臂硬件控制线程（PySide6）。

    特性：
    - 统一 `ArmMode` 枚举 + `ArmCommand(mode, payload)` 队列格式；
    - 线程安全 `queue.Queue` 命令队列，消除跨线程竞态；
    - UI 关节反馈 30Hz 节流 + `wait_change_mode` 状态变化去重；
    - `move_joints` 与 `return_zero_position` 均采用五次多项式 C² 平滑插值；
    - 支持 `pause_motion()` / `resume_motion()` 暂停与继续、`cancel_motion()` 结束并清空队列，以及 `emergency_stop()` 立即失能保护；
    - 各模式分支独立局部异常捕获，偶发超时不会打死整个控制线程。
    """

    UI_FEEDBACK_INTERVAL = 1.0 / 30.0  # UI 3D 刷新限频 ~30Hz
    IDLE_POLL_INTERVAL = 1.0 / 20.0    # IDLE 态电机状态刷新频率 ~20Hz
    PAUSE_HOLD_INTERVAL = 1.0 / 20.0   # 暂停态持续保位发送频率 ~20Hz（防通信看门狗超时）

    rebot_arm_joints_pos = Signal(list)
    rebot_arm_motors_telemetry = Signal(list)
    error_occurred = Signal(str)
    log_message = Signal(str)
    connected = Signal(str)
    set_mode_signal = Signal(str)
    mode_changed = Signal(str)

    set_zero_is_success = Signal(bool)
    return_zero_pos_is_success = Signal(bool)
    move_end_to_pos_is_success = Signal(bool)
    static_collect_progress = Signal(int, int)
    static_collect_finished = Signal(bool, str, str)  # (completed, summary, saved_path)

    wait_change_mode = Signal(bool)
    motion_paused = Signal(bool)

    def __init__(
        self,
        channel: str,
        arm_type: str = "dm",
        parent=None,
        gravity_npz_path: str | os.PathLike | None = None,
    ):
        super().__init__(parent)
        self.channel = _normalize_channel(channel)
        self.baudrate = 921600
        self.spec = get_arm_spec(arm_type)
        self.rebot_ver = self.spec.pinocchio_ver
        self.rebot_handle_ver = self.spec.handle_ver

        self._stop_event = threading.Event()
        self._pause_event = threading.Event()
        self._cancel_event = threading.Event()
        self._estop_event = threading.Event()
        self._cmd_queue: queue.Queue[ArmCommand] = queue.Queue()

        self.handle: reBotArm_handle | None = None
        self.ctrl = None
        self.mode: ArmMode = ArmMode.IDLE
        self._last_work_mode: ArmMode | None = None
        self.enable_change_mode = True
        self._last_change_mode_emitted: bool | None = None
        self._last_ui_emit_t: float = 0.0
        self._last_idle_poll_t: float = 0.0
        self._active_config_path: str | None = None

        self.set_mode_signal.connect(self.set_mode)

        # 使用实机辨识的静态重力基参数 (.npz) 计算纯重力前馈
        w_npz = writable_path(self.spec.gravity_npz)
        default_npz = w_npz if w_npz.exists() else resource_path(self.spec.gravity_npz)
        init_npz = gravity_npz_path if gravity_npz_path is not None else default_npz
        self._gravity_npz_path = os.fspath(init_npz)
        self._gravity_ff = make_gravity(
            npz_path=self._gravity_npz_path,
            urdf=resource_path(self.spec.dynamics_urdf),
            include_bias=True,
        )

    def reload_gravity_model(self, npz_path: str | os.PathLike | None = None) -> bool:
        """切换/重载重力补偿参数 (.npz)；重力补偿运行中禁止切换以防力矩突变。"""
        if self.mode is ArmMode.GRAVITY:
            self.log_message.emit("[WARN] Cannot switch gravity parameters while gravity mode is active")
            return False
        w_npz = writable_path(self.spec.gravity_npz)
        target = npz_path if npz_path is not None else (w_npz if w_npz.exists() else resource_path(self.spec.gravity_npz))
        new_ff = make_gravity(
            npz_path=target,
            urdf=resource_path(self.spec.dynamics_urdf),
            include_bias=True,
        )
        self._gravity_ff = new_ff
        self._gravity_npz_path = os.fspath(target)
        self.log_message.emit(f"[GRAVITY] Loaded gravity parameters: {os.path.basename(self._gravity_npz_path)}")
        return True

    # ── 供 UI 主线程调用的统一控制入口 ──
    def set_mode(self, mode: ArmMode | str, payload: Any = None) -> None:
        """统一模式/指令入队入口：接受 ArmMode 枚举或模式名，附带可选 payload。"""
        parsed = ArmMode.parse(mode)
        self._cmd_queue.put(ArmCommand(mode=parsed, payload=payload))

    def move_joints(self, positions: list[float]) -> None:
        """下发 7 关节目标角度（rad），后台自动五次多项式平滑插值执行。"""
        target = [float(v) for v in positions[:7]]
        if len(target) < 7:
            target.extend([0.0] * (7 - len(target)))
        self.set_mode(ArmMode.MOVE_JOINTS, target)

    def execute_trajectory(self, traj: dict, use_ff: bool = True) -> None:
        """下发轨迹规划结果 dict（含 time/q/qd/tau_ff）到实机按时间戳插值执行。"""
        self.set_mode(ArmMode.EXEC_TRAJ, {"traj": traj, "use_ff": bool(use_ff)})

    def start_static_collection(self, max_poses: int = MAX_POSES) -> None:
        """启动实机静力学参数双向数据采集（按当前型号自动选择 plan/out 与 DM/RS 策略）。"""
        self.set_mode(ArmMode.COLLECT_STATIC, {"max_poses": int(max_poses)})

    def pause_motion(self) -> None:
        """暂停当前运动（原地保持当前位姿，保留后续点与队列，可由 resume_motion 恢复）。"""
        self._pause_event.set()

    def resume_motion(self) -> None:
        """恢复被 pause_motion 暂停的运动，从当前进度继续执行。"""
        self._pause_event.clear()

    def cancel_motion(self) -> None:
        """结束当前运动并清空队列中所有后续点/指令，保持在当前位置不断开连接。"""
        self._cancel_event.set()
        self._pause_event.clear()
        self._drain_cmd_queue()

    def emergency_stop(self) -> None:
        """急停：立即中止所有运动并在控制线程中立刻失能所有电机。"""
        self._estop_event.set()
        self._cancel_event.set()
        self._pause_event.clear()
        self._drain_cmd_queue()

    def request_stop(self) -> None:
        """非阻塞请求停止线程（后台平滑插值回零并自动释放，不卡 UI 主线程）。"""
        self._cancel_event.set()
        self._stop_event.set()
        self._pause_event.clear()

    def stop(self) -> None:
        self.request_stop()
        self.wait()

    # ── 内部辅助方法 ──
    def _should_interrupt(self) -> bool:
        """是否收到停止、取消运动或急停中断信号。"""
        return (
            self._stop_event.is_set()
            or self._cancel_event.is_set()
            or self._estop_event.is_set()
        )
    def _set_mode_state(self, mode: ArmMode) -> None:
        if self.mode is not mode:
            self.mode = mode
            self.mode_changed.emit(mode.value)

    def _drain_cmd_queue(self) -> None:
        while True:
            try:
                self._cmd_queue.get_nowait()
            except queue.Empty:
                break

    def _set_change_mode_enabled(self, enabled: bool) -> None:
        enabled = bool(enabled)
        self.enable_change_mode = enabled
        if self._last_change_mode_emitted is not enabled:
            self._last_change_mode_emitted = enabled
            self.wait_change_mode.emit(enabled)

    def _emit_joints_throttled(self, pos: list[float], *, force: bool = False) -> None:
        now = time.perf_counter()
        if force or (now - self._last_ui_emit_t >= self.UI_FEEDBACK_INTERVAL):
            self._last_ui_emit_t = now
            self.rebot_arm_joints_pos.emit(pos)
            if self.handle is not None:
                try:
                    self.rebot_arm_motors_telemetry.emit(
                        self.handle.get_motors_telemetry(refresh=False)
                    )
                except Exception:
                    pass

    @staticmethod
    def _is_at_home(handle: reBotArm_handle, tol: float = 0.05) -> bool:
        """判断机械臂前 6 轴是否已回到 Home 零位附近。"""
        pos = handle.return_joints_last_pos()
        return max(abs(float(v)) for v in pos[:6]) <= tol

    def _ensure_config(self, handle: reBotArm_handle, config_path: str) -> None:
        if self._active_config_path != config_path:
            if handle.reconnect(config_path=config_path):
                self._active_config_path = config_path

    def _hold_current_position(self, handle: reBotArm_handle) -> None:
        cur = handle.return_joints_last_pos()
        handle.move_to_joint_positions(positions=cur, velocity=[0.0] * 7)
        self._emit_joints_throttled(cur, force=True)

    def _wait_if_paused(self, handle: reBotArm_handle) -> tuple[bool, float]:
        """若处于暂停态，原地以 20Hz 持续保位并阻塞等待恢复或结束。返回 (是否被中断结束, 暂停耗时秒)。"""
        if not self._pause_event.is_set():
            return False, 0.0

        pause_t0 = time.perf_counter()
        hold_pos = handle.return_joints_last_pos()
        handle.move_to_joint_positions(positions=hold_pos, velocity=[0.0] * 7)
        self._emit_joints_throttled(hold_pos, force=True)
        last_hold_t = pause_t0
        self.motion_paused.emit(True)
        self.log_message.emit("[PAUSE] Motion paused (holding position at 20Hz)")

        while self._pause_event.is_set():
            if self._should_interrupt():
                self.motion_paused.emit(False)
                return True, time.perf_counter() - pause_t0
            now = time.perf_counter()
            if now - last_hold_t >= self.PAUSE_HOLD_INTERVAL:
                last_hold_t = now
                try:
                    handle.move_to_joint_positions(positions=hold_pos, velocity=[0.0] * 7)
                except Exception as e:
                    self.log_message.emit(f"[WARN] Pause hold frame failed: {e}")
            self._emit_joints_throttled(handle.return_joints_last_pos())
            time.sleep(0.005)

        paused_dt = time.perf_counter() - pause_t0
        self.motion_paused.emit(False)
        self.log_message.emit("[RESUME] Motion resumed")
        return False, paused_dt

    def _sleep_until(self, handle: reBotArm_handle, target_t: float) -> tuple[bool, float]:
        """可响应暂停/结束的定时等待；暂停期间自动顺延时间基准，避免恢复后猛冲。"""
        total_paused = 0.0
        while True:
            if self._should_interrupt():
                return True, total_paused
            if self._pause_event.is_set():
                interrupted, paused_dt = self._wait_if_paused(handle)
                total_paused += paused_dt
                target_t += paused_dt
                if interrupted:
                    return True, total_paused
                continue
            remain = target_t - time.perf_counter()
            if remain <= 0.0:
                return False, total_paused
            if remain > 0.002:
                time.sleep(min(remain - 0.002, 0.005))

    def _run_smooth_joint_move(
        self, handle: reBotArm_handle, target: list[float], dt: float = 0.01
    ) -> bool:
        """五次多项式 C² 平滑插值移动到目标 7 关节角度，避免阶跃冲击。"""
        q_start = handle.return_joints_last_pos()
        max_diff = max(abs(a - b) for a, b in zip(q_start, target))
        if max_diff < 0.01:
            handle.move_to_joint_positions(positions=list(target), velocity=[0.0] * 7)
            self._emit_joints_throttled(handle.return_joints_last_pos(), force=True)
            return True

        duration = max(3, min(13.0, max_diff / 0.4))
        n_steps = max(1, int(round(duration / dt)))
        t0 = time.perf_counter()

        for k in range(1, n_steps + 1):
            tau = k / n_steps
            target_t = t0 + tau * duration
            interrupted, paused_dt = self._sleep_until(handle, target_t)
            t0 += paused_dt
            if interrupted:
                if not self._estop_event.is_set():
                    self._hold_current_position(handle)
                self.log_message.emit("[CANCEL] Joint interpolation interrupted")
                return False

            s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
            ds_dt = (30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4) / duration

            q_cmd = [q_start[i] + s * (target[i] - q_start[i]) for i in range(7)]
            qd_cmd = [ds_dt * (target[i] - q_start[i]) for i in range(7)]

            handle.move_to_joint_positions(positions=q_cmd, velocity=qd_cmd)
            self._emit_joints_throttled(handle.return_joints_last_pos())

        handle.move_to_joint_positions(positions=list(target), velocity=[0.0] * 7)
        self._emit_joints_throttled(handle.return_joints_last_pos(), force=True)
        return True

    def _run_planned_trajectory(self, handle: reBotArm_handle, traj: dict, use_ff: bool) -> bool:
        times = traj["time"]
        q_arr = traj["q"]
        qd_arr = traj.get("qd", np.zeros_like(q_arr))
        tau_arr = traj.get("tau_ff", np.zeros_like(q_arr)) if use_ff else np.zeros_like(q_arr)

        g_start = float(handle.return_joints_last_pos()[6])
        has_g_target = "gripper_target" in traj and traj["gripper_target"] is not None
        g_end = float(traj["gripper_target"]) if has_g_target else g_start
        total_t = max(float(times[-1]) if len(times) > 0 else 0.0, 1e-6)

        t0 = time.perf_counter()
        for k in range(len(times)):
            target_t = t0 + float(times[k])
            interrupted, paused_dt = self._sleep_until(handle, target_t)
            t0 += paused_dt
            if interrupted:
                if not self._estop_event.is_set():
                    self._hold_current_position(handle)
                self.log_message.emit("[CANCEL] Trajectory execution interrupted")
                return False

            if has_g_target and abs(g_end - g_start) > 1e-6:
                tau_norm = min(max(float(times[k]) / total_t, 0.0), 1.0)
                s = 10.0 * tau_norm**3 - 15.0 * tau_norm**4 + 6.0 * tau_norm**5
                ds_dt = (30.0 * tau_norm**2 - 60.0 * tau_norm**3 + 30.0 * tau_norm**4) / total_t
                g_cmd = g_start + s * (g_end - g_start)
                gd_cmd = ds_dt * (g_end - g_start)
            else:
                g_cmd = g_end
                gd_cmd = 0.0

            handle.move_to_joint_positions(
                positions=[*[float(v) for v in q_arr[k]], g_cmd],
                velocity=[*[float(v) for v in qd_arr[k]], gd_cmd],
                torque=[*[float(v) for v in tau_arr[k]], 0.0],
            )
            self._emit_joints_throttled(handle.return_joints_last_pos())

        # 终点保持
        handle.move_to_joint_positions(
            positions=[*[float(v) for v in q_arr[-1]], g_end],
            velocity=[0.0] * 7,
            torque=[*[float(v) for v in tau_arr[-1]], 0.0],
        )
        self._emit_joints_throttled(handle.return_joints_last_pos(), force=True)
        return True

    def run(self):
        try:
            if "can" in self.channel.lower():
                self.ctrl = Controller(self.channel)
            elif any(k in self.channel.lower() for k in ("com", "tty", "cu.")):
                self.ctrl = Controller.from_dm_serial(self.channel, self.baudrate)
            else:
                self.error_occurred.emit(f"Unsupported channel: {self.channel}")
                self.connected.emit("连接失败")
                return

            default_cfg = os.fspath(resource_path(self.spec.config_yaml))
            gravity_cfg = os.fspath(resource_path(self.spec.gravity_yaml))

            with reBotArm_handle(
                self.ctrl,
                self.rebot_handle_ver,
                config_path=default_cfg,
                log_handle=self.log_message,
            ) as handle:
                self.handle = handle
                self._active_config_path = default_cfg
                if self.handle.is_connected:
                    self.connected.emit("连接成功")
                else:
                    self.connected.emit("连接失败")
                    return

                self._set_change_mode_enabled(True)
                self._emit_joints_throttled(handle.return_joints_last_pos(), force=True)

                while not self._stop_event.is_set():
                    # 优先响应急停：立即失能所有电机并清空模式
                    if self._estop_event.is_set():
                        self._estop_event.clear()
                        self._cancel_event.clear()
                        self._set_mode_state(ArmMode.IDLE)
                        try:
                            handle.ctrl.disable_all()
                            self.log_message.emit("[ESTOP] Emergency stop triggered: all motors disabled")
                        except Exception as e:
                            self.error_occurred.emit(f"Emergency stop failed: {e}")
                        self._set_change_mode_enabled(True)
                        continue

                    # 消费统一命令队列（非阻塞）
                    try:
                        cmd: ArmCommand | None = self._cmd_queue.get_nowait()
                    except queue.Empty:
                        cmd = None

                    if cmd is not None:
                        self._cancel_event.clear()
                        self._pause_event.clear()
                        try:
                            self._dispatch_command(handle, cmd, default_cfg, gravity_cfg)
                        except Exception as e:
                            self.log_message.emit(f"[ERROR] Command {cmd.mode.value} failed: {e}")
                            self.error_occurred.emit(f"Command {cmd.mode.value} failed: {e}")
                            self._set_mode_state(ArmMode.IDLE)
                            self._set_change_mode_enabled(True)

                    # 持续型模式：重力补偿闭环（辨识重力基参数 + 常值偏置）
                    if self.mode is ArmMode.GRAVITY:
                        try:
                            self._ensure_config(handle, gravity_cfg)
                            joints_pos = handle.return_joints_last_pos()
                            tau_6 = self._gravity_ff(joints_pos[:6])
                            full_torques = [*tau_6, 0.0]
                            handle.move_to_joint_positions(positions=joints_pos, torque=full_torques)
                            self._set_change_mode_enabled(False)
                        except Exception as e:
                            self.log_message.emit(f"[ERROR] Gravity mode error: {e}")
                            self.error_occurred.emit(f"Gravity mode error: {e}")
                            self._set_mode_state(ArmMode.IDLE)
                            self._set_change_mode_enabled(True)
                    elif self.mode is ArmMode.IDLE:
                        now = time.perf_counter()
                        if now - self._last_idle_poll_t >= self.IDLE_POLL_INTERVAL:
                            self._last_idle_poll_t = now
                            try:
                                handle.poll_idle_feedback()
                            except Exception as e:
                                self.log_message.emit(f"[WARN] Idle feedback poll failed: {e}")

                    self._stop_event.wait(0.002)
                    self._emit_joints_throttled(handle.return_joints_last_pos())

                # 断开前先在后台线程执行平滑插值回零，同时节流回传关节角刷新 3D 仿真
                if not self._estop_event.is_set():
                    try:
                        self._ensure_config(handle, default_cfg)
                        handle.return_zero_position(on_step=self._emit_joints_throttled)
                    except Exception as e:
                        self.log_message.emit(f"[ERROR] Return zero on disconnect failed: {e}")
                handle._skip_disconnect_return_zero = True
                self._set_mode_state(ArmMode.IDLE)
                self.connected.emit("断开连接")
        except Exception as e:
            self.error_occurred.emit(str(e))
            self.connected.emit("连接失败")
        finally:
            self.handle = None
            if self.ctrl is not None:
                for fn_name in ("close_bus", "close"):
                    fn = getattr(self.ctrl, fn_name, None)
                    if callable(fn):
                        try:
                            fn()
                        except Exception:
                            pass
                self.ctrl = None

    def _dispatch_command(
        self,
        handle: reBotArm_handle,
        cmd: ArmCommand,
        default_cfg: str,
        gravity_cfg: str,
    ) -> None:
        """统一模式分发器：所有模式均按 ArmMode 枚举路由，未回 Home 禁止切换不同模式。"""
        mode = cmd.mode
        payload = cmd.payload

        # 处于重力补偿模式时，只允许通过 IDLE / RETURN_ZERO 退出并先回 Home
        if self.mode is ArmMode.GRAVITY and mode not in (ArmMode.IDLE, ArmMode.RETURN_ZERO, ArmMode.GRAVITY):
            msg = "Please return to Home before switching from gravity mode"
            self.log_message.emit(f"[WARN] {msg}")
            self.error_occurred.emit(msg)
            return

        # 若当前未回到 Home，禁止切换到与上次不同的工作模式（RETURN_ZERO / IDLE 始终允许）
        work_modes = (
            ArmMode.GRAVITY,
            ArmMode.MOVE_JOINTS,
            ArmMode.EXEC_TRAJ,
            ArmMode.SET_ZERO,
            ArmMode.COLLECT_STATIC,
        )
        if mode in work_modes:
            if self._is_at_home(handle):
                self._last_work_mode = None
            elif self._last_work_mode not in (None, mode):
                msg = (
                    f"Cannot switch from {self._last_work_mode.value} to {mode.value}: "
                    "please return to Home first"
                )
                self.log_message.emit(f"[WARN] {msg}")
                self.error_occurred.emit(msg)
                return

        if mode is ArmMode.IDLE:
            was_gravity = self.mode is ArmMode.GRAVITY
            if was_gravity:
                # 关闭重力补偿：先热切换回默认 kp/kd（不失能），保持锁定直到平滑回 Home 完成
                self._set_mode_state(ArmMode.RETURN_ZERO)
                self._set_change_mode_enabled(False)
                self._ensure_config(handle, default_cfg)
                ok = handle.return_zero_position(on_step=self._emit_joints_throttled)
                self._drain_cmd_queue()
                if ok and self._is_at_home(handle):
                    self._last_work_mode = None
                    self._set_mode_state(ArmMode.IDLE)
                    self._set_change_mode_enabled(True)
                else:
                    self._last_work_mode = ArmMode.GRAVITY
                    self._set_mode_state(ArmMode.IDLE)
                    self._set_change_mode_enabled(True)
                    self.log_message.emit("[WARN] Arm did not reach Home after exiting gravity mode")
            else:
                self._set_mode_state(ArmMode.IDLE)
                self._set_change_mode_enabled(True)
        elif mode is ArmMode.GRAVITY:
            self._ensure_config(handle, gravity_cfg)
            self._last_work_mode = ArmMode.GRAVITY
            self._set_mode_state(ArmMode.GRAVITY)
            self._set_change_mode_enabled(False)
        elif mode is ArmMode.SET_ZERO:
            self._set_mode_state(ArmMode.SET_ZERO)
            self._set_change_mode_enabled(False)
            ok = handle.set_zero_position()
            self.set_zero_is_success.emit(bool(ok))
            if ok:
                self._last_work_mode = None
            self._set_mode_state(ArmMode.IDLE)
            self._set_change_mode_enabled(True)
        elif mode is ArmMode.RETURN_ZERO:
            self._set_mode_state(ArmMode.RETURN_ZERO)
            self._set_change_mode_enabled(False)
            self._ensure_config(handle, default_cfg)
            ok = handle.return_zero_position(on_step=self._emit_joints_throttled)
            self.return_zero_pos_is_success.emit(bool(ok))
            if ok and self._is_at_home(handle):
                self._last_work_mode = None
            self._set_mode_state(ArmMode.IDLE)
            self._set_change_mode_enabled(True)
        elif mode is ArmMode.MOVE_JOINTS:
            self._last_work_mode = ArmMode.MOVE_JOINTS
            self._set_mode_state(ArmMode.MOVE_JOINTS)
            self._set_change_mode_enabled(False)
            self._ensure_config(handle, default_cfg)
            self._run_smooth_joint_move(handle, payload)
            if self._is_at_home(handle):
                self._last_work_mode = None
            self._set_mode_state(ArmMode.IDLE)
            self._set_change_mode_enabled(True)
        elif mode is ArmMode.EXEC_TRAJ:
            traj = payload["traj"]
            use_ff = bool(payload.get("use_ff", True))
            self._last_work_mode = ArmMode.EXEC_TRAJ
            self._set_mode_state(ArmMode.EXEC_TRAJ)
            self._set_change_mode_enabled(False)
            self._ensure_config(handle, default_cfg)
            ok = self._run_planned_trajectory(handle, traj, use_ff)
            self.move_end_to_pos_is_success.emit(ok)
            if self._is_at_home(handle):
                self._last_work_mode = None
            self._set_mode_state(ArmMode.IDLE)
            self._set_change_mode_enabled(True)
        elif mode is ArmMode.COLLECT_STATIC:
            max_poses = int((payload or {}).get("max_poses", MAX_POSES))
            plan_path = resource_path(self.spec.static_plan_csv)
            out_path = writable_path(self.spec.static_out_csv)
            self._last_work_mode = ArmMode.COLLECT_STATIC
            self._set_mode_state(ArmMode.COLLECT_STATIC)
            self._set_change_mode_enabled(False)
            self._ensure_config(handle, default_cfg)

            ok = False
            n_ok = 0
            total = 0
            aborted = False
            saved_file = out_path
            try:
                ok, n_ok, total, aborted, saved_file = run_static_collection(
                    handle,
                    arm_type=self.spec.key,
                    plan_path=plan_path,
                    out_path=out_path,
                    max_poses=max_poses,
                    wait_if_paused=lambda: self._wait_if_paused(handle),
                    should_interrupt=self._should_interrupt,
                    on_step=self._emit_joints_throttled,
                    on_log=self.log_message.emit,
                    on_progress=self.static_collect_progress.emit,
                )
            finally:
                # 无论是正常采完还是提前点击“结束”，只要不是急停/断开退出，都平滑插值回零
                if not self._estop_event.is_set() and not self._stop_event.is_set():
                    self._cancel_event.clear()
                    self._pause_event.clear()
                    self._set_mode_state(ArmMode.RETURN_ZERO)
                    try:
                        self._ensure_config(handle, default_cfg)
                        handle.return_zero_position(on_step=self._emit_joints_throttled)
                    except Exception as e:
                        self.log_message.emit(f"[ERROR] Return zero after static collection failed: {e}")
                self._drain_cmd_queue()
                if self._is_at_home(handle):
                    self._last_work_mode = None
                self._set_mode_state(ArmMode.IDLE)
                self._set_change_mode_enabled(True)

            saved_str = str(saved_file) if (n_ok > 0 and saved_file.exists()) else ""
            summary = f"{n_ok}/{total} ({saved_file.name})"
            self.static_collect_finished.emit(ok and not aborted, summary, saved_str)
