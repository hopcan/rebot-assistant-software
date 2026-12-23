from __future__ import annotations

from pathlib import Path
import shutil
import time

import numpy as np
from fluentpy import (
    FluentIcon,
    FluentWindow,
    HyperlinkButton,
    InfoBar,
    MessageBox,
    ToggleSwitch,
    fluent_icon,
    theme,
)
from fluentpy.qt import QtCore, QtGui, QtWidgets
from fluentpy.widgets.navigation import NavigationItem

from core.app_state import AppState
from core.config import get_arm_spec, resource_path, writable_path
from core.i18n import translate
from ctrl.collision_detector import PyBulletCollisionDetector
from ctrl.geodesic_planner import (
    IdentifiedDynamicsModel,
    plan_cartesian_linear_trajectory,
    plan_geodesic_trajectory,
)
from ctrl.static_identifier import (
    find_latest_collected_csv,
    find_latest_new_csv,
    format_file_timestamp,
    resolve_active_static_paths,
    resolve_applied_static_paths,
)
from ui.pages import (
    ArmBasicPage,
    ArmControlPage,
    ArmGravityPage,
    ArmMonitorPage,
    ArmStaticIdPage,
    ArmTrajectoryPage,
    BasePage,
    ConnectPage,
    MotorDebugPage,
    SettingsPage,
    set_widget_text,
)
from ui.widgets import GLURDFRenderer, NavigationGroupHeader
from workers import ArmControlThread, ArmMode, MotorControlThread, StaticIdentifyThread


class HomeWindow(FluentWindow):
    """主窗口外壳：负责标题栏、导航栏分组、共用 3D 视口调度、全局状态与多语言分发。"""

    def __init__(self):
        super().__init__("reBot Assistant")
        self.appstate = AppState()
        self.appstate.changed.connect(self._update_ui_appstate)
        self._shell_i18n: dict[QtWidgets.QWidget, str] = {}
        self._pages: dict[str, BasePage] = {}
        self._nav_groups: dict[str, NavigationGroupHeader] = {}
        self._sim_slots: dict[str, QtWidgets.QLayout] = {}
        self._current_sim_layout: QtWidgets.QLayout | None = None
        self._last_sim_positions: list[float] = [0.0] * 7
        self._dyn_models: dict[str, IdentifiedDynamicsModel] = {}
        self._active_traj: dict | None = None
        self._traj_t0: float = 0.0
        self._traj_timer = QtCore.QTimer(self)
        self._traj_timer.setInterval(20)  # 50Hz 仿真插值刷新
        self._traj_timer.timeout.connect(self._step_trajectory_playback)
        self.arm_worker: ArmControlThread | None = None
        self.motor_worker: MotorControlThread | None = None
        self.static_id_worker: StaticIdentifyThread | None = None
        self._last_static_csv_by_arm: dict[str, Path] = {}
        self._new_static_result_by_arm: dict[str, dict[str, Path]] = {}
        self._gravity_source_by_arm: dict[str, str] = {"dm": "old", "rs": "old"}

        self._setup_window_chrome()
        self._setup_navigation_and_pages()
        self._sync_static_id_ui_state(self.appstate.get("sim_arm_type"))
        self.translate_ui()
        self._on_route_changed(self.navigation_view().current_route())

    def _t(self, key: str) -> str:
        return translate(self.appstate.get("language"), key)

    def _on_theme_toggled(self, dark: bool) -> None:
        theme.set_mode("dark" if dark else "light")
        if hasattr(self, "gl_viewer"):
            self.gl_viewer.set_dark_mode(bool(dark))

    def _setup_window_chrome(self) -> None:
        self.set_title_bar_enabled(True)
        bar = self.title_bar()

        self.theme_toggle = ToggleSwitch()
        self.theme_toggle.setChecked(theme.mode.value == "dark")
        self.theme_toggle.toggled.connect(self._on_theme_toggled)
        self.theme_caption = QtWidgets.QLabel(self._t("theme_caption"))
        self.theme_caption.setObjectName("muted")
        bar.button_layout.addWidget(self.theme_caption)
        bar.button_layout.addWidget(self.theme_toggle)

        self.link_btn = HyperlinkButton(self._t("link_btn"), url="https://github.com/hopcan")
        self.link_btn.setMinimumWidth(self.link_btn.sizeHint().width() + 8)
        bar.button_layout.addWidget(self.link_btn)

        self._shell_i18n[self.theme_caption] = "theme_caption"
        self._shell_i18n[self.link_btn] = "link_btn"

        self.setMinimumSize(720, 560)
        screen = QtWidgets.QApplication.primaryScreen()
        if screen is not None:
            avail = screen.availableGeometry()
            init_w = max(720, min(avail.width(), int(avail.width() * 0.80)))
            init_h = max(560, min(avail.height(), int(avail.height() * 0.82)))
            self.resize(init_w, init_h)
            self.move(
                avail.x() + (avail.width() - init_w) // 2,
                avail.y() + (avail.height() - init_h) // 2,
            )
        else:
            self.resize(1040, 720)
        self.content_layout.setContentsMargins(0, 0, 0, 0)
        self.content_layout.setSpacing(0)
        self.set_navigation_width(224)
        self.setWindowIcon(QtGui.QIcon(str(resource_path("ico/robotic_arm.ico"))))

    def _setup_navigation_and_pages(self) -> None:
        nav_view = self.navigation_view()
        # 关闭切页淡入透明度动画，避免 QGraphicsOpacityEffect 与 QOpenGLWidget 冲突黑屏
        nav_view.stack.setAnimationDuration(0)
        nav_view.currentChanged.connect(self._on_route_changed)

        sidebar = nav_view.sidebar
        sidebar.currentChanged.connect(self._refresh_nav_groups)
        sidebar.filterChanged.connect(self._on_nav_filter_changed)

        # 共用的 OpenGL 机械臂渲染窗口与 PyBullet 无头碰撞检测器
        init_spec = get_arm_spec(self.appstate.get("sim_arm_type"))
        self.gl_viewer = GLURDFRenderer(
            str(resource_path(init_spec.visual_urdf)),
            parent=self,
        )
        self.gl_viewer.set_end_effector(init_spec.end_effector)
        self.gl_viewer.set_trail_enabled(bool(self.appstate.get("traj_visible")))
        self.gl_viewer.set_dark_mode(theme.mode.value == "dark")
        self.gl_viewer.hide()
        self.collision_detector = PyBulletCollisionDetector(init_spec.key)

        # 实例化各业务页面
        self.connect_page = ConnectPage(self.appstate, parent=self)
        self.arm_basic_page = ArmBasicPage(self.appstate, parent=self)
        self.arm_control_page = ArmControlPage(self.appstate, parent=self)
        self.arm_gravity_page = ArmGravityPage(self.appstate, parent=self)
        self.arm_trajectory_page = ArmTrajectoryPage(self.appstate, parent=self)
        self.arm_monitor_page = ArmMonitorPage(self.appstate, parent=self)
        self.arm_static_id_page = ArmStaticIdPage(self.appstate, parent=self)
        self.motor_debug_page = MotorDebugPage(self.appstate, parent=self)
        self.settings_page = SettingsPage(self.appstate, parent=self)

        # 注册共用 3D 视口占位槽
        self._sim_slots["arm_control"] = self.arm_control_page.sim_slot_layout
        self._sim_slots["arm_gravity"] = self.arm_gravity_page.sim_slot_layout
        self._sim_slots["arm_trajectory"] = self.arm_trajectory_page.sim_slot_layout

        # 连接页信号接线（启动/停止真实机械臂或电机控制线程）
        self.connect_page.connect_requested.connect(self._on_connect_requested)
        self.connect_page.disconnect_requested.connect(self._on_disconnect_requested)

        # 基本功能页信号接线（设置零点）
        self.arm_basic_page.set_zero_requested.connect(self._on_arm_set_zero_requested)

        # 关节控制页信号接线：点击确定后发送指令（未连接仅动仿真，已连接弹窗确认后仿真+实机同步动）
        self.arm_control_page.sim_joints_changed.connect(self._on_sim_joints_changed)
        self.arm_control_page.sim_reset_requested.connect(self._on_sim_reset_requested)
        self.arm_control_page.real_joints_move_requested.connect(self._on_real_joints_move_requested)
        self.arm_control_page.real_home_requested.connect(self._on_real_home_requested)

        # 重力补偿页信号接线（开启/关闭重力补偿模式 + 开启前切换旧/新参数）
        self.arm_gravity_page.gravity_toggle_requested.connect(self._on_gravity_toggle_requested)
        self.arm_gravity_page.gravity_source_changed.connect(self._on_gravity_source_changed)

        # 轨迹规划页信号接线（直线 / 测地线 / Home 归零）
        self.arm_trajectory_page.trajectory_requested.connect(self._on_trajectory_requested)

        # 静力学参数辨识页信号接线（采集数据 / 暂停 / 继续 / 结束回零 / 导出数据 / 辨识 / 导出辨识结果）
        self.arm_static_id_page.collect_requested.connect(self._on_static_collect_requested)
        self.arm_static_id_page.pause_requested.connect(self._on_static_pause_requested)
        self.arm_static_id_page.resume_requested.connect(self._on_static_resume_requested)
        self.arm_static_id_page.stop_requested.connect(self._on_static_stop_requested)
        self.arm_static_id_page.export_requested.connect(self._on_static_export_requested)
        self.arm_static_id_page.identify_requested.connect(self._on_static_identify_requested)
        self.arm_static_id_page.export_result_requested.connect(self._on_static_export_result_requested)

        # 顶部固定页面：连接设备
        self._register_page("connect", self.connect_page, "nav_connect", FluentIcon.ATTACH, position="header")

        # 中间可折叠分组：机械臂、电机
        for group_key, group_text_key, group_icon, sub_pages in (
            (
                "arm",
                "nav_arm_group",
                FluentIcon.BOT,
                (
                    ("arm_basic", self.arm_basic_page, "nav_arm_basic", FluentIcon.DEVELOPER_BOARD),
                    ("arm_control", self.arm_control_page, "nav_arm_control", FluentIcon.PLAY),
                    ("arm_gravity", self.arm_gravity_page, "nav_arm_gravity", FluentIcon.SCALES),
                    ("arm_trajectory", self.arm_trajectory_page, "nav_arm_trajectory", FluentIcon.ARROW_TRENDING_LINES),
                    ("arm_monitor", self.arm_monitor_page, "nav_arm_monitor", FluentIcon.GAUGE),
                    ("arm_static_id", self.arm_static_id_page, "nav_arm_static_id", FluentIcon.DATABASE),
                ),
            ),
            (
                "motor",
                "nav_motor_group",
                FluentIcon.PLUG_CONNECTED,
                (
                    ("motor_debug", self.motor_debug_page, "nav_motor_debug", FluentIcon.WRENCH),
                ),
            ),
        ):
            group_header = self.add_nav_group(group_key, group_text_key, group_icon, expanded=True)
            self._shell_i18n[group_header] = group_text_key
            for route, page, nav_key, icon in sub_pages:
                self._pages[route] = page
                nav_item = self.add_group_page(group_key, page, nav_key, icon, route=route)
                self._shell_i18n[nav_item] = nav_key

        # 底部固定页面：设置
        self._register_page("settings", self.settings_page, "nav_settings", FluentIcon.SETTINGS, position="bottom")

        # 同步一次所有分组的展开/收起状态
        self._sync_all_nav_groups()

        # 侧边栏自带的“菜单”折叠按钮
        nav_menu_btn = sidebar._toggle
        nav_menu_btn.setText(self._t("nav_menu"))
        self._shell_i18n[nav_menu_btn] = "nav_menu"

    def _register_page(
        self,
        route: str,
        page: BasePage,
        nav_key: str,
        icon: FluentIcon,
        *,
        position: str,
    ) -> NavigationItem:
        self._pages[route] = page
        nav_item = self.add_page(
            page, self._t(nav_key), fluent_icon(icon), route=route, position=position
        )
        self._shell_i18n[nav_item] = nav_key
        return nav_item

    def add_nav_group(
        self,
        group_key: str,
        text_key: str,
        icon: FluentIcon,
        expanded: bool = True,
    ) -> NavigationGroupHeader:
        sidebar = self.navigation_view().sidebar
        header = NavigationGroupHeader(
            fluent_icon(icon),
            self._t(text_key),
            sidebar=sidebar,
            expanded=expanded,
            parent=sidebar.scroll_widget,
        )
        header.setCompacted(not sidebar.expanded)
        sidebar._top_layout.addWidget(header, 0, QtCore.Qt.AlignmentFlag.AlignTop)
        sidebar._widgets.append(header)
        sidebar._sync_item_widths()
        self._nav_groups[group_key] = header
        return header

    def add_group_page(
        self,
        group_key: str,
        page: QtWidgets.QWidget,
        text_key: str,
        icon: FluentIcon,
        route: str,
    ) -> NavigationItem:
        nav_item = self.add_page(
            page, self._t(text_key), fluent_icon(icon), route=route, position="top"
        )
        self._nav_groups[group_key].add_child(nav_item)
        self._sync_all_nav_groups()
        return nav_item

    def _sync_all_nav_groups(self) -> None:
        for group in self._nav_groups.values():
            group.sync_children_visibility()

    def _refresh_nav_groups(self, *_args) -> None:
        for group in self._nav_groups.values():
            group.update()

    def _on_nav_filter_changed(self, text: str) -> None:
        if not text.strip():
            self._sync_all_nav_groups()

    def _on_route_changed(self, route_key: str) -> None:
        """占位槽搬家法：切到注册了 3D 占位槽的页面时，把共用 OpenGL 窗口移入该槽。"""
        target_layout = self._sim_slots.get(route_key)
        if target_layout is None:
            self.gl_viewer.hide()
            return
        if self._current_sim_layout is not target_layout:
            if self._current_sim_layout is not None:
                self._current_sim_layout.removeWidget(self.gl_viewer)
            target_layout.addWidget(self.gl_viewer)
            self._current_sim_layout = target_layout
        self.gl_viewer.show()
        self.gl_viewer.update()

    def _update_ui_appstate(self, name: str, value) -> None:
        if name == "arm_connected":
            connected = bool(value)
            if connected:
                # 连接上实机后立即停止本地仿真插值，仿真窗口只由实机关节反馈驱动
                self._stop_trajectory_playback()
            self.connect_page.update_arm_thread_status(connected)
            self.connect_page.update_connection_state(
                connected or bool(self.appstate.get("motor_connected"))
            )
            self.arm_control_page.update_connection_state(connected)
            self.arm_monitor_page.update_connection_state(connected)
            if not connected:
                self.arm_gravity_page.set_gravity_active(False)
                self.appstate.set("collect_static_data", False)
                self.arm_static_id_page.update_collect_state(False)
                self.arm_static_id_page.set_progress(0, 0)
        elif name == "motor_connected":
            connected = bool(value)
            self.connect_page.update_motor_thread_status(connected)
            self.connect_page.update_connection_state(
                connected or bool(self.appstate.get("arm_connected"))
            )
        elif name == "language":
            self.translate_ui()
        elif name == "sim_arm_type":
            self._stop_trajectory_playback()
            spec = get_arm_spec(value)
            self.gl_viewer.load_urdf(str(resource_path(spec.visual_urdf)))
            self.gl_viewer.set_end_effector(spec.end_effector)
            self.collision_detector.load_arm(value)
            self.arm_control_page.load_arm_config(value)
            self.arm_trajectory_page.load_arm_config(value)
            self.arm_monitor_page.load_arm_config(value)
            self._sync_static_id_ui_state(value)
            self._update_collision_visual()
        elif name == "collect_static_data":
            self.arm_static_id_page.update_collect_state(bool(value))
        elif name == "traj_visible":
            enabled = bool(value)
            self.gl_viewer.set_trail_enabled(enabled)
            if not enabled:
                self.gl_viewer.clear_trail()
        elif name == "collision_visible":
            self._update_collision_visual()

    def _on_sim_reset_requested(self) -> None:
        self._stop_trajectory_playback()
        self.gl_viewer.clear_trail()

    def _get_dyn_model(self, arm_type: str) -> IdentifiedDynamicsModel:
        key = get_arm_spec(arm_type).key
        if key not in self._dyn_models:
            self._dyn_models[key] = IdentifiedDynamicsModel(model_name=key)
        return self._dyn_models[key]

    def _on_trajectory_requested(
        self, mode: str, target_pose: list[float], duration: float, gripper_target: float = 0.0
    ) -> None:
        """规划直线/测地线/Home 轨迹（含夹爪 J7 五次多项式插值）并执行仿真或实机移动。"""
        if self.appstate.get("arm_connected") and not self.appstate.get("change_mode_enabled"):
            InfoBar.warning(
                self._t("nav_arm_trajectory"),
                detail=self._t("gravity_mode_busy"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return
        self._stop_trajectory_playback()
        arm_type = self.appstate.get("sim_arm_type")
        self.arm_trajectory_page.set_status_key("traj_status_planning")
        QtWidgets.QApplication.processEvents()

        try:
            dyn_model = self._get_dyn_model(arm_type)
            start_q = np.asarray(self._last_sim_positions[:6], dtype=np.float64)
            if mode == "linear":
                mode_label = self._t("traj_linear_btn")
                target_desc = f"[{', '.join(f'{v:.3f}' for v in target_pose)}]"
                self.arm_trajectory_page.append_log(
                    self._t("traj_log_start_pose").format(
                        mode=mode_label, model=arm_type.upper(), target=target_desc, duration=duration
                    )
                )
                traj = plan_cartesian_linear_trajectory(
                    target_pose=target_pose,
                    duration=duration,
                    model=arm_type,
                    start_q=start_q,
                    dt=0.02,
                    dyn_model=dyn_model,
                )
            elif mode == "geodesic":
                mode_label = self._t("traj_geodesic_btn")
                target_desc = f"[{', '.join(f'{v:.3f}' for v in target_pose)}]"
                self.arm_trajectory_page.append_log(
                    self._t("traj_log_start_pose").format(
                        mode=mode_label, model=arm_type.upper(), target=target_desc, duration=duration
                    )
                )
                traj = plan_geodesic_trajectory(
                    target_pose=target_pose,
                    duration=duration,
                    model=arm_type,
                    pose_type="cartesian",
                    start_q=start_q,
                    dt=0.02,
                    dyn_model=dyn_model,
                )
            elif mode == "home":
                mode_label = self._t("traj_home_btn")
                target_desc = "Home [0, 0, 0, 0, 0, 0]"
                self.arm_trajectory_page.append_log(
                    self._t("traj_log_start_home").format(
                        mode=mode_label, model=arm_type.upper(), duration=duration
                    )
                )
                home_q = np.clip(np.zeros(6, dtype=np.float64), dyn_model.q_lo, dyn_model.q_hi)
                traj = plan_geodesic_trajectory(
                    target_pose=home_q,
                    duration=duration,
                    model=arm_type,
                    pose_type="joint",
                    start_q=start_q,
                    dt=0.02,
                    dyn_model=dyn_model,
                )
            else:
                raise ValueError(f"Unknown trajectory mode: {mode}")
        except Exception as e:
            self.arm_trajectory_page.set_status_key("traj_status_ready")
            self.arm_trajectory_page.append_log(self._t("traj_log_failed").format(err=e))
            InfoBar.error(
                self._t("traj_error_title"),
                detail=str(e),
                parent=self,
                placement="top-right",
                timeout_ms=4000,
            )
            return

        # 附加夹爪 J7 目标及五次多项式插值曲线（实机 MIT 模式与离线仿真均平滑插值）
        traj["gripper_target"] = float(gripper_target)
        times_arr = np.asarray(traj["time"], dtype=np.float64)
        total_t = max(float(times_arr[-1]) if len(times_arr) > 0 else duration, 1e-6)
        tau_norm = np.clip(times_arr / total_t, 0.0, 1.0)
        s_g = 10.0 * tau_norm**3 - 15.0 * tau_norm**4 + 6.0 * tau_norm**5
        g_start_raw = (
            self._last_sim_positions[6] / -0.0097
            if len(self._last_sim_positions) > 6
            else 0.0
        )
        traj["gripper_q"] = g_start_raw + s_g * (float(gripper_target) - g_start_raw)

        # 输出规划结果指标到日志区
        metrics = [self._t("traj_metric_points").format(n=len(traj["q"])), f"J7={gripper_target:.2f}rad"]
        if "max_pos_err_mm" in traj:
            metrics.append(self._t("traj_metric_pos_err").format(err=traj["max_pos_err_mm"]))
        if "min_jacobian_sv" in traj:
            metrics.append(self._t("traj_metric_sv").format(sv=traj["min_jacobian_sv"]))
        if mode in ("geodesic", "home") and "energy_reduction_pct" in traj:
            metrics.append(self._t("traj_metric_energy").format(pct=traj["energy_reduction_pct"]))
        if "target_q" in traj:
            q_end_str = ", ".join(f"{v:.2f}" for v in traj["target_q"])
            metrics.append(self._t("traj_metric_end_q").format(q=q_end_str))
        self.arm_trajectory_page.append_log(self._t("traj_log_ok").format(metrics=" | ".join(metrics)))

        # 实机已连接时：弹窗确认后仅下发给实机，不跑本地仿真插值（仿真只随实机反馈更新）
        connected = bool(self.appstate.get("arm_connected"))
        if connected:
            box = MessageBox(
                self._t("traj_confirm_title"),
                self._t("traj_confirm_content").format(
                    mode=mode_label, duration=duration, target=target_desc
                ),
                parent=self,
            )
            box.yes_button.setText(self._t("joint_confirm_yes"))
            box.cancel_button.setText(self._t("joint_confirm_cancel"))
            if box.exec() != QtWidgets.QDialog.DialogCode.Accepted:
                self.arm_trajectory_page.set_status_key("traj_status_ready")
                self.arm_trajectory_page.append_log(self._t("traj_log_cancelled"))
                return
            msg = self._t("traj_log_real_sent").format(
                mode=mode_label, target=target_desc, duration=duration, n=len(traj["q"])
            )
            self.connect_page.append_log(msg)
            self.arm_trajectory_page.append_log(self._t("traj_log_real_hint").format(msg=msg))
            if self.arm_worker is not None and self.arm_worker.isRunning():
                self.arm_trajectory_page.set_status_key("traj_status_running")
                self.arm_worker.execute_trajectory(traj)
            else:
                self.arm_trajectory_page.set_status_key("traj_status_ready")
            InfoBar.info(
                self._t("traj_sent_title"),
                detail=f"{self._t('traj_sent_detail')} ({mode_label}, {duration:.1f}s)",
                parent=self,
                placement="top-right",
                timeout_ms=2000,
            )
            return

        self.arm_trajectory_page.append_log(self._t("traj_log_sim_start"))
        self._active_traj = traj
        self._traj_t0 = time.perf_counter()
        self.arm_trajectory_page.set_status_key("traj_status_running")
        self._traj_timer.start()
        self._step_trajectory_playback()

    def _step_trajectory_playback(self) -> None:
        if self._active_traj is None:
            self._traj_timer.stop()
            return
        times = self._active_traj["time"]
        q_arr = self._active_traj["q"]
        elapsed = time.perf_counter() - self._traj_t0
        idx = int(np.searchsorted(times, elapsed, side="right")) - 1
        idx = max(0, min(idx, len(q_arr) - 1))

        q_frame = [float(v) for v in q_arr[idx]]
        if "gripper_q" in self._active_traj:
            raw_gripper = float(self._active_traj["gripper_q"][idx])
            gripper_sim = raw_gripper * -0.0097
        else:
            gripper_sim = self._last_sim_positions[6] if len(self._last_sim_positions) > 6 else 0.0
            raw_gripper = self.arm_control_page.current_positions()[6]
        self._on_sim_joints_changed([*q_frame, gripper_sim])

        # 同步更新关节控制页的滑杆与输入框显示
        self.arm_control_page.set_positions([*q_frame, raw_gripper], commit=True)

        if elapsed >= float(times[-1]):
            self._active_traj = None
            self._traj_timer.stop()
            self.arm_trajectory_page.set_status_key("traj_status_done")
            self.arm_trajectory_page.append_log(self._t("traj_log_done"))

    def _stop_trajectory_playback(self) -> None:
        if self._traj_timer.isActive():
            self._traj_timer.stop()
        self._active_traj = None

    def _apply_sim_positions(self, sim_positions: list[float]) -> None:
        self._last_sim_positions = list(sim_positions)
        self.gl_viewer.set_joint_positions(sim_positions)
        self._update_collision_visual()

    def _on_sim_joints_changed(self, positions: list[float]) -> None:
        """本地滑块/输入框/仿真插值驱动入口：仅在未连接实机时允许驱动仿真窗口。"""
        if self.appstate.get("arm_connected"):
            return
        self._apply_sim_positions(positions)

    def on_real_arm_joints_feedback(self, raw_positions: list[float]) -> None:
        """实机关节实时反馈入口（接 ArmControlThread.rebot_arm_joints_pos）：连接后唯一驱动仿真窗口的通道。"""
        sim_pos = list(raw_positions)
        if len(sim_pos) > 6:
            sim_pos[6] = sim_pos[6] * -0.0097
        self._apply_sim_positions(sim_pos)
        self.arm_control_page.update_actual_joints(raw_positions)

    def _update_collision_visual(self) -> None:
        """按碰撞检测开关刷新仿真连杆的红晕高亮。"""
        all_links = self.collision_detector.all_link_names()
        if not self.appstate.get("collision_visible"):
            for link_name in all_links:
                self.gl_viewer.set_link_tint(link_name, None)
            return
        colliding = self.collision_detector.check_collision(self._last_sim_positions)
        for link_name in all_links:
            self.gl_viewer.set_link_tint(
                link_name, (1.0, 0.0, 0.0, 1.0) if link_name in colliding else None
            )

    def closeEvent(self, event) -> None:
        self._stop_trajectory_playback()
        self._stop_arm_worker()
        self._stop_motor_worker()
        if self.static_id_worker is not None and self.static_id_worker.isRunning():
            self.static_id_worker.wait(3000)
        self.collision_detector.close()
        super().closeEvent(event)

    def _on_arm_set_zero_requested(self) -> None:
        """响应基本功能页的“设置零点”按钮：带按钮加载动画与 DM/RS 差异化校验日志。"""
        if not self.appstate.get("arm_connected"):
            msg = self._t("arm_set_zero_not_connected")
            self.arm_basic_page.append_log(f"[WARN] {msg}")
            InfoBar.warning(
                self._t("arm_set_zero_btn"),
                detail=msg,
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        if not self.appstate.get("change_mode_enabled"):
            InfoBar.warning(
                self._t("arm_set_zero_btn"),
                detail=self._t("gravity_mode_busy"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        box = MessageBox(
            self._t("arm_set_zero_confirm_title"),
            self._t("arm_set_zero_confirm_content"),
            parent=self,
        )
        box.yes_button.setText(self._t("joint_confirm_yes"))
        box.cancel_button.setText(self._t("joint_confirm_cancel"))
        if box.exec() != QtWidgets.QDialog.DialogCode.Accepted:
            self.arm_basic_page.append_log(self._t("arm_set_zero_log_cancel"))
            return

        arm_type = (
            self.appstate.get("selected_device_type")
            or self.appstate.get("sim_arm_type")
            or "dm"
        )
        self.arm_basic_page.set_zero_loading(True)
        self.arm_basic_page.append_log(
            self._t("arm_set_zero_log_start").format(model=arm_type.upper())
        )

        arm_worker = getattr(self, "arm_worker", None)
        if arm_worker is not None and arm_worker.isRunning():
            arm_worker.set_mode(ArmMode.SET_ZERO)
            return

        # 当前未绑定真实硬件线程时，按 DM / RS 对应流程进行离线演示反馈
        def _finish_demo():
            if arm_type == "dm":
                self.arm_basic_page.append_log(self._t("arm_set_zero_log_dm_demo"))
            else:
                self.arm_basic_page.append_log(self._t("arm_set_zero_log_rs_demo"))
            self.on_arm_set_zero_finished(True)

        QtCore.QTimer.singleShot(800, _finish_demo)

    def on_arm_set_zero_finished(self, success: bool) -> None:
        """设置零点完成回调（可直连 ArmControlThread.set_zero_is_success）。"""
        self.arm_basic_page.set_zero_loading(False)
        if success:
            self.arm_basic_page.append_log(self._t("arm_set_zero_log_ok"))
            InfoBar.success(
                self._t("arm_set_zero_ok_title"),
                detail=self._t("arm_set_zero_ok_detail"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
        else:
            self.arm_basic_page.append_log(self._t("arm_set_zero_log_fail"))
            InfoBar.error(
                self._t("arm_set_zero_fail_title"),
                detail=self._t("arm_set_zero_fail_detail"),
                parent=self,
                placement="top-right",
                timeout_ms=3500,
            )

    def _on_connect_requested(self) -> None:
        """根据连接页选择的设备/型号/端口创建并启动对应的 PySide6 控制线程。"""
        device = self.appstate.get("selected_device")
        arm_type = self.appstate.get("selected_device_type")
        channel = self.appstate.get("channel")

        if not device:
            InfoBar.warning(
                self._t("connect"),
                detail=self._t("connect_select_device"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return
        if not arm_type:
            InfoBar.warning(
                self._t("connect"),
                detail=self._t("connect_select_type"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return
        if not channel:
            InfoBar.warning(
                self._t("connect"),
                detail=self._t("connect_select_port"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        self.connect_page.append_log(
            f"[CONNECT] {self._t('connect_starting').format(channel=channel, device=device, arm_type=arm_type.upper())}"
        )

        if device == "arm":
            # 同步仿真模型与实机型号，保证 3D 渲染与碰撞模型一致
            self.appstate.set("sim_arm_type", arm_type)
            self._stop_arm_worker()
            selected_npz = self._resolve_selected_gravity_npz(arm_type)
            worker = ArmControlThread(channel, arm_type, parent=self, gravity_npz_path=selected_npz)
            worker.rebot_arm_joints_pos.connect(self.on_real_arm_joints_feedback)
            worker.rebot_arm_motors_telemetry.connect(self.arm_monitor_page.update_telemetry)
            worker.connected.connect(self._on_arm_worker_connected)
            worker.log_message.connect(self._on_arm_worker_log)
            worker.error_occurred.connect(self._on_worker_error)
            worker.set_zero_is_success.connect(self.on_arm_set_zero_finished)
            worker.move_end_to_pos_is_success.connect(self._on_arm_traj_finished)
            worker.static_collect_progress.connect(self.arm_static_id_page.set_progress)
            worker.static_collect_finished.connect(self._on_static_collect_finished)
            worker.motion_paused.connect(self._on_arm_motion_paused)
            worker.wait_change_mode.connect(
                lambda ok: self.appstate.set("change_mode_enabled", bool(ok))
            )
            worker.mode_changed.connect(self._on_arm_mode_changed)
            self.arm_worker = worker
            worker.start()
        elif device == "motor":
            self._stop_motor_worker()
            worker = MotorControlThread(channel, arm_type, parent=self)
            worker.connected.connect(self._on_motor_worker_connected)
            worker.log_message.connect(self.connect_page.append_log)
            worker.error_occurred.connect(self._on_worker_error)
            self.motor_worker = worker
            worker.start()

    def _on_disconnect_requested(self) -> None:
        """自动检测所有已创建的控制线程并统一安全断开。"""
        has_arm = self.arm_worker is not None or bool(self.appstate.get("arm_connected"))
        has_motor = self.motor_worker is not None or bool(self.appstate.get("motor_connected"))
        if not has_arm and not has_motor:
            return

        if has_arm and self.appstate.get("arm_connected") and not self.appstate.get("change_mode_enabled"):
            msg = self._t("connect_wait_mode_exit")
            self.connect_page.append_log(f"[WARN] {msg}")
            InfoBar.warning(
                self._t("disconnect"),
                detail=msg,
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        stopped: list[str] = []
        if has_arm:
            if self.arm_worker is not None and self.arm_worker.isRunning():
                # 非阻塞停止：机械臂在后台线程平滑插值回零，期间 3D 仿真继续实时跟随、不卡界面
                self.connect_page.connect_btn.setEnabled(False)
                self.connect_page.append_log(
                    "[DISCONNECT] Smoothly interpolating ArmControlThread to zero before disconnecting..."
                )
                self.arm_worker.request_stop()
            else:
                self._stop_arm_worker()
                self.appstate.set("arm_connected", False)
            stopped.append("ArmControlThread")
        if has_motor:
            self._stop_motor_worker()
            self.appstate.set("motor_connected", False)
            stopped.append("MotorControlThread")

        threads_str = ", ".join(stopped)
        if not (has_arm and self.arm_worker is not None):
            self.connect_page.append_log(f"[DISCONNECT] Stopped threads: {threads_str}")
            InfoBar.error(
                self._t("disconnect_title"),
                detail=f"{self._t('disconnect_detail').format(channel=self.appstate.get('channel'))} ({threads_str})",
                parent=self,
                placement="top-right",
                timeout_ms=1500,
            )

    def _stop_arm_worker(self) -> None:
        worker = self.arm_worker
        if worker is not None:
            self.arm_worker = None
            if worker.isRunning():
                worker.stop()
            worker.deleteLater()

    def _stop_motor_worker(self) -> None:
        worker = self.motor_worker
        if worker is not None:
            self.motor_worker = None
            if worker.isRunning():
                worker.stop()
            worker.deleteLater()

    def _on_arm_worker_connected(self, status_msg: str) -> None:
        channel = self.appstate.get("channel")
        self.connect_page.append_log(f"[ARM] {status_msg}")
        if status_msg == "连接成功":
            self.appstate.set("arm_connected", True)
            InfoBar.success(
                self._t("connect_ok_title"),
                detail=self._t("connect_ok_detail").format(channel=channel),
                parent=self,
                placement="top-right",
                timeout_ms=1500,
            )
        elif status_msg == "连接失败":
            self._stop_arm_worker()
            self.connect_page.connect_btn.setEnabled(True)
            self.appstate.set("arm_connected", False)
            InfoBar.error(
                self._t("connect_fail_title"),
                detail=self._t("connect_fail_detail").format(channel=channel),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
        elif status_msg == "断开连接":
            self._stop_arm_worker()
            self.connect_page.connect_btn.setEnabled(True)
            self.appstate.set("arm_connected", False)
            InfoBar.error(
                self._t("disconnect_title"),
                detail=f"{self._t('disconnect_detail').format(channel=channel)} (ArmControlThread)",
                parent=self,
                placement="top-right",
                timeout_ms=1500,
            )

    def _on_motor_worker_connected(self, status_msg: str) -> None:
        channel = self.appstate.get("channel")
        self.connect_page.append_log(f"[MOTOR] {status_msg}")
        if status_msg == "连接成功":
            self.appstate.set("motor_connected", True)
            InfoBar.success(
                self._t("connect_ok_title"),
                detail=self._t("connect_ok_detail").format(channel=channel),
                parent=self,
                placement="top-right",
                timeout_ms=1500,
            )
        elif status_msg == "连接失败":
            self._stop_motor_worker()
            self.appstate.set("motor_connected", False)
            InfoBar.error(
                self._t("connect_fail_title"),
                detail=self._t("connect_fail_detail").format(channel=channel),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
        elif status_msg == "断开连接":
            self.appstate.set("motor_connected", False)

    def _on_arm_worker_log(self, message: str) -> None:
        self.connect_page.append_log(message)
        if "[SET_ZERO]" in message:
            self.arm_basic_page.append_log(message)
        if (
            "[STATIC_ID]" in message
            or (
                self.appstate.get("collect_static_data")
                and any(tag in message for tag in ("[PAUSE]", "[RESUME]", "[CANCEL]", "[RETURN_ZERO]", "[ERROR]"))
            )
        ):
            self.arm_static_id_page.append_log(message)

    def _on_worker_error(self, err: str) -> None:
        self.connect_page.append_log(f"[ERROR] {err}")
        InfoBar.error(
            self._t("connect_fail_title"),
            detail=err,
            parent=self,
            placement="top-right",
            timeout_ms=3000,
        )

    def _on_arm_traj_finished(self, ok: bool) -> None:
        self.arm_trajectory_page.set_status_key("traj_status_done" if ok else "traj_status_ready")
        if ok:
            self.arm_trajectory_page.append_log(self._t("traj_log_done"))

    def _on_arm_mode_changed(self, mode_str: str) -> None:
        """同步控制线程模式状态到重力补偿页按钮（回 Home 期间锁定，回到 IDLE 后解锁）。"""
        if mode_str == ArmMode.GRAVITY.value:
            self.arm_gravity_page.set_gravity_active(True)
        elif mode_str == ArmMode.RETURN_ZERO.value:
            self.arm_gravity_page.set_returning_home()
        else:
            self.arm_gravity_page.set_gravity_active(False)

    def _on_gravity_toggle_requested(self, enable: bool) -> None:
        """开启或关闭机械臂重力补偿模式（关闭时切回 ArmMode.IDLE 并平滑插值回零）。"""
        if not self.appstate.get("arm_connected") or self.arm_worker is None or not self.arm_worker.isRunning():
            self.arm_gravity_page.set_gravity_active(False)
            InfoBar.warning(
                self._t("nav_arm_gravity"),
                detail=self._t("gravity_not_connected"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        if enable:
            if not self.appstate.get("change_mode_enabled"):
                InfoBar.warning(
                    self._t("nav_arm_gravity"),
                    detail=self._t("gravity_mode_busy"),
                    parent=self,
                    placement="top-right",
                    timeout_ms=2500,
                )
                return
            self.arm_worker.set_mode(ArmMode.GRAVITY)
            self.arm_gravity_page.set_gravity_active(True)
            self.connect_page.append_log("[GRAVITY] Gravity compensation enabled")
            InfoBar.success(
                self._t("gravity_started_title"),
                detail=self._t("gravity_started_detail"),
                parent=self,
                placement="top-right",
                timeout_ms=2000,
            )
        else:
            self.arm_worker.set_mode(ArmMode.IDLE)
            self.arm_gravity_page.set_returning_home()
            self.connect_page.append_log("[GRAVITY] Gravity compensation disabled, returning to zero")
            InfoBar.info(
                self._t("gravity_stopped_title"),
                detail=self._t("gravity_stopped_detail"),
                parent=self,
                placement="top-right",
                timeout_ms=2000,
            )

    def _on_arm_motion_paused(self, paused: bool) -> None:
        if self.appstate.get("collect_static_data"):
            self.arm_static_id_page.update_collect_state(True, paused=bool(paused))

    def _on_static_collect_requested(self) -> None:
        """启动实机静力学参数双向采集，锁定采集按钮直到采集完成或结束回零。"""
        if not self.appstate.get("arm_connected") or self.arm_worker is None or not self.arm_worker.isRunning():
            InfoBar.warning(
                self._t("nav_arm_static_id"),
                detail=self._t("static_id_not_connected"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        if not self.appstate.get("change_mode_enabled"):
            InfoBar.warning(
                self._t("nav_arm_static_id"),
                detail=self._t("gravity_mode_busy"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        arm_type = (
            self.appstate.get("selected_device_type")
            or self.appstate.get("sim_arm_type")
            or "dm"
        )
        self.appstate.set("collect_static_data", True)
        self.arm_static_id_page.set_progress(0, 0)
        self.arm_static_id_page.update_collect_state(True, paused=False)
        self.arm_worker.start_static_collection()
        InfoBar.info(
            self._t("static_id_started_title"),
            detail=self._t("static_id_started_detail").format(model=arm_type.upper()),
            parent=self,
            placement="top-right",
            timeout_ms=2500,
        )

    def _on_static_pause_requested(self) -> None:
        if self.arm_worker is not None and self.arm_worker.isRunning() and self.appstate.get("collect_static_data"):
            self.arm_worker.pause_motion()
            self.arm_static_id_page.update_collect_state(True, paused=True)

    def _on_static_resume_requested(self) -> None:
        if self.arm_worker is not None and self.arm_worker.isRunning() and self.appstate.get("collect_static_data"):
            self.arm_worker.resume_motion()
            self.arm_static_id_page.update_collect_state(True, paused=False)

    def _on_static_stop_requested(self) -> None:
        if self.arm_worker is not None and self.arm_worker.isRunning() and self.appstate.get("collect_static_data"):
            self.arm_static_id_page.update_collect_state(True, stopping=True)
            self.arm_worker.cancel_motion()

    def _current_arm_key(self) -> str:
        return get_arm_spec(
            self.appstate.get("selected_device_type")
            or self.appstate.get("sim_arm_type")
            or "dm"
        ).key

    def _resolve_selected_gravity_npz(self, arm_type: str) -> Path:
        arm_key = get_arm_spec(arm_type).key
        src = self._gravity_source_by_arm.get(arm_key, "old")
        if src == "new":
            res = self._new_static_result_by_arm.get(arm_key)
            if res and res["npz"].exists():
                return res["npz"]
        active_npz, _ = resolve_active_static_paths(arm_key)
        return active_npz

    def _sync_static_id_ui_state(self, arm_type: str) -> None:
        arm_key = get_arm_spec(arm_type).key
        new_res = self._new_static_result_by_arm.get(arm_key)
        if new_res is None or not new_res["npz"].exists():
            # 若磁盘上存在上次应用保存的独立新参数文件，自动加载供查看与切换（不影响自带默认 .npz）
            applied_npz, applied_png = resolve_applied_static_paths(arm_key)
            if applied_npz is not None:
                new_res = {"npz": applied_npz, "png": applied_png} if applied_png else {"npz": applied_npz}
                self._new_static_result_by_arm[arm_key] = new_res

        new_npz = new_res["npz"] if (new_res and new_res["npz"].exists()) else None
        new_png = (
            new_res.get("png")
            if (new_res and new_res.get("png") is not None and new_res["png"].exists())
            else None
        )
        self.arm_static_id_page.load_static_params(arm_key, new_npz=new_npz, new_png=new_png)

        has_new_csv = (
            find_latest_new_csv(
                arm_key, session_csv=self._last_static_csv_by_arm.get(arm_key)
            )
            is not None
        )
        self.arm_static_id_page.set_has_new_csv(has_new_csv)

        has_new_res = new_npz is not None
        self.arm_gravity_page.set_new_result_available(has_new_res)
        selected_src = self._gravity_source_by_arm.get(arm_key, "old")
        active_npz = self._resolve_selected_gravity_npz(arm_key)
        ts_str = format_file_timestamp(active_npz)
        display_name = f"{active_npz.name} ({ts_str})" if ts_str else active_npz.name
        self.arm_gravity_page.set_selected_source(selected_src, file_name=display_name)

    def _on_gravity_source_changed(self, source: str) -> None:
        """重力补偿开启前切换旧/新辨识参数，运行中严禁切换。"""
        arm_key = self._current_arm_key()
        if self.arm_gravity_page.is_gravity_active:
            self.arm_gravity_page.set_selected_source(self._gravity_source_by_arm.get(arm_key, "old"))
            InfoBar.warning(
                self._t("nav_arm_gravity"),
                detail=self._t("gravity_param_locked"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        target_npz = self._resolve_selected_gravity_npz(arm_key)
        if source == "new":
            res = self._new_static_result_by_arm.get(arm_key)
            if not res or not res["npz"].exists():
                self.arm_gravity_page.set_selected_source("old")
                return
            target_npz = res["npz"]
        else:
            target_npz, _ = resolve_active_static_paths(arm_key)

        if self.arm_worker is not None and self.arm_worker.isRunning():
            if not self.arm_worker.reload_gravity_model(target_npz):
                self.arm_gravity_page.set_selected_source(self._gravity_source_by_arm.get(arm_key, "old"))
                InfoBar.warning(
                    self._t("nav_arm_gravity"),
                    detail=self._t("gravity_param_locked"),
                    parent=self,
                    placement="top-right",
                    timeout_ms=2500,
                )
                return

        self._gravity_source_by_arm[arm_key] = source
        ts_str = format_file_timestamp(target_npz)
        display_name = f"{target_npz.name} ({ts_str})" if ts_str else target_npz.name
        self.arm_gravity_page.set_selected_source(source, file_name=display_name)
        InfoBar.success(
            self._t("gravity_param_switched_title"),
            detail=target_npz.name,
            parent=self,
            placement="top-right",
            timeout_ms=2000,
        )

    def _on_static_collect_finished(self, completed: bool, summary: str, saved_path: str) -> None:
        self.appstate.set("collect_static_data", False)
        self.arm_static_id_page.update_collect_state(False)
        arm_key = self._current_arm_key()
        if saved_path:
            self._last_static_csv_by_arm[arm_key] = Path(saved_path)
        has_new_csv = (
            find_latest_new_csv(
                arm_key, session_csv=self._last_static_csv_by_arm.get(arm_key)
            )
            is not None
        )
        self.arm_static_id_page.set_has_new_csv(has_new_csv)
        if completed:
            InfoBar.success(
                self._t("static_id_done_title"),
                detail=summary,
                parent=self,
                placement="top-right",
                timeout_ms=3000,
            )
        else:
            InfoBar.info(
                self._t("static_id_stopped_title"),
                detail=summary,
                parent=self,
                placement="top-right",
                timeout_ms=3000,
            )

    def _on_static_identify_requested(self) -> None:
        """检测到新的采集数据后，启动后台线程执行静力学参数辨识并生成验证图表。"""
        if self.static_id_worker is not None and self.static_id_worker.isRunning():
            return

        arm_key = self._current_arm_key()
        csv_file = find_latest_new_csv(
            arm_key, session_csv=self._last_static_csv_by_arm.get(arm_key)
        )
        if csv_file is None:
            self.arm_static_id_page.set_has_new_csv(False)
            InfoBar.warning(
                self._t("static_id_identify_btn"),
                detail=self._t("static_id_no_new_data"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        spec = get_arm_spec(arm_key)
        urdf_path = resource_path(spec.dynamics_urdf)
        out_dir = writable_path(spec.gravity_npz).parent

        self.arm_static_id_page.set_identifying(True)
        self.arm_static_id_page.append_log(
            f"[IDENTIFY] Starting static identification ({arm_key.upper()}) from {csv_file.name}..."
        )
        worker = StaticIdentifyThread(
            arm_type=arm_key,
            csv_path=csv_file,
            urdf_path=urdf_path,
            out_dir=out_dir,
            method="robust_wls",
            parent=self,
        )
        worker.log_message.connect(self.arm_static_id_page.append_log)
        worker.log_message.connect(self.connect_page.append_log)
        worker.finished_result.connect(self._on_static_identify_finished)
        self.static_id_worker = worker
        worker.start()

    def _on_static_identify_finished(self, ok: bool, result: dict) -> None:
        self.arm_static_id_page.set_identifying(False)
        if self.static_id_worker is not None:
            self.static_id_worker.deleteLater()
            self.static_id_worker = None

        if not ok:
            InfoBar.error(
                self._t("static_id_fail_id_title"),
                detail=str(result.get("error", "")),
                parent=self,
                placement="top-right",
                timeout_ms=3500,
            )
            return

        arm_key = result["arm_type"]
        npz_path = Path(result["npz_path"])
        png_path = Path(result["png_path"])
        self._new_static_result_by_arm[arm_key] = {"npz": npz_path, "png": png_path}

        if arm_key == self._current_arm_key():
            self.arm_static_id_page.set_new_result(npz_path, png_path, switch_to_new=True)
            self.arm_gravity_page.set_new_result_available(True)

        InfoBar.success(
            self._t("static_id_done_id_title"),
            detail=f"RMSE={result['rmse']:.4f} N·m ({result['n_poses']} poses)",
            parent=self,
            placement="top-right",
            timeout_ms=3500,
        )

    def _on_static_export_result_requested(self) -> None:
        """导出当前正在查看的静力学辨识结果 (.npz)，若配套验证图 .png 存在则同目录一并导出。"""
        src_npz, src_png = self.arm_static_id_page.current_viewed_result_paths()
        if src_npz is None or not src_npz.exists():
            InfoBar.warning(
                self._t("static_id_export_result_btn"),
                detail=self._t("static_id_export_result_no_file"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        default_dest = str(Path.home() / src_npz.name)
        dest_str, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            self._t("static_id_export_result_dialog_title"),
            default_dest,
            "NPZ Files (*.npz);;All Files (*)",
        )
        if not dest_str:
            return

        try:
            dest_npz = Path(dest_str)
            if dest_npz.suffix.lower() != ".npz":
                dest_npz = dest_npz.with_suffix(".npz")
            shutil.copy2(src_npz, dest_npz)
            exported_msg = str(dest_npz)
            if src_png is not None and src_png.exists():
                dest_png = dest_npz.with_suffix(".png")
                shutil.copy2(src_png, dest_png)
                exported_msg = f"{dest_npz.name} + {dest_png.name}"
            self.arm_static_id_page.append_log(f"[EXPORT] Saved static ID result -> {dest_npz}")
            InfoBar.success(
                self._t("static_id_export_ok_title"),
                detail=exported_msg,
                parent=self,
                placement="top-right",
                timeout_ms=3000,
            )
        except Exception as e:
            self.arm_static_id_page.append_log(f"[ERROR] Export static ID result failed: {e}")
            InfoBar.error(
                self._t("static_id_export_fail_title"),
                detail=str(e),
                parent=self,
                placement="top-right",
                timeout_ms=3500,
            )

    def _on_static_export_requested(self) -> None:
        """通过跨平台系统保存对话框导出最新采集的静力学 CSV 数据。"""
        spec = get_arm_spec(
            self.appstate.get("selected_device_type")
            or self.appstate.get("sim_arm_type")
            or "dm"
        )
        candidates = [
            self._last_static_csv_by_arm.get(spec.key),
            find_latest_collected_csv(spec.key),
            writable_path(spec.static_out_csv),
            resource_path(spec.static_out_csv),
        ]
        src_file = next((p for p in candidates if p is not None and p.exists()), None)
        if src_file is None:
            InfoBar.warning(
                self._t("static_id_export_btn"),
                detail=self._t("static_id_export_no_file"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return

        default_dest = str(Path.home() / src_file.name)
        dest_str, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            self._t("static_id_export_dialog_title"),
            default_dest,
            "CSV Files (*.csv);;All Files (*)",
        )
        if not dest_str:
            return

        try:
            shutil.copy2(src_file, dest_str)
            self.arm_static_id_page.append_log(f"[EXPORT] Saved {src_file.name} -> {dest_str}")
            InfoBar.success(
                self._t("static_id_export_ok_title"),
                detail=dest_str,
                parent=self,
                placement="top-right",
                timeout_ms=3000,
            )
        except Exception as e:
            self.arm_static_id_page.append_log(f"[ERROR] Export CSV failed: {e}")
            InfoBar.error(
                self._t("static_id_export_fail_title"),
                detail=str(e),
                parent=self,
                placement="top-right",
                timeout_ms=3500,
            )

    def _on_real_home_requested(self) -> None:
        """关节控制页点击 Home 归零且实机已连接时，下发 ArmMode.RETURN_ZERO 平滑回零。"""
        if self.arm_worker is not None and self.arm_worker.isRunning():
            self.arm_worker.set_mode(ArmMode.RETURN_ZERO)
            self.connect_page.append_log("[HOME] Returning real arm to Home (zero)")
            InfoBar.info(
                self._t("joint_home_sent_title"),
                detail=self._t("joint_home_sent_detail"),
                parent=self,
                placement="top-right",
                timeout_ms=2000,
            )

    def _on_real_joints_move_requested(self, positions: list[float]) -> None:
        """收到用户确认后的实机关节移动指令。"""
        if not self.appstate.get("change_mode_enabled"):
            InfoBar.warning(
                self._t("nav_arm_control"),
                detail=self._t("gravity_mode_busy"),
                parent=self,
                placement="top-right",
                timeout_ms=2500,
            )
            return
        summary = ", ".join(f"J{i + 1}={v:.2f}" for i, v in enumerate(positions))
        self.connect_page.append_log(self._t("joint_log_confirmed").format(summary=summary))
        if self.arm_worker is not None and self.arm_worker.isRunning():
            self.arm_worker.move_joints(positions)
        InfoBar.info(
            self._t("joint_move_sent_title"),
            detail=f"{self._t('joint_move_sent_detail')} ({summary})",
            parent=self,
            placement="top-right",
            timeout_ms=2000,
        )

    def translate_ui(self) -> None:
        for widget, key in self._shell_i18n.items():
            set_widget_text(widget, self._t(key))
        for page in self._pages.values():
            page.retranslate()
        self.link_btn.setMinimumWidth(self.link_btn.sizeHint().width() + 8)
