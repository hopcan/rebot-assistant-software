from __future__ import annotations

from pathlib import Path

import numpy as np
from fluentpy import AccentButton, Button, FluentScrollBar, HeaderCardWidget, TextEdit
from fluentpy.qt import QtCore, QtGui, QtWidgets, Signal

from core.app_state import AppState
from core.config import get_arm_spec
from ctrl.static_identifier import format_file_timestamp, resolve_active_static_paths
from ui.pages.base_page import BasePage, make_caption


class _ChartPreviewLabel(QtWidgets.QLabel):
    """自适应宽度的验证图表显示控件，支持点击弹出原图放大预览。"""

    clicked = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self._orig_pixmap: QtGui.QPixmap | None = None
        self.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.setMinimumHeight(260)
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)

    def set_chart_image(self, png_path: Path | None, empty_text: str) -> None:
        if png_path is not None and png_path.exists():
            pm = QtGui.QPixmap(str(png_path))
            if not pm.isNull():
                self._orig_pixmap = pm
                self._update_scaled()
                return
        self._orig_pixmap = None
        self.setPixmap(QtGui.QPixmap())
        self.setText(empty_text)

    def has_chart(self) -> bool:
        return self._orig_pixmap is not None and not self._orig_pixmap.isNull()

    def original_pixmap(self) -> QtGui.QPixmap | None:
        return self._orig_pixmap

    def _update_scaled(self) -> None:
        if self._orig_pixmap is None or self._orig_pixmap.isNull():
            return
        avail_w = max(360, self.width() - 8)
        scaled = self._orig_pixmap.scaledToWidth(
            avail_w, QtCore.Qt.TransformationMode.SmoothTransformation
        )
        self.setPixmap(scaled)
        self.setMinimumHeight(min(scaled.height(), 680))

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if self._orig_pixmap is not None:
            self._update_scaled()

    def mousePressEvent(self, event) -> None:
        if event.button() == QtCore.Qt.MouseButton.LeftButton and self.has_chart():
            self.clicked.emit()
        super().mousePressEvent(event)


class ArmStaticIdPage(BasePage):
    """机械臂静力学参数辨识页面：新/旧参数展示、验证图表对比、数据采集与辨识控制、实时日志。"""

    collect_requested = Signal()
    pause_requested = Signal()
    resume_requested = Signal()
    stop_requested = Signal()
    export_requested = Signal()
    identify_requested = Signal()
    export_result_requested = Signal()

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "nav_arm_static_id", "arm_static_id_page_detail", parent=parent)
        self._arm_type: str = "dm"
        self._view_mode: str = "old"  # "old" | "new"
        self._old_npz: Path | None = None
        self._old_png: Path | None = None
        self._new_npz: Path | None = None
        self._new_png: Path | None = None

        self._collecting: bool = False
        self._paused: bool = False
        self._stopping: bool = False
        self._identifying: bool = False
        self._has_new_csv: bool = False
        self._progress_done: int = 0
        self._progress_total: int = 0

        # ── 左侧卡片：静力学参数详情（支持旧/新结果切换） ──
        self.params_card = HeaderCardWidget(self.t("static_id_params_card"))
        self.params_card.header_widget.setFixedHeight(52)
        self.params_card.view.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Expanding,
        )
        self.register_i18n(self.params_card, "static_id_params_card")

        view_row = QtWidgets.QHBoxLayout()
        view_row.setSpacing(8)
        self.view_old_btn = Button(self.t("static_id_view_old"))
        self.view_old_btn.setCheckable(True)
        self.view_old_btn.setChecked(True)
        self.register_i18n(self.view_old_btn, "static_id_view_old")

        self.view_new_btn = Button(self.t("static_id_view_new"))
        self.view_new_btn.setCheckable(True)
        self.view_new_btn.setEnabled(False)
        self.register_i18n(self.view_new_btn, "static_id_view_new")

        self._view_group = QtWidgets.QButtonGroup(self)
        self._view_group.setExclusive(True)
        self._view_group.addButton(self.view_old_btn)
        self._view_group.addButton(self.view_new_btn)
        self.view_old_btn.clicked.connect(lambda: self.set_result_view("old"))
        self.view_new_btn.clicked.connect(lambda: self.set_result_view("new"))

        view_row.addWidget(self.view_old_btn)
        view_row.addWidget(self.view_new_btn)
        view_row.addStretch(1)
        self.params_card.body_layout.addLayout(view_row)

        self.file_label = make_caption("", muted=True)
        self.params_card.body_layout.addWidget(self.file_label)

        self.params_view = TextEdit()
        self.params_view.setReadOnly(True)
        self.params_view.setMinimumHeight(380)
        self.params_view.setVerticalScrollBar(FluentScrollBar(parent=self.params_view))
        self.params_view.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        mono_font = self.params_view.font()
        mono_font.setFamily("Consolas")
        mono_font.setPointSize(10)
        self.params_view.setFont(mono_font)
        self.params_card.body_layout.addWidget(self.params_view, 1)

        # ── 右侧卡片：数据采集 + 静力学辨识控制 ──
        self.ctrl_card = HeaderCardWidget(self.t("static_id_ctrl_card"))
        self.ctrl_card.header_widget.setFixedHeight(52)
        self.ctrl_card.setMinimumWidth(250)
        self.register_i18n(self.ctrl_card, "static_id_ctrl_card")

        self.collect_state_label = make_caption("", muted=True)
        self.ctrl_card.body_layout.addWidget(self.collect_state_label)

        self.progress_label = make_caption("", muted=True)
        self.ctrl_card.body_layout.addWidget(self.progress_label)

        self.ctrl_card.body_layout.addStretch(1)

        btn_layout = QtWidgets.QVBoxLayout()
        btn_layout.setSpacing(10)

        self.collect_btn = AccentButton(self.t("static_id_collect_btn"))
        self.collect_btn.clicked.connect(self.collect_requested.emit)
        btn_layout.addWidget(self.collect_btn)

        self.pause_btn = Button(self.t("static_id_pause_btn"))
        self.pause_btn.clicked.connect(self.pause_requested.emit)
        self.register_i18n(self.pause_btn, "static_id_pause_btn")
        btn_layout.addWidget(self.pause_btn)

        self.resume_btn = Button(self.t("static_id_resume_btn"))
        self.resume_btn.clicked.connect(self.resume_requested.emit)
        self.register_i18n(self.resume_btn, "static_id_resume_btn")
        btn_layout.addWidget(self.resume_btn)

        self.stop_btn = Button(self.t("static_id_stop_btn"))
        self.stop_btn.clicked.connect(self.stop_requested.emit)
        self.register_i18n(self.stop_btn, "static_id_stop_btn")
        btn_layout.addWidget(self.stop_btn)

        self.export_btn = Button(self.t("static_id_export_btn"))
        self.export_btn.clicked.connect(self.export_requested.emit)
        self.register_i18n(self.export_btn, "static_id_export_btn")
        btn_layout.addWidget(self.export_btn)

        # 分隔线后放辨识与应用按钮
        divider = QtWidgets.QFrame()
        divider.setFrameShape(QtWidgets.QFrame.Shape.HLine)
        divider.setStyleSheet("color: rgba(128, 128, 128, 0.25);")
        btn_layout.addWidget(divider)

        self.identify_btn = AccentButton(self.t("static_id_identify_btn"))
        self.identify_btn.clicked.connect(self.identify_requested.emit)
        btn_layout.addWidget(self.identify_btn)

        self.export_result_btn = Button(self.t("static_id_export_result_btn"))
        self.export_result_btn.clicked.connect(self.export_result_requested.emit)
        self.register_i18n(self.export_result_btn, "static_id_export_result_btn")
        btn_layout.addWidget(self.export_result_btn)

        self.ctrl_card.body_layout.addLayout(btn_layout)

        # ── 上方水平 3:1 主布局 ──
        main_row = QtWidgets.QHBoxLayout()
        main_row.setSpacing(16)
        main_row.addWidget(self.params_card, 3)
        main_row.addWidget(self.ctrl_card, 1)
        self.body.addLayout(main_row, 1)

        # ── 中间全宽验证图表卡片（支持点击放大预览） ──
        self.chart_card = HeaderCardWidget(self.t("static_id_chart_card"))
        self.chart_card.header_widget.setFixedHeight(52)
        self.register_i18n(self.chart_card, "static_id_chart_card")

        self.chart_hint_label = make_caption(self.t("static_id_chart_hint"), muted=True)
        self.register_i18n(self.chart_hint_label, "static_id_chart_hint")
        self.chart_card.body_layout.addWidget(self.chart_hint_label)

        self.chart_label = _ChartPreviewLabel()
        self.chart_label.clicked.connect(self._open_chart_zoom_dialog)
        self.chart_card.body_layout.addWidget(self.chart_label)
        self.body.addWidget(self.chart_card)

        # ── 下方全宽实时采集与辨识日志卡片 ──
        self.log_card = HeaderCardWidget(self.t("static_id_log_card"))
        self.log_card.header_widget.setFixedHeight(52)
        self.register_i18n(self.log_card, "static_id_log_card")
        self.log_area = self.create_log_area("static_id_log_area", min_height=150)
        self.log_card.body_layout.addWidget(self.log_area)
        self.body.addWidget(self.log_card)

        self.load_static_params(self.appstate.get("sim_arm_type"))
        self.update_collect_state(bool(self.appstate.get("collect_static_data")))

    def load_static_params(
        self,
        arm_type: str,
        *,
        new_npz: Path | None = None,
        new_png: Path | None = None,
    ) -> None:
        """加载当前型号的旧（生效）结果及可选的新辨识结果，并刷新展示。"""
        spec = get_arm_spec(arm_type)
        self._arm_type = spec.key
        self._old_npz, self._old_png = resolve_active_static_paths(spec.key)
        self._new_npz = Path(new_npz) if new_npz is not None else None
        self._new_png = Path(new_png) if new_png is not None else None

        has_new = self._new_npz is not None and self._new_npz.exists()
        self.view_new_btn.setEnabled(has_new)
        if not has_new:
            self._view_mode = "old"
        self.view_old_btn.setChecked(self._view_mode == "old")
        self.view_new_btn.setChecked(self._view_mode == "new")
        self._render_current_view()
        self._refresh_control_widgets()

    def set_new_result(self, npz_path: Path | None, png_path: Path | None, *, switch_to_new: bool = True) -> None:
        """设置本次新辨识结果路径，并可选自动切换到新结果视图。"""
        self._new_npz = Path(npz_path) if npz_path is not None else None
        self._new_png = Path(png_path) if png_path is not None else None
        has_new = self._new_npz is not None and self._new_npz.exists()
        self.view_new_btn.setEnabled(has_new)
        if has_new and switch_to_new:
            self._view_mode = "new"
        elif not has_new:
            self._view_mode = "old"
        self.view_old_btn.setChecked(self._view_mode == "old")
        self.view_new_btn.setChecked(self._view_mode == "new")
        self._render_current_view()
        self._refresh_control_widgets()

    def set_result_view(self, mode: str) -> None:
        """在 'old'（当前生效）与 'new'（本次新辨识）之间切换参数与验证图表。"""
        has_new = self._new_npz is not None and self._new_npz.exists()
        self._view_mode = "new" if (mode == "new" and has_new) else "old"
        self.view_old_btn.setChecked(self._view_mode == "old")
        self.view_new_btn.setChecked(self._view_mode == "new")
        self._render_current_view()

    def set_has_new_csv(self, has_new: bool) -> None:
        self._has_new_csv = bool(has_new)
        self._refresh_control_widgets()

    def set_identifying(self, running: bool) -> None:
        self._identifying = bool(running)
        self._refresh_control_widgets()

    def current_viewed_result_paths(self) -> tuple[Path | None, Path | None]:
        """返回当前页面正在查看的辨识结果 (.npz, .png) 路径。"""
        if self._view_mode == "new" and self._new_npz is not None and self._new_npz.exists():
            return self._new_npz, self._new_png
        return self._old_npz, self._old_png

    def _render_current_view(self) -> None:
        npz_file, png_file = self.current_viewed_result_paths()

        ts_str = format_file_timestamp(npz_file)
        if npz_file is not None:
            path_display = f"{npz_file.name}  ({ts_str})" if ts_str else npz_file.name
        else:
            path_display = "-"
        self.file_label.setText(self.t("static_id_file_label").format(path=path_display))

        if npz_file is None or not npz_file.exists():
            self.params_view.setPlainText(self.t("static_id_load_err").format(err=path_display))
        else:
            try:
                data = np.load(str(npz_file), allow_pickle=True)
                lines = self._format_npz_content(self._arm_type.upper(), data, ts_str=ts_str)
                self.params_view.setPlainText("\n".join(lines))
            except Exception as e:
                self.params_view.setPlainText(self.t("static_id_load_err").format(err=e))

        self.chart_label.set_chart_image(png_file, self.t("static_id_chart_empty"))
        self.chart_hint_label.setVisible(self.chart_label.has_chart())

    def _open_chart_zoom_dialog(self) -> None:
        pm = self.chart_label.original_pixmap()
        if pm is None or pm.isNull():
            return
        dlg = QtWidgets.QDialog(self.window())
        dlg.setWindowTitle(self.t("static_id_chart_card"))
        dlg.resize(1100, 760)
        lay = QtWidgets.QVBoxLayout(dlg)
        scroll = QtWidgets.QScrollArea(dlg)
        scroll.setWidgetResizable(True)
        lbl = QtWidgets.QLabel()
        lbl.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        lbl.setPixmap(pm)
        scroll.setWidget(lbl)
        lay.addWidget(scroll)
        dlg.exec()

    def _format_npz_content(self, model_name: str, data, *, ts_str: str = "") -> list[str]:
        is_en = self.appstate.get("language") == "en"
        param_mode = str(data["param_mode"]) if "param_mode" in data.files else "-"
        data_source = str(data["data_source"]) if "data_source" in data.files else "-"
        has_offset = bool(data["has_offset"]) if "has_offset" in data.files else False
        rmse = float(data["rmse"]) if "rmse" in data.files else None
        created_at = str(data["created_at"]) if "created_at" in data.files else ts_str

        if is_en:
            static_param_desc = (
                ("m", "mass, kg"),
                ("m·cx", "X first moment, kg·m"),
                ("m·cy", "Y first moment, kg·m"),
                ("m·cz", "Z first moment, kg·m"),
            )
            lines = [
                "========== Basic Info ==========",
                f"Arm Model   : {model_name}",
                f"Timestamp   : {created_at or '-'}",
                f"Data Source : {data_source}  # Real-arm static identification dataset",
                f"Param Mode  : {param_mode}  # Independent gravity base parameters (QR)",
                f"Has Offset  : {has_offset}  # Include constant joint torque bias",
                "Formula     : tau_g(q) = Y_g(q) @ pi_hat + offset  (Unit: N·m)",
            ]
            if rmse is not None:
                lines.append(f"Total RMSE  : {rmse:.6f} N·m  # Overall torque fit error (lower is better)")
        else:
            static_param_desc = (
                ("m", "连杆质量, kg"),
                ("m·cx", "X向质心一阶矩, kg·m"),
                ("m·cy", "Y向质心一阶矩, kg·m"),
                ("m·cz", "Z向质心一阶矩, kg·m"),
            )
            lines = [
                "========== 基本信息 ==========",
                f"机械臂型号  : {model_name}",
                f"文件时间戳  : {created_at or '-'}",
                f"数据来源    : {data_source}  # 实机静态多姿态采集辨识",
                f"参数模式    : {param_mode}  # QR 分解选取的独立可辨识重力基参数",
                f"启用偏置    : {'是' if has_offset else '否'}  # 前馈输出是否叠加各关节常值力矩偏置",
                "前馈公式    : tau_g(q) = Y_g(q) @ pi_hat + offset  (单位: N·m)",
            ]
            if rmse is not None:
                lines.append(f"总拟合误差  : {rmse:.6f} N·m  # 全局力矩均方根误差 RMSE（越小越准）")

        if "idx_g" in data.files and "pi_hat" in data.files:
            idx_g = np.asarray(data["idx_g"], dtype=int).ravel()
            pi_hat = np.asarray(data["pi_hat"], dtype=float).ravel()
            n_g = min(len(idx_g), len(pi_hat))
            lines.append("")
            if is_en:
                lines.append(f"========== 1. Gravity Base Parameters pi_hat (n={n_g}) ==========")
                lines.append("# Identified independent inertial base parameters used in Y_g(q) @ pi_hat")
            else:
                lines.append(f"========== 一、重力基参数 pi_hat (共 {n_g} 项) ==========")
                lines.append("# 实机辨识得到的独立可辨识重力基参数（用于计算 Y_g(q) @ pi_hat）")
            for i in range(n_g):
                col = int(idx_g[i])
                link_id = col // 4 + 1
                sym, desc = static_param_desc[col % 4]
                note = (
                    f"Link{link_id} {sym} ({desc}, col={col})"
                    if is_en
                    else f"连杆{link_id} {sym} ({desc}, 列号={col})"
                )
                lines.append(f"  pi_hat[{i:2d}] = {pi_hat[i]:+.6f}   # {note}")

        if "offset" in data.files:
            offset = np.asarray(data["offset"], dtype=float).ravel()
            lines.append("")
            if is_en:
                lines.append("========== 2. Constant Torque Offset (N·m) ==========")
                lines.append("# Constant joint bias (sensor zero-offset / cable pull), added to gravity FF")
            else:
                lines.append("========== 二、各关节常值力矩偏置 offset (N·m) ==========")
                lines.append("# 补偿电机/传感器零偏及线束常值拉扯，重力补偿时会直接叠加")
            for i, v in enumerate(offset):
                lines.append(f"  J{i + 1}: {v:+.6f} N·m")

        if "f_c_static" in data.files:
            fc = np.asarray(data["f_c_static"], dtype=float).ravel()
            lines.append("")
            if is_en:
                lines.append("========== 3. Static Coulomb Friction f_c_static (N·m) ==========")
                lines.append("# Estimated static friction amplitude per joint (for reference, not added to FF)")
            else:
                lines.append("========== 三、各关节静库仑摩擦 f_c_static (N·m) ==========")
                lines.append("# 静态工况辨识出的关节静摩擦幅值（用于评估阻力，重力前馈中不叠加防抖）")
            for i, v in enumerate(fc):
                lines.append(f"  J{i + 1}: {v:+.6f} N·m")

        if "rmse_per_joint" in data.files:
            rj = np.asarray(data["rmse_per_joint"], dtype=float).ravel()
            lines.append("")
            if is_en:
                lines.append("========== 4. Fit Error Per Joint rmse_per_joint (N·m) ==========")
                lines.append("# Per-joint RMSE between predicted gravity torque and measured torque")
            else:
                lines.append("========== 四、各关节拟合误差 rmse_per_joint (N·m) ==========")
                lines.append("# 模型预测重力矩与实机采样力矩的逐关节均方根误差（越小越准）")
            for i, v in enumerate(rj):
                lines.append(f"  J{i + 1}: {v:.6f} N·m")

        return lines

    def update_collect_state(
        self,
        collecting: bool,
        *,
        paused: bool = False,
        stopping: bool = False,
    ) -> None:
        self._collecting = bool(collecting)
        self._paused = bool(paused) if self._collecting else False
        self._stopping = bool(stopping) if self._collecting else False
        self._refresh_control_widgets()

    def set_progress(self, done: int, total: int) -> None:
        self._progress_done = int(done)
        self._progress_total = int(total)
        self._refresh_progress_text()

    def _refresh_progress_text(self) -> None:
        if self._progress_total > 0:
            self.progress_label.setText(
                self.t("static_id_progress").format(
                    done=self._progress_done, total=self._progress_total
                )
            )
        else:
            self.progress_label.setText("")

    def append_log(self, message: str) -> None:
        self.append_log_line(self.log_area, message)

    def _refresh_control_widgets(self) -> None:
        has_new_res = self._new_npz is not None and self._new_npz.exists()
        busy = self._collecting or self._stopping or self._identifying

        if self._stopping:
            self.collect_state_label.setText(self.t("static_id_state_stopping"))
            self.collect_btn.setText(self.t("static_id_collecting_btn"))
            self.collect_btn.setEnabled(False)
            self.pause_btn.setEnabled(False)
            self.resume_btn.setEnabled(False)
            self.stop_btn.setEnabled(False)
            self.export_btn.setEnabled(False)
        elif self._collecting:
            if self._paused:
                self.collect_state_label.setText(self.t("static_id_state_paused"))
            else:
                self.collect_state_label.setText(self.t("static_id_state_active"))
            self.collect_btn.setText(self.t("static_id_collecting_btn"))
            self.collect_btn.setEnabled(False)
            self.pause_btn.setEnabled(not self._paused)
            self.resume_btn.setEnabled(self._paused)
            self.stop_btn.setEnabled(True)
            self.export_btn.setEnabled(False)
        else:
            self.collect_state_label.setText(self.t("static_id_state_idle"))
            self.collect_btn.setText(self.t("static_id_collect_btn"))
            self.collect_btn.setEnabled(not self._identifying)
            self.pause_btn.setEnabled(False)
            self.resume_btn.setEnabled(False)
            self.stop_btn.setEnabled(False)
            self.export_btn.setEnabled(not self._identifying)

        self.identify_btn.setText(
            self.t("static_id_identifying_btn") if self._identifying else self.t("static_id_identify_btn")
        )
        self.identify_btn.setEnabled((not busy) and self._has_new_csv)
        cur_npz, _ = self.current_viewed_result_paths()
        self.export_result_btn.setEnabled((not busy) and cur_npz is not None and cur_npz.exists())
        self._refresh_progress_text()

    def retranslate(self) -> None:
        super().retranslate()
        self._render_current_view()
        self._refresh_control_widgets()
