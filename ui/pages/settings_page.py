from __future__ import annotations

from fluentpy import FluentIcon, GroupHeaderCardWidget, ToggleSwitch
from fluentpy.qt import QtWidgets

from core.app_state import AppState
from ui.pages.base_page import BasePage


class SettingsPage(BasePage):
    """全局设置页面：语言切换与仿真窗口机械臂型号（DM / RS）选择。"""

    def __init__(self, appstate: AppState, parent=None):
        super().__init__(appstate, "settings_page_title", "settings_page_detail", parent=parent)

        # 基本设置
        card1 = GroupHeaderCardWidget(self.t("settings_basic_card"))
        self.choose_language = QtWidgets.QComboBox()
        self.choose_language.addItems(["简体中文", "English"])
        self.choose_language.setCurrentIndex(1 if self.appstate.get("language") == "en" else 0)
        lang_group = card1.add_group(
            FluentIcon.LOCAL_LANGUAGE,
            self.t("language_title"),
            self.t("language_desc"),
            self.choose_language,
        )
        self.choose_language.currentIndexChanged.connect(
            lambda i: self.appstate.set("language", "en" if i else "zh")
        )
        self.body.addWidget(card1)

        # 仿真窗口设置
        sim_card = GroupHeaderCardWidget(self.t("settings_sim_card"))
        self.choose_sim_arm = QtWidgets.QComboBox()
        self.choose_sim_arm.addItems(["DM", "RS"])
        self.choose_sim_arm.setCurrentIndex(1 if self.appstate.get("sim_arm_type") == "rs" else 0)
        sim_arm_group = sim_card.add_group(
            FluentIcon.BOT,
            self.t("sim_arm_type_title"),
            self.t("sim_arm_type_desc"),
            self.choose_sim_arm,
        )
        self.choose_sim_arm.currentIndexChanged.connect(
            lambda i: self.appstate.set("sim_arm_type", "rs" if i == 1 else "dm")
        )

        self.traj_switch = ToggleSwitch()
        self.traj_switch.setChecked(bool(self.appstate.get("traj_visible")))
        sim_traj_group = sim_card.add_group(
            FluentIcon.ARROW_TRENDING_LINES,
            self.t("sim_traj_title"),
            self.t("sim_traj_desc"),
            self.traj_switch,
        )
        self.traj_switch.toggled.connect(
            lambda on: self.appstate.set("traj_visible", bool(on))
        )

        self.collision_switch = ToggleSwitch()
        self.collision_switch.setChecked(bool(self.appstate.get("collision_visible")))
        sim_collision_group = sim_card.add_group(
            FluentIcon.SHIELD_CHECKMARK,
            self.t("sim_collision_title"),
            self.t("sim_collision_desc"),
            self.collision_switch,
        )
        self.collision_switch.toggled.connect(
            lambda on: self.appstate.set("collision_visible", bool(on))
        )

        self.body.addWidget(sim_card)

        self.body.addStretch()

        for widget, key in (
            (card1, "settings_basic_card"),
            (lang_group.title_label, "language_title"),
            (lang_group.content_label, "language_desc"),
            (sim_card, "settings_sim_card"),
            (sim_arm_group.title_label, "sim_arm_type_title"),
            (sim_arm_group.content_label, "sim_arm_type_desc"),
            (sim_traj_group.title_label, "sim_traj_title"),
            (sim_traj_group.content_label, "sim_traj_desc"),
            (sim_collision_group.title_label, "sim_collision_title"),
            (sim_collision_group.content_label, "sim_collision_desc"),
        ):
            self.register_i18n(widget, key)
