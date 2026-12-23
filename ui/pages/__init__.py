from .arm_basic_page import ArmBasicPage
from .arm_control_page import ArmControlPage
from .arm_gravity_page import ArmGravityPage
from .arm_monitor_page import ArmMonitorPage
from .arm_static_id_page import ArmStaticIdPage
from .arm_trajectory_page import ArmTrajectoryPage
from .base_page import BasePage, set_widget_text
from .connect_page import ConnectPage
from .motor_debug_page import MotorDebugPage
from .settings_page import SettingsPage

__all__ = [
    "BasePage",
    "set_widget_text",
    "ConnectPage",
    "ArmBasicPage",
    "ArmControlPage",
    "ArmGravityPage",
    "ArmMonitorPage",
    "ArmStaticIdPage",
    "ArmTrajectoryPage",
    "MotorDebugPage",
    "SettingsPage",
]
