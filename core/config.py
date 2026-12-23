from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import sys


PROJECT_ROOT = Path(__file__).resolve().parent.parent


def resource_path(relative_path: str | Path) -> Path:
    """获取工程只读资源的绝对路径，兼容开发目录与 PyInstaller 打包环境。"""
    if hasattr(sys, "_MEIPASS"):
        return Path(sys._MEIPASS) / relative_path
    return PROJECT_ROOT / relative_path


def writable_path(relative_path: str | Path) -> Path:
    """获取可写输出路径：开发模式在项目根目录，PyInstaller 打包后在可执行文件同级目录。"""
    if hasattr(sys, "_MEIPASS"):
        return Path(sys.executable).resolve().parent / relative_path
    return PROJECT_ROOT / relative_path


@dataclass(frozen=True)
class ArmSpec:
    """统一描述单个机械臂型号在各层中的命名与资源路径。"""

    key: str              # 上层统一标识："dm" | "rs"
    handle_ver: str       # reBotArm_handle 版本名："rebotDM" | "rebotRS"
    pinocchio_ver: str    # pinocchio_handle 版本名："rebot-B601-DM" | "rebot-B601-RS"
    motor_ver: str        # motor_handle 版本名："DM" | "RS"
    config_yaml: str
    gravity_yaml: str
    ik_yaml: str
    visual_urdf: str      # OpenGL 视觉渲染用 URDF
    dynamics_urdf: str    # Pinocchio 动力学/运动学计算用 URDF
    collision_urdf: str   # PyBullet 碰撞检测用 URDF
    gravity_npz: str      # 实机辨识重力基参数 .npz
    static_plan_csv: str  # 实机静态辨识位形计划 CSV
    static_out_csv: str   # 实机静态辨识采集输出 CSV
    end_effector: str     # 末端连杆名称（用于轨迹与 HUD 位姿）


ARM_SPECS: dict[str, ArmSpec] = {
    "dm": ArmSpec(
        key="dm",
        handle_ver="rebotDM",
        pinocchio_ver="rebot-B601-DM",
        motor_ver="DM",
        config_yaml="config/rebotDM.yaml",
        gravity_yaml="config/rebotDM_gravity.yaml",
        ik_yaml="config/rebotDM_ik.yaml",
        visual_urdf="description/rebotDM/urdf/ReBot_Arm_DM.urdf",
        dynamics_urdf="urdf/reBot-B601_DM_fixend/urdf/reBot-DevArm_fixend.urdf",
        collision_urdf="urdf/reBot_B601_DM/urdf/reBot_B601_DM.urdf",
        gravity_npz="core/id_results/static/id_dm/real/dm_static_robust_wls.npz",
        static_plan_csv="core/id_results/static/hardware_dm/dm_hw_static_plan.csv",
        static_out_csv="core/id_results/static/hardware_dm/dm_joint_angles.csv",
        end_effector="end_link",
    ),
    "rs": ArmSpec(
        key="rs",
        handle_ver="rebotRS",
        pinocchio_ver="rebot-B601-RS",
        motor_ver="RS",
        config_yaml="config/rebotRS.yaml",
        gravity_yaml="config/rebotRS_gravity.yaml",
        ik_yaml="config/rebotRS_ik.yaml",
        visual_urdf="description/rebotRS/urdf/ReBot_Arm_RS.urdf",
        dynamics_urdf="urdf/reBot-B601_RS_fixend/urdf/00-arm-rs_asm-v3_recomputed.urdf",
        collision_urdf="urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf",
        gravity_npz="core/id_results/static/id_rs/real/rs_static_robust_wls.npz",
        static_plan_csv="core/id_results/static/hardware_rs/rs_hw_static_plan.csv",
        static_out_csv="core/id_results/static/hardware_rs/rs_joint_angles.csv",
        end_effector="gripper_end",
    ),
}

_ARM_ALIASES: dict[str, str] = {
    "dm": "dm",
    "rebotdm": "dm",
    "rebot-b601-dm": "dm",
    "rs": "rs",
    "rebotrs": "rs",
    "rebot-b601-rs": "rs",
}


def normalize_arm_key(raw: str) -> str:
    """将各类历史型号写法归一化为 'dm' 或 'rs'。"""
    if not isinstance(raw, str):
        raise ValueError(f"Unsupported arm type: {raw!r}")
    normalized = _ARM_ALIASES.get(raw.strip().lower())
    if normalized is None:
        raise ValueError(f"Unknown arm type: {raw!r} (expected 'dm' or 'rs')")
    return normalized


def get_arm_spec(arm_type: str) -> ArmSpec:
    """根据型号（兼容 'dm'/'rs'/'rebotDM'/'rebot-B601-DM' 等）获取统一配置。"""
    return ARM_SPECS[normalize_arm_key(arm_type)]
