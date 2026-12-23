from motorbridge import (
    Controller,
    Mode,
    RID_KP_ASR,
    RID_KI_ASR,
    RID_KP_APR,
    RID_KI_APR,
)
import time
import yaml
import os
from pathlib import Path
import sys

try:
    from core.config import resource_path
except ImportError:
    _base_dir = Path(__file__).resolve().parent.parent

    def resource_path(relative_path):
        if hasattr(sys, "_MEIPASS"):
            return Path(sys._MEIPASS) / relative_path
        return _base_dir / relative_path


rebotDM_file_path = os.fspath(resource_path("config/rebotDM.yaml"))
rebotRS_file_path = os.fspath(resource_path("config/rebotRS.yaml"))


from dataclasses import dataclass
from typing import Optional, Any

@dataclass
class Motor:
    motor_id: int
    handle: Optional[Any] = None
    mit_cfg: Optional[dict] = None
    pos_vel_cfg: Optional[dict] = None
    use_mode: Optional[str] = None
    pos_max: float = 0.0
    pos_min: float = 0.0
    state: Optional[dict] = None


class reBotArm_handle:
    DM_MOTOR_MODELS = {
        1: "4340P",
        2: "4340P",
        3: "4340P",
        4: "4310",
        5: "4310",
        6: "4310",
        7: "4310",
    }
    RS_MOTOR_MODELS = {
        1: "rs-06",
        2: "rs-06",
        3: "rs-06",
        4: "rs-00",
        5: "rs-00",
        6: "rs-00",
        7: "rs-00",
    }

    def __init__(self, interface,arm_version = "rebotDM",config_path = None, log_handle = None):  #rebotDM or rebotRS
        self.is_connected = False
        self.is_all_ids_valid = False
        self.ctrl = interface
        self.expected_ids = list(range(1, 8))
        self.log_handle = log_handle

        self.motors = {
            motor_id: Motor(motor_id=motor_id)
            for motor_id in self.expected_ids
        }

        self.arm_version = arm_version
        if config_path == None :
            if self.arm_version == "rebotDM" :
                self.file_path = rebotDM_file_path 
            elif self.arm_version == "rebotRS" :
                self.file_path = rebotRS_file_path
        else :
            self.file_path = config_path
    def _load_robot_config(self, file_path=None):
        if file_path is None:
            file_path = self.file_path
        with open(file_path, 'r', encoding='utf-8') as f:
            config = yaml.safe_load(f)
        return config

    def _check_is_cfg_valid(self,path = None):
        config = self._load_robot_config(file_path=path) 
        for motor_can_id in  list(range(0, 7)):
            if config['joints'][motor_can_id]['MIT']["kp"] == None or config['joints'][motor_can_id]['MIT']["kd"] == None:
                self._emit_log(f"[ERROR] MIT Configuration for motor {motor_can_id + 1} is invalid. Please check your configure yaml.")
                return False
            if config['joints'][motor_can_id]['POS_VEL']["pos_kp"] is None or config['joints'][motor_can_id]['POS_VEL']["pos_ki"] is None:
                self._emit_log(f"[ERROR] POS_VEL Pos Configuration for motor {motor_can_id + 1} is invalid. Please check your configure yaml.")
                return False
            if config['joints'][motor_can_id]['POS_VEL']["vel_kp"] is None or config['joints'][motor_can_id]['POS_VEL']["vel_ki"] is None:
                self._emit_log(f"[ERROR] POS_VEL Vel Configuration for motor {motor_can_id + 1} is invalid. Please check your configure yaml.")
                return False
            if config['joints'][motor_can_id]['POS_VEL'] ["vlim"] is None :
                self._emit_log(f"[ERROR] POS_VEL Vlim Configuration for motor {motor_can_id + 1} is invalid. Please check your configure yaml.")
                return False
            if config['joints'][motor_can_id ]['posmax'] is None :
                self._emit_log(f"[ERROR] posmax for motor {motor_can_id + 1} is invalid. Please check your configure yaml.")
                return False
            if config['joints'][motor_can_id]['posmin'] is None:
                self._emit_log(f"[ERROR] posmin for motor {motor_can_id + 1} is invalid. Please check your configure yaml.")
                return False 
            if config['joints'][motor_can_id]['use_mode'] is None:
                self._emit_log(f"[ERROR] use_mode for motor {motor_can_id + 1} is invalid. Please check your configure yaml.")
                return False
        return config

    def _add_motor_to_ctrl(self): #add motor and Configuration to controller
        config = self._check_is_cfg_valid() 
        if config == False:
            return False
        for motor_can_id in list(range(1, 8)):
            
            if(self.arm_version=="rebotDM"):
                motor_master_id = 0x10 + motor_can_id
                motor_model = self.DM_MOTOR_MODELS[motor_can_id]
                try:
                    self.motors[motor_can_id].handle = self.ctrl.add_damiao_motor(motor_can_id, motor_master_id, motor_model)
                except Exception as e:
                    self._emit_log(f"[ERROR] motor_can_id=0x{motor_can_id:02X}: {e}")
                    return False
            elif(self.arm_version=="rebotRS"):
                motor_master_id = 0xfd
                motor_model = self.RS_MOTOR_MODELS[motor_can_id]
                try:
                    self.motors[motor_can_id].handle = self.ctrl.add_robstride_motor(motor_can_id, motor_master_id, motor_model)
                except Exception as e:
                    self._emit_log(f"[ERROR] motor_can_id=0x{motor_can_id:02X}: {e}")
                    return False
            self.motors[motor_can_id].mit_cfg = config['joints'][motor_can_id-1]['MIT']
            self.motors[motor_can_id].pos_vel_cfg = config['joints'][motor_can_id-1]['POS_VEL']
            self.motors[motor_can_id].use_mode = config['joints'][motor_can_id-1]['use_mode']
            self.motors[motor_can_id].pos_max = config['joints'][motor_can_id-1]['posmax']
            self.motors[motor_can_id].pos_min = config['joints'][motor_can_id-1]['posmin']
        
        return True
    
    def check_ids_valid(self):
        found_motors=[]
        for motor_can_id in list(range(1, 8)):
                if self.arm_version=="rebotDM":
                    motor_master_id = 0x10 + motor_can_id
                    self._emit_log(f"[CHECK] Checking ID 0x{motor_can_id:02X} ({len(found_motors)+1}/{len(self.expected_ids)})")
                    try:
                        can_id = self.motors[motor_can_id].handle.get_register_u32(8, timeout_ms=100)
                        master_id = self.motors[motor_can_id].handle.get_register_u32(7, timeout_ms=100)
                        #check if the can_id and master_id match the expected values
                        if can_id == motor_can_id and master_id == motor_master_id :
                            found_motors.append(can_id)
                        elif master_id !=motor_master_id:
                            self._emit_log(f"[ERROR] can id: {can_id:02x} mismatch, offset is wrong")
                            self.motors[motor_can_id].handle.close()
                            return False  
                    except Exception:
                        # read error, no this can id
                        self._emit_log(f"[NO_RESPOND] motor_can_id=0x{motor_can_id:02X}")
                        
                    
                elif self.arm_version=="rebotRS":
                    self._emit_log(f"[CHECK] Checking ID 0x{motor_can_id:02X} ({len(found_motors)+1}/{len(self.expected_ids)})")
                    try:
                        can_id, respond_id = self.motors[motor_can_id].handle.robstride_ping()
                        if respond_id == 254 and can_id != None:
                            found_motors.append(can_id)   
                        else :
                            self.motors[motor_can_id].handle.close()
                            return False  
                    except Exception:
                        # scan error
                        self._emit_log(f"[NO_RESPOND] no this motor_can_id=0x{motor_can_id:02X}")
         
        if len(found_motors) == len(self.expected_ids) :
            self._emit_log("[OK] All ids are valid !")
            return True
        
    def get_joints_state(self):
        joints_pos = [0]*7
        for motor_can_id in list(range(1, 8)):
            self.motors[motor_can_id].handle.request_feedback()
            time.sleep(0.01)
            self.motors[motor_can_id].state = self.motors[motor_can_id].handle.get_state()
            joints_pos[motor_can_id-1] = self.motors[motor_can_id].state.pos
        return joints_pos

    def return_joints_last_pos(self):
        joints_pos = [0]*7
        for motor_can_id in list(range(1, 8)):
            self.motors[motor_can_id].state = self.motors[motor_can_id].handle.get_state()
            joints_pos[motor_can_id-1] = self.motors[motor_can_id].state.pos
        return joints_pos

    def poll_idle_feedback(self) -> None:
        """IDLE 态非阻塞刷新各关节电机反馈：DM 发刷新请求帧，RS 依赖主动上报，统一拉取缓存。"""
        if not self.is_connected:
            return
        if self.arm_version == "rebotDM":
            for motor_can_id in range(1, 8):
                h = self.motors[motor_can_id].handle
                if h is not None:
                    h.request_feedback()
        if self.ctrl is not None:
            poll_fn = getattr(self.ctrl, "poll_feedback_once", None)
            if callable(poll_fn):
                poll_fn()

    def get_motors_telemetry(self, *, refresh: bool = False) -> list[dict]:
        """返回 7 个关节电机的实时状态（角度、速度、力矩、MOS/线圈温度等）。"""
        result: list[dict] = []
        for motor_can_id in range(1, 8):
            m = self.motors[motor_can_id]
            state = m.state
            if (refresh or state is None) and m.handle is not None:
                try:
                    state = m.handle.get_state()
                    m.state = state
                except Exception:
                    pass
            if state is None:
                result.append(
                    {
                        "can_id": motor_can_id,
                        "pos": None,
                        "vel": None,
                        "torq": None,
                        "t_mos": None,
                        "t_rotor": None,
                        "status_code": 0,
                        "fault_code": 0,
                    }
                )
            else:
                result.append(
                    {
                        "can_id": motor_can_id,
                        "pos": float(getattr(state, "pos", 0.0)),
                        "vel": float(getattr(state, "vel", 0.0)),
                        "torq": float(getattr(state, "torq", 0.0)),
                        "t_mos": float(getattr(state, "t_mos", 0.0)),
                        "t_rotor": float(getattr(state, "t_rotor", 0.0)),
                        "status_code": int(getattr(state, "status_code", 0)),
                        "fault_code": int(getattr(state, "fault_code", 0)),
                    }
                )
        return result

    def _write_dm_pos_vel_params(self, timeout_ms=200):
        """将 YAML 中 DM 电机的 POS_VEL 参数写入电机 RAM，并逐项回读校验。

        仅在电机失能状态下调用；任意电机写入或回读不匹配立即打印报错并返回 False（绝不使能）。
        """
        if self.arm_version != "rebotDM":
            return True

        reg_map = (
            ("vel_kp", RID_KP_ASR),
            ("vel_ki", RID_KI_ASR),
            ("pos_kp", RID_KP_APR),
            ("pos_ki", RID_KI_APR),
        )
        for motor_can_id in list(range(1, 8)):
            m = self.motors[motor_can_id]
            if m.use_mode != "POS_VEL":
                continue
            pv = m.pos_vel_cfg
            h = m.handle
            for key, rid in reg_map:
                target = float(pv[key])
                try:
                    h.write_register_f32(rid, target)
                    time.sleep(0.005)
                    actual = float(h.get_register_f32(rid, timeout_ms=timeout_ms))
                except Exception as e:
                    self._emit_log(
                        f"[ERROR] DM motor {motor_can_id} 写入/回读 POS_VEL 参数 {key} (RID={rid}) 失败: {e}"
                    )
                    return False

                tol = max(1e-3, 1e-3 * abs(target))
                if abs(actual - target) > tol:
                    self._emit_log(
                        f"[ERROR] DM motor {motor_can_id} POS_VEL 参数 {key} (RID={rid}) 回读校验失败: "
                        f"期望={target:.6g}, 实读={actual:.6g} (容差={tol:.6g})，已中止使能！"
                    )
                    return False
            self._emit_log(
                f"[OK] DM motor {motor_can_id}: POS_VEL RAM 参数写入并校验通过 "
                f"(vel_kp={pv['vel_kp']}, vel_ki={pv['vel_ki']}, "
                f"pos_kp={pv['pos_kp']}, pos_ki={pv['pos_ki']}, vlim={pv['vlim']})"
            )
        return True

    def connect(self):
        if self._add_motor_to_ctrl():
            if self.check_ids_valid() :
                try :
                    # 先在失能状态下写入 DM POS_VEL 参数到 RAM 并回读校验，全部通过后才允许使能
                    if not self._write_dm_pos_vel_params():
                        self._emit_log("[ERROR] DM POS_VEL 参数写入或回读校验失败，拒绝使能电机并退出。")
                        return False
                    self.ctrl.enable_all()
                    if self._change_motor_mode() :
                        if self.arm_version == "rebotRS":
                            for motor_can_id in range(1, 8):
                                try:
                                    self.motors[motor_can_id].handle.robstride_set_active_report(True)
                                except Exception as e:
                                    self._emit_log(
                                        f"[WARN] RS motor {motor_can_id} enable active report failed: {e}"
                                    )
                        for motor_can_id in list(range(1,8)):
                            self.motors[motor_can_id].state = self.motors[motor_can_id].handle.get_state()
                        return True
                    else :
                        return False
                except Exception as e:
                    self._emit_log(f"[ERROR] enable all motors failed: {e}")
                    return False
            else:
                self._emit_log("[ERROR] Not all IDs are valid. Cannot connect.")
                return False
        else :
            self._emit_log("[ERROR] Failed to add motors to controller. Cannot connect.")
            return False
        
    def reconnect(self, config_path):
        # 重新加载配置文件
        config = self._check_is_cfg_valid(config_path)
        if config == False:
            return False

        need_mode_or_ram_reload = False
        for motor_can_id in list(range(1, 8)):
            joint_cfg = config["joints"][motor_can_id - 1]
            motor = self.motors[motor_can_id]
            new_mode = joint_cfg["use_mode"]
            new_pos_vel = joint_cfg["POS_VEL"]

            if motor.use_mode != new_mode:
                need_mode_or_ram_reload = True
            elif new_mode == "POS_VEL" and motor.pos_vel_cfg != new_pos_vel:
                need_mode_or_ram_reload = True

            motor.mit_cfg = joint_cfg["MIT"]
            motor.pos_vel_cfg = new_pos_vel
            motor.use_mode = new_mode
            motor.pos_max = joint_cfg["posmax"]
            motor.pos_min = joint_cfg["posmin"]

        # MIT 模式仅修改 kp/kd（未切换控制模式且未修改 POS_VEL RAM 参数）时，无需失能直接更新
        if not need_mode_or_ram_reload:
            self._emit_log("[CONFIG] MIT kp/kd 参数成功（保持使能，未失能电机）")
            return True

        # 仅在切换控制模式或更新 POS_VEL RAM 参数时才失能写入并校验
        try:
            self.ctrl.disable_all()
            if not self._write_dm_pos_vel_params():
                self._emit_log("[ERROR] DM POS_VEL 参数写入或回读校验失败，拒绝使能电机。")
                return False
            self.ctrl.enable_all()
            if self._change_motor_mode():
                for motor_can_id in list(range(1, 8)):
                    self.motors[motor_can_id].state = self.motors[motor_can_id].handle.get_state()
                return True
            else:
                return False
        except Exception as e:
            self._emit_log(f"[ERROR] enable all motors failed: {e}")
            return False
        
    def disconnect(self, return_zero: bool = True):
        if self.is_connected and self.ctrl is not None:
            if return_zero:
                try:
                    self.return_zero_position()
                except Exception as e:
                    self._emit_log(f"[ERROR] return_zero_position failed: {e}")
            try:
                self.ctrl.disable_all()
            except Exception as e:
                self._emit_log(f"[ERROR] disable_all failed: {e}")
            self.is_connected = False

        for motor_can_id in list(range(1, 8)):
            h = self.motors[motor_can_id].handle
            if h is not None:
                try:
                    h.close()
                except Exception as e:
                    self._emit_log(f"[ERROR] motor {motor_can_id} close failed: {e}")
                self.motors[motor_can_id].handle = None

        if self.ctrl is not None:
            for fn_name in ("shutdown", "close_bus", "close"):
                fn = getattr(self.ctrl, fn_name, None)
                if callable(fn):
                    try:
                        fn()
                    except Exception as e:
                        self._emit_log(f"[ERROR] controller {fn_name} failed: {e}")
            self.ctrl = None
        self.is_connected = False

    def _emit_log(self, msg: str) -> None:
        print(msg)
        if self.log_handle is None:
            return
        if hasattr(self.log_handle, "emit"):
            self.log_handle.emit(msg)
        elif callable(self.log_handle):
            self.log_handle(msg)

    def set_zero_position(self):
        self._emit_log(f"[SET_ZERO] 开始设置零点 (arm_version={self.arm_version})，先失能所有电机...")
        self.ctrl.disable_all()
        time.sleep(0.1)

        # 1. 逐个电机发送设置零点命令
        for motor_can_id in list(range(1, 8)):
            try:
                self.motors[motor_can_id].handle.set_zero_position()
                time.sleep(0.2)
                self._emit_log(f"[SET_ZERO] 电机 {motor_can_id}: 已发送设置零点指令")
            except Exception as e:
                self._emit_log(f"[SET_ZERO][FAIL] 电机 {motor_can_id}: 发送设置零点指令异常: {e}")
                return False

        all_ok = True
        if self.arm_version == "rebotDM":
            # DM：使能后读取位置信息判断是否设置零点成功
            self._emit_log("[SET_ZERO] DM 模式：使能电机并读取位置校验零点...")
            self.ctrl.enable_all()
            time.sleep(0.1)
            for motor_can_id in list(range(1, 8)):
                try:
                    state = self.motors[motor_can_id].handle.get_state()
                    self.motors[motor_can_id].state = state
                    pos = float(state.pos)
                    if abs(pos) < 0.1:
                        self._emit_log(f"[SET_ZERO][OK] DM 电机 {motor_can_id}: pos={pos:.4f} rad")
                    else:
                        self._emit_log(f"[SET_ZERO][FAIL] DM 电机 {motor_can_id}: pos={pos:.4f} rad (超出 ±0.1 rad)")
                        all_ok = False
                except Exception as e:
                    self._emit_log(f"[SET_ZERO][FAIL] DM 电机 {motor_can_id}: 读取位置异常: {e}")
                    all_ok = False
        elif self.arm_version == "rebotRS":
            # RS：发送请求帧后读取位置信息判断是否设置零点成功
            self._emit_log("[SET_ZERO] RS 模式：发送反馈请求帧并读取位置校验零点...")
            for motor_can_id in list(range(1, 8)):
                try:
                    self.motors[motor_can_id].handle.request_feedback()
                    time.sleep(0.02)
                    state = self.motors[motor_can_id].handle.get_state()
                    self.motors[motor_can_id].state = state
                    pos = float(state.pos)
                    if abs(pos) < 0.1:
                        self._emit_log(f"[SET_ZERO][OK] RS 电机 {motor_can_id}: pos={pos:.4f} rad")
                    else:
                        self._emit_log(f"[SET_ZERO][FAIL] RS 电机 {motor_can_id}: pos={pos:.4f} rad (超出 ±0.1 rad)")
                        all_ok = False
                except Exception as e:
                    self._emit_log(f"[SET_ZERO][FAIL] RS 电机 {motor_can_id}: 请求/读取位置异常: {e}")
                    all_ok = False
            self.ctrl.enable_all()
        else:
            self.ctrl.enable_all()
            self._emit_log(f"[SET_ZERO][FAIL] 未知机械臂版本: {self.arm_version}")
            return False

        if all_ok:
            self._emit_log("[SET_ZERO][DONE] 全部 7 个关节零点设置成功！")
        else:
            self._emit_log("[SET_ZERO][FAIL] 部分关节零点校验未通过，请检查日志。")
        return all_ok

    def _change_motor_mode(self):
        for motor_can_id in list(range(1, 8)):
            if self.motors[motor_can_id].use_mode is None:
               self.motors[motor_can_id].use_mode = "MIT"  # Default to MIT mode if not specified
            if self.motors[motor_can_id].use_mode == "MIT":
                try:
                    self.motors[motor_can_id].handle.ensure_mode(Mode.MIT, timeout_ms=1000)
                    # print(f"motor {motor_can_id}: change mode to MIT successfully")
                except Exception:
                    self._emit_log(f"[ERROR] motor {motor_can_id}: change mode to MIT failed")
                    return False
            elif self.motors[motor_can_id].use_mode == "POS_VEL":
                try:
                    self.motors[motor_can_id].handle.ensure_mode(Mode.POS_VEL, timeout_ms=1000)
                    # print(f"motor {motor_can_id}: change mode to POS_VEL successfully")
                except Exception:
                    self._emit_log(f"[ERROR] motor {motor_can_id}: change mode to POS_VEL failed")
                    return False
            
        return True
    
    def move_to_joint_positions(self,positions,velocity=None,torque=None):
        if not self.is_connected:
            return False
        if len(positions) != len(self.expected_ids):
            self._emit_log("[ERROR] Positions list length does not match number of motors.")
            return False
        for motor_can_id in list(range(1, 8)):
            if  positions[motor_can_id-1] > self.motors[motor_can_id].pos_max :
                positions[motor_can_id-1] = self.motors[motor_can_id].pos_max
            if  positions[motor_can_id-1] < self.motors[motor_can_id].pos_min:
                positions[motor_can_id-1] = self.motors[motor_can_id].pos_min
            if  self.motors[motor_can_id].use_mode == "MIT":
                if velocity is None:
                    vel= 0.0
                else :
                    vel = velocity[motor_can_id-1]
                if torque is None:
                    tau = 0.0
                else :
                    tau = torque[motor_can_id-1]
            if self.arm_version == "rebotRS":
                if self.motors[motor_can_id].use_mode == "MIT" :
                    self.motors[motor_can_id].handle.send_mit(
                        pos=positions[motor_can_id-1],    
                        vel=vel,
                        kp=self.motors[motor_can_id].mit_cfg["kp"],    
                        kd=self.motors[motor_can_id].mit_cfg["kd"],    
                        tau=tau   
                    )
                elif self.motors[motor_can_id].use_mode == "POS_VEL" :    
                    self.motors[motor_can_id].handle.send_pos_vel(
                        pos=positions[motor_can_id-1],    # target angle（rad）
                        vlim=1.5    # max vel（rad/s）
                    )
            elif self.arm_version == "rebotDM":
                if self.motors[motor_can_id].use_mode == "MIT" :
                    self.motors[motor_can_id].handle.send_mit(
                    pos=positions[motor_can_id-1],    
                    vel=vel,
                    kp=self.motors[motor_can_id].mit_cfg["kp"],    
                    kd=self.motors[motor_can_id].mit_cfg["kd"],    
                    tau=tau  
                )
                elif self.motors[motor_can_id].use_mode == "POS_VEL":    
                    self.motors[motor_can_id].handle.send_pos_vel(
                        pos=positions[motor_can_id-1],    # target angle（rad）
                        vlim=float(self.motors[motor_can_id].pos_vel_cfg["vlim"])
                    )
            self.motors[motor_can_id].state = self.motors[motor_can_id].handle.get_state()
        return True

    def return_zero_position(self, duration: float = 3.0, dt: float = 0.01, on_step=None):
        """五次多项式 C² 平滑插值回零（起止速度/加速度均为 0），避免断开或回零时冲击。"""
        if not self.is_connected:
            return False

        target_pos = [0.0] * 7
        q_start = self.return_joints_last_pos()
        max_err = max(abs(a - b) for a, b in zip(q_start, target_pos))
        if max_err < 0.02:
            self._emit_log("[RETURN_ZERO] 当前已在零位附近，跳过插值。")
            self.move_to_joint_positions(positions=list(target_pos), velocity=[0.0] * 7)
            if callable(on_step):
                on_step(self.return_joints_last_pos())
            return True

        self._emit_log(f"[RETURN_ZERO] 开始五次多项式平滑插值回零 (duration={duration:.1f}s)...")
        duration = max(float(duration), 0.2)
        n_steps = max(1, int(round(duration / dt)))
        t0 = time.perf_counter()

        for k in range(1, n_steps + 1):
            tau = k / n_steps
            # 五次多项式时间律：s(0)=0, s(1)=1, s'(0)=s'(1)=0, s''(0)=s''(1)=0
            s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
            ds_dt = (30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4) / duration

            q_cmd = [q_start[i] + s * (target_pos[i] - q_start[i]) for i in range(7)]
            qd_cmd = [ds_dt * (target_pos[i] - q_start[i]) for i in range(7)]

            target_t = t0 + tau * duration
            remain = target_t - time.perf_counter()
            if remain > 0.002:
                time.sleep(remain - 0.002)
            while time.perf_counter() < target_t:
                pass

            self.move_to_joint_positions(positions=q_cmd, velocity=qd_cmd)
            if callable(on_step):
                on_step(self.return_joints_last_pos())

        # 终点保持（速度 0）
        self.move_to_joint_positions(positions=list(target_pos), velocity=[0.0] * 7)
        if callable(on_step):
            on_step(self.return_joints_last_pos())
        self._emit_log("[RETURN_ZERO] 平滑插值回零完成。")
        return True

    def __enter__(self):
        if self.connect():
            self.is_connected = True
        else:
            self.is_connected = False
        self._skip_disconnect_return_zero = False
        return self

    def __exit__(self, *args):
        self.disconnect(return_zero=not getattr(self, "_skip_disconnect_return_zero", False))



