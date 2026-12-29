#!/usr/bin/env python3
"""
PMSM Workbench — L0 电机本体离线参数辨识纯数学引擎（零 GUI / 零串口依赖）
==========================================================================
严格对齐 `MotorCore/include/mtr_core_calc_macros.h` 相峰值标幺体系，仅依赖标准库与 NumPy：
  1. `BaseScale`             : 标幺值 (PU / s) ↔ 实际物理值 (SI) 双向同源换算器
  2. `fit_rs_dc_steps`       : 静止锁轴多台阶直流回归分离定子电阻 Rs 与逆变器等效死区压降 Vdead
  3. `fit_inductance_pulse`  : 静止脉冲积分最小二乘 + 精确 ZOH 离散模型拟合直/交轴电感 Ld / Lq
  4. `fit_flux_and_mechanics`: 开环自同步电压多台阶回归辨识永磁磁链 ψf，并基于换相沿对齐的
                               多尺度积分非负最小二乘 (NNLS) 辨识转动惯量 J (Tm) 与摩擦 B / Tc
  5. `run_offline_self_test` : 含定点 Q14 量化、斜坡激励、死区非线性与高斯噪声的闭环合成自检
"""

from __future__ import annotations

from dataclasses import dataclass
import itertools
import math
from typing import Any, Sequence

import numpy as np


def _fmt_sig(val: float, unit: str = "") -> str:
    """按数量级自适应格式化浮点数，避免小物理量（如 J, B, L）被截断为 0.000。"""
    if not math.isfinite(val):
        return "—"
    av = abs(val)
    if av == 0.0:
        s = "0.0000"
    elif av >= 100.0:
        s = f"{val:.2f}"
    elif av >= 10.0:
        s = f"{val:.3f}"
    elif av >= 0.1:
        s = f"{val:.4f}"
    elif av >= 1e-3:
        s = f"{val:.5f}"
    else:
        s = f"{val:.4e}"
    return f"{s} {unit}".strip() if unit else s


@dataclass(frozen=True)
class BaseScale:
    """与 `mtr_core_calc_macros.h` 严格一致的相峰值标幺物理基准。"""

    vbase_v: float          # 基准相电压峰值 (V, 通常为 Vrated_bus / sqrt(3))
    ibase_a: float          # 基准相电流峰值 (A)
    spd_base_rpm: float     # 基准机械转速 (rpm)
    pole_pairs: int         # 转子极对数 p (>= 1)
    foc_freq_hz: float      # FOC 高频中断采样频率 (Hz)
    pwm_arr_ticks: int = 0  # PWM 定时器周期重载值 (可选)
    pwm_deadtime_ns: int = 0  # 硬件互补死区配置 (ns, 可选)
    source: str = "firmware"  # "firmware" (0xFE26..2A) | "manual" (用户手动输入)

    @property
    def is_valid_si(self) -> bool:
        return (
            self.vbase_v > 0.0
            and self.ibase_a > 0.0
            and self.spd_base_rpm > 0.0
            and self.pole_pairs >= 1
            and self.foc_freq_hz > 0.0
        )

    @property
    def v_rated_bus_v(self) -> float:
        return self.vbase_v * math.sqrt(3.0)

    @property
    def w_mech_base_rads(self) -> float:
        return (self.spd_base_rpm * 2.0 * math.pi) / 60.0

    @property
    def w_elec_base_rads(self) -> float:
        return self.w_mech_base_rads * float(max(1, self.pole_pairs))

    @property
    def z_base_ohm(self) -> float:
        return self.vbase_v / self.ibase_a if self.ibase_a > 0.0 else 0.0

    @property
    def l_base_h(self) -> float:
        we = self.w_elec_base_rads
        return self.z_base_ohm / we if we > 0.0 else 0.0

    @property
    def flux_base_wb(self) -> float:
        we = self.w_elec_base_rads
        return self.vbase_v / we if we > 0.0 else 0.0

    @property
    def t_base_nm(self) -> float:
        return 1.5 * float(max(1, self.pole_pairs)) * self.flux_base_wb * self.ibase_a

    @property
    def mech_scale_nms_rad(self) -> float:
        """T_base / w_mech_base：将标幺机械时间常数 Tm(s) 换算为 J(kg·m²)，将 B_pu 换算为 B(N·m·s/rad)。"""
        wm = self.w_mech_base_rads
        return self.t_base_nm / wm if wm > 0.0 else 0.0

    @classmethod
    def from_identity(
        cls,
        ident: Any | None,
        *,
        manual_vbase_v: float = 0.0,
        manual_ibase_a: float = 0.0,
        manual_spd_base_rpm: float = 0.0,
        manual_pole_pairs: int = 0,
        manual_foc_hz: float = 0.0,
    ) -> BaseScale:
        """优先从固件 0xFE00..0xFE2A 自描述块构造基准；仅针对固件未提供的缺失项采用用户手动填入值。"""
        if ident is not None:
            fw_foc = int(getattr(ident, "foc_freq_hz", 0) or 0)
            fw_pp = int(getattr(ident, "pole_pairs", 0) or 0)
            fw_rpm = int(getattr(ident, "spd_base_rpm", 0) or 0)
            vb_mv = int(getattr(ident, "vbase_mv", 0) or 0)
            ib_ma = int(getattr(ident, "ibase_ma", 0) or 0)
            arr = int(getattr(ident, "pwm_arr_ticks", 0) or 0)
            dt_ns = int(getattr(ident, "pwm_deadtime_ns", 0) or 0)

            foc_hz = float(fw_foc) if fw_foc > 0 else max(0.0, float(manual_foc_hz))
            pp = fw_pp if fw_pp > 0 else max(0, int(manual_pole_pairs))
            rpm = float(fw_rpm) if fw_rpm > 0 else max(0.0, float(manual_spd_base_rpm))
            vb_v = (vb_mv / 1000.0) if vb_mv > 0 else max(0.0, float(manual_vbase_v))
            ib_a = (ib_ma / 1000.0) if ib_ma > 0 else max(0.0, float(manual_ibase_a))
            all_fw = (fw_foc > 0 and fw_pp > 0 and fw_rpm > 0 and vb_mv > 0 and ib_ma > 0)
            return cls(
                vbase_v=vb_v,
                ibase_a=ib_a,
                spd_base_rpm=rpm,
                pole_pairs=pp,
                foc_freq_hz=foc_hz,
                pwm_arr_ticks=arr,
                pwm_deadtime_ns=dt_ns,
                source="firmware" if all_fw else "manual",
            )
        return cls(
            vbase_v=max(0.0, float(manual_vbase_v)),
            ibase_a=max(0.0, float(manual_ibase_a)),
            spd_base_rpm=max(1.0, float(manual_spd_base_rpm or 1000.0)),
            pole_pairs=max(1, int(manual_pole_pairs or 7)),
            foc_freq_hz=max(100.0, float(manual_foc_hz or 20000.0)),
            source="manual",
        )


def missing_fw_scale_fields(ident: Any | None) -> list[tuple[str, str]]:
    """返回固件自描述块中尚未提供的物理基准字段列表 `[(key, label), ...]`；全部由固件提供时返回空列表。"""
    if ident is None:
        return [
            ("foc_hz", "控制频率(Hz)"),
            ("pole_pairs", "极对数 p"),
            ("vbus", "额定母压(V)"),
            ("ibase", "相电流量程(A)"),
            ("spd_base", "转速量程(rpm)"),
        ]
    missing: list[tuple[str, str]] = []
    if int(getattr(ident, "foc_freq_hz", 0) or 0) <= 0:
        missing.append(("foc_hz", "控制频率(Hz)"))
    if int(getattr(ident, "pole_pairs", 0) or 0) <= 0:
        missing.append(("pole_pairs", "极对数 p"))
    if int(getattr(ident, "vbase_mv", 0) or 0) <= 0:
        missing.append(("vbus", "额定母压(V)"))
    if int(getattr(ident, "ibase_ma", 0) or 0) <= 0:
        missing.append(("ibase", "相电流量程(A)"))
    if int(getattr(ident, "spd_base_rpm", 0) or 0) <= 0:
        missing.append(("spd_base", "转速量程(rpm)"))
    return missing


@dataclass(frozen=True)
class IdentifiedParam:
    """单项电机本体参数辨识结果（同时承载标幺值与实际物理值，不含控制环路衍生参数）。"""

    key: str
    stage: str
    name: str
    symbol: str
    pu_val: float
    pu_unit: str
    si_val: float | None
    si_unit: str
    r2: float
    quality: str  # "OK" | "WARN" | "FAIL"
    note: str

    @property
    def pu_text(self) -> str:
        return _fmt_sig(self.pu_val, self.pu_unit)

    @property
    def si_text(self) -> str:
        if self.si_val is None or not math.isfinite(self.si_val):
            return "待输入 Vbase/Ibase"
        return _fmt_sig(self.si_val, self.si_unit)

    @property
    def r2_text(self) -> str:
        if not math.isfinite(self.r2):
            return "—"
        return f"{self.r2:.4f}"


@dataclass(frozen=True)
class Stage1RsResult:
    ok: bool
    summary: str
    rs_param: IdentifiedParam
    vdead_param: IdentifiedParam
    i_pts_pu: np.ndarray
    u_pts_pu: np.ndarray
    i_fit_pu: np.ndarray
    u_fit_pu: np.ndarray
    warnings: tuple[str, ...]


@dataclass(frozen=True)
class Stage2InductanceResult:
    ok: bool
    axis: str  # "d" | "q"
    summary: str
    l_param: IdentifiedParam
    tau_e_ms: float
    t_ms: np.ndarray
    i_meas_pu: np.ndarray
    i_fit_pu: np.ndarray
    u_meas_pu: np.ndarray
    warnings: tuple[str, ...]


@dataclass(frozen=True)
class Stage3RotationalResult:
    ok: bool
    summary: str
    flux_param: IdentifiedParam
    inertia_param: IdentifiedParam
    viscous_param: IdentifiedParam
    coulomb_param: IdentifiedParam
    w_pts_pu: np.ndarray
    eq_pts_pu: np.ndarray
    w_fit_line_pu: np.ndarray
    eq_fit_line_pu: np.ndarray
    t_mech_s: np.ndarray
    w_meas_traj_pu: np.ndarray
    w_sim_traj_pu: np.ndarray
    warnings: tuple[str, ...]


@dataclass(frozen=True)
class ClosedLoopCurVerifyResult:
    """阶段 4a（纯闭环动态测试）：力矩闭环 (MODE_TORQUE) D 轴电流阶跃带宽与固件 PI 零点反解结果。"""

    ok: bool
    summary: str
    row_item: IdentifiedParam
    fc_meas_hz: float
    tau_cl_ms: float
    overshoot_pct: float
    ss_err_pct: float
    r2_first_order: float
    tau_e_fw_ms: float | None
    tau_e_plant_ms: float | None
    t_ms: np.ndarray
    i_ref_pu: np.ndarray
    i_fbk_pu: np.ndarray
    i_ideal_pu: np.ndarray
    u_ref_pu: np.ndarray
    warnings: tuple[str, ...]


@dataclass(frozen=True)
class ClosedLoopSpdVerifyResult:
    """阶段 4b（纯闭环动态测试）：速度闭环 (MODE_VELOCITY) 轨迹跟踪与固件 LESO2 b0 反解结果。"""

    ok: bool
    summary: str
    row_item: IdentifiedParam
    overshoot_pct: float
    ss_err_rpm: float
    ss_ripple_rpm: float
    r2_track: float
    b0_fw_per_s: float | None
    wo_fw_rads: float | None
    b0_real_per_s: float | None
    t_s: np.ndarray
    w_ref_pu: np.ndarray
    w_fbk_pu: np.ndarray
    w_obs_pu: np.ndarray
    dist_obs_pu: np.ndarray
    iq_fbk_pu: np.ndarray
    warnings: tuple[str, ...]


@dataclass(frozen=True)
class ParamCompareItem:
    """阶段 5（显式参数对比）：单项固件当前生效参数 vs 电机开环辨识参数对照条目。"""

    key: str
    dimension: str
    fw_text: str
    ident_text: str
    mismatch_pct: float | None
    mismatch_text: str
    dynamic_text: str
    quality: str  # "OK" | "WARN" | "FAIL"
    conclusion: str


@dataclass(frozen=True)
class ParamCompareReport:
    """阶段 5（显式参数对比）：仅在用户点击「参数对比分析」时生成的完整对照报告。"""

    ok: bool
    overall_quality: str  # "OK" | "WARN" | "FAIL"
    headline: str
    items: tuple[ParamCompareItem, ...]
    warnings: tuple[str, ...]


def _r2_score(y_true: np.ndarray, y_pred: np.ndarray) -> float:
    if len(y_true) < 2:
        return 0.0
    ss_res = float(np.sum((y_true - y_pred) ** 2))
    ss_tot = float(np.sum((y_true - np.mean(y_true)) ** 2))
    if ss_tot <= 1e-15:
        return 1.0 if ss_res <= 1e-15 else 0.0
    return float(max(0.0, min(1.0, 1.0 - ss_res / ss_tot)))


def _nnls_small(a_mat: np.ndarray, y_vec: np.ndarray, non_neg_mask: Sequence[bool]) -> np.ndarray:
    """小维度 (<= 4) 精确主动集非负约束线性最小二乘求解器（纯 NumPy，零 SciPy 依赖）。"""
    n_vars = int(a_mat.shape[1])
    best_x: np.ndarray | None = None
    best_cost = float("inf")

    # 枚举所有自由变量子集，检验非负可行性并取残差平方和最小解（对 3 变量最多 8 个子集，耗时 < 0.05 ms）
    for free_flags in itertools.product((True, False), repeat=n_vars):
        valid_choice = True
        for j in range(n_vars):
            if (not non_neg_mask[j]) and (not free_flags[j]):
                valid_choice = False
                break
        if not valid_choice:
            continue

        free_idx = [j for j, f in enumerate(free_flags) if f]
        x_cand = np.zeros(n_vars, dtype=np.float64)
        if free_idx:
            a_sub = a_mat[:, free_idx]
            sol, _, _, _ = np.linalg.lstsq(a_sub, y_vec, rcond=None)
            x_cand[free_idx] = sol

        if any(non_neg_mask[j] and x_cand[j] < -1e-12 for j in range(n_vars)):
            continue
        for j in range(n_vars):
            if non_neg_mask[j] and x_cand[j] < 0.0:
                x_cand[j] = 0.0

        resid = a_mat @ x_cand - y_vec
        cost = float(np.dot(resid, resid))
        if cost < best_cost:
            best_cost = cost
            best_x = x_cand

    if best_x is None:
        sol, _, _, _ = np.linalg.lstsq(a_mat, y_vec, rcond=None)
        best_x = np.maximum(sol, 0.0)
    return best_x


def recommend_pulse_voltage_pu(
    rs_pu: float,
    v_dead_pu: float,
    *,
    target_i_pu: float = 0.12,
    max_u_pu: float = 0.35,
    min_u_pu: float = 0.02,
) -> float:
    """根据已辨识的 Rs_pu 与 Vdead_pu 计算欧姆自限流安全测试脉冲电压幅值。"""
    v_eff = max(0.0, v_dead_pu) + max(1e-3, rs_pu) * max(0.02, target_i_pu)
    return float(max(min_u_pu, min(max_u_pu, v_eff)))


# =============================================================================
# 阶段 1：静止多台阶直流辨识定子电阻 Rs 与逆变器死区压降 Vdead
# =============================================================================
def fit_rs_dc_steps(
    cols: dict[str, np.ndarray],
    phases: Sequence[str],
    scale: BaseScale,
    *,
    phase_prefix: str = "dc_step_",
    settle_frac: float = 0.45,
    min_i_pu: float = 0.008,
) -> Stage1RsResult:
    """对 LOCK_AXIS (0°) 下多个直流电压台阶稳态点 (Id_pu, Ud_pu) 做线性回归分离 Rs 与 Vdead。"""
    ud = cols.get("ud_ref_PU")
    id_fbk = cols.get("id_fbk_PU")
    if ud is None or id_fbk is None or len(ud) < 20:
        empty = np.empty(0, dtype=np.float64)
        fail_rs = IdentifiedParam("rs", "阶段1 · 静止电阻", "定子单相电阻", "Rs", 0.0, "PU", None, "Ω", 0.0, "FAIL", "未采集到有效内环二进制遥测帧")
        fail_vd = IdentifiedParam("v_dead", "阶段1 · 静止电阻", "逆变器等效死区压降", "Vdead", 0.0, "PU", None, "V", 0.0, "FAIL", "无有效数据")
        return Stage1RsResult(False, "阶段 1 失败：未收到内环二进制 (BIN_INNER) 遥测数据", fail_rs, fail_vd, empty, empty, empty, empty, ("遥测数据为空",))

    n = min(len(ud), len(id_fbk), len(phases))
    ph_arr = np.asarray(phases[:n])
    step_names = sorted({str(p) for p in ph_arr if str(p).startswith(phase_prefix)})

    i_list: list[float] = []
    u_list: list[float] = []
    warnings: list[str] = []

    for sname in step_names:
        idx = np.where(ph_arr == sname)[0]
        if len(idx) < 10:
            continue
        cut = idx[int(len(idx) * settle_frac) :]
        if len(cut) < 5:
            cut = idx
        i_mean = float(np.median(id_fbk[cut]))
        u_mean = float(np.median(ud[cut]))
        if i_mean >= min_i_pu and u_mean > 0.0:
            i_list.append(i_mean)
            u_list.append(u_mean)

    i_pts = np.asarray(i_list, dtype=np.float64)
    u_pts = np.asarray(u_list, dtype=np.float64)

    if len(i_pts) < 2 or (np.max(i_pts) - np.min(i_pts)) < 0.012:
        empty = np.empty(0, dtype=np.float64)
        msg = f"有效导通电流台阶不足 (有效点数={len(i_pts)}, ΔId={float(np.ptp(i_pts)) if len(i_pts) else 0.0:.4f} PU)"
        fail_rs = IdentifiedParam("rs", "阶段1 · 静止电阻", "定子单相电阻", "Rs", 0.0, "PU", None, "Ω", 0.0, "FAIL", msg)
        fail_vd = IdentifiedParam("v_dead", "阶段1 · 静止电阻", "逆变器等效死区压降", "Vdead", 0.0, "PU", None, "V", 0.0, "FAIL", msg)
        return Stage1RsResult(False, f"阶段 1 失败：{msg}，请检查母线供电、电机相线或适当提高最大测试电压", fail_rs, fail_vd, i_pts, u_pts, empty, empty, (msg,))

    # Ud = Rs_pu * Id + Vdead_pu (约束 Rs_pu >= 0, Vdead_pu >= 0)
    a_mat = np.column_stack([i_pts, np.ones_like(i_pts)])
    sol_unconstrained, _, _, _ = np.linalg.lstsq(a_mat, u_pts, rcond=None)
    rs_raw, vd_raw = float(sol_unconstrained[0]), float(sol_unconstrained[1])
    if vd_raw < -0.004:
        warnings.append(f"无约束回归截距为负 ({vd_raw:+.4f} PU)，已施加死区非负物理约束重新拟合")
    sol = _nnls_small(a_mat, u_pts, (True, True))
    rs_pu = float(sol[0])
    v_dead_pu = float(sol[1])

    u_pred = rs_pu * i_pts + v_dead_pu
    r2 = _r2_score(u_pts, u_pred)

    if rs_pu <= 1e-5:
        qual = "FAIL"
        warnings.append("辨识电阻斜率异常趋零")
    elif r2 < 0.96 or len(i_pts) < 3:
        qual = "WARN"
        if r2 < 0.96:
            warnings.append(f"线性度偏低 (R²={r2:.4f} < 0.96)，可能受接触电阻波动或温升影响")
        if len(i_pts) < 3:
            warnings.append("仅 2 个台阶导通，建议至少 3 个导通台阶以提升抗噪精度")
    else:
        qual = "OK"

    rs_si = (rs_pu * scale.z_base_ohm) if scale.is_valid_si else None
    vd_si = (v_dead_pu * scale.vbase_v) if scale.is_valid_si else None

    i_fit = np.linspace(0.0, float(np.max(i_pts)) * 1.08, 32)
    u_fit = rs_pu * i_fit + v_dead_pu

    note_rs = (
        f"{len(i_pts)} 台阶差分回归 (Id = {np.min(i_pts)*scale.ibase_a:.2f} .. {np.max(i_pts)*scale.ibase_a:.2f} A)"
        if scale.is_valid_si
        else f"{len(i_pts)} 台阶差分回归"
    )
    note_vd = "桥臂死区与功率管导通压降等效偏置"
    if scale.is_valid_si and scale.pwm_deadtime_ns > 0:
        note_vd += f" (硬件死区配置 {scale.pwm_deadtime_ns} ns)"

    rs_param = IdentifiedParam(
        key="rs",
        stage="阶段1 · 静止电阻",
        name="定子单相电阻",
        symbol="Rs",
        pu_val=rs_pu,
        pu_unit="PU",
        si_val=rs_si,
        si_unit="Ω",
        r2=r2,
        quality=qual,
        note=note_rs,
    )
    vd_param = IdentifiedParam(
        key="v_dead",
        stage="阶段1 · 静止电阻",
        name="逆变器等效死区压降",
        symbol="Vdead",
        pu_val=v_dead_pu,
        pu_unit="PU",
        si_val=vd_si,
        si_unit="V",
        r2=r2,
        quality=qual if qual != "FAIL" else "WARN",
        note=note_vd,
    )
    ok = qual != "FAIL"
    summary = f"Rs = {rs_param.si_text}, Vdead = {vd_param.si_text}, R² = {r2:.4f}"
    return Stage1RsResult(ok, summary, rs_param, vd_param, i_pts, u_pts, i_fit, u_fit, tuple(warnings))


# =============================================================================
# 阶段 2：静止脉冲暂态辨识直/交轴电感 Ld / Lq
# =============================================================================
def _simulate_rl_zoh(
    t_s: np.ndarray,
    u_eff_pu: np.ndarray,
    i0_pu: float,
    r_eff_pu: float,
    tau_l_s: float,
    pwm_delay_ticks: int = 0,
) -> np.ndarray:
    """精确零阶保持离散 RL 状态递推（支持 0 或 1 拍 TIM1 CCR 影子预装载传输延迟对齐）。"""
    n = len(t_s)
    out = np.empty(n, dtype=np.float64)
    if n == 0:
        return out
    out[0] = i0_pu
    tau_l = max(1e-9, tau_l_s)
    r_eff = max(1e-6, r_eff_pu)
    inv_r = 1.0 / r_eff
    for k in range(n - 1):
        dt = max(1e-7, float(t_s[k + 1] - t_s[k]))
        u_idx = max(0, k - pwm_delay_ticks)
        u_k = float(u_eff_pu[u_idx]) if k >= pwm_delay_ticks else 0.0
        alpha = math.exp(-dt * r_eff / tau_l)
        out[k + 1] = alpha * out[k] + (1.0 - alpha) * u_k * inv_r
    return out


def _simulate_rl_motional_zoh(
    t_s: np.ndarray,
    u_eff_pu: np.ndarray,
    i0_pu: float,
    r_eff_pu: float,
    tau_l_s: float,
    *,
    pwm_delay_ticks: int = 0,
    gamma_em: float = 0.0,
    kappa_theta: float = 0.0,
) -> np.ndarray:
    """机电等效串联 RLC 二阶零阶保持递推（仅含物理电感时间尺度 τL、机电反电势率 γ_em 与电角速度系数 κ_θ，零经验延迟参数）。"""
    if gamma_em <= 1e-9:
        return _simulate_rl_zoh(t_s, u_eff_pu, i0_pu, r_eff_pu, tau_l_s, pwm_delay_ticks=pwm_delay_ticks)
    n = len(t_s)
    out = np.empty(n, dtype=np.float64)
    if n == 0:
        return out
    iq_cur = i0_pu
    om_emf = 0.0
    th_e = 0.0
    out[0] = iq_cur
    tau_l = max(1e-9, tau_l_s)
    r_eff = max(1e-6, r_eff_pu)
    inv_r = 1.0 / r_eff
    for k in range(n - 1):
        dt = max(1e-7, float(t_s[k + 1] - t_s[k]))
        u_idx = max(0, k - pwm_delay_ticks)
        u_k = float(u_eff_pu[u_idx]) if k >= pwm_delay_ticks else 0.0
        c_th = math.cos(th_e)
        u_net = u_k - om_emf * c_th
        alpha = math.exp(-dt * r_eff / tau_l)
        iq_next = alpha * iq_cur + (1.0 - alpha) * u_net * inv_r

        om_next = om_emf + gamma_em * (iq_cur * c_th) * dt
        if om_next < 0.0:
            om_next = 0.0
        th_e += kappa_theta * 0.5 * (om_emf + om_next) * dt
        iq_cur = iq_next
        om_emf = om_next
        out[k + 1] = iq_cur
    return out


def _nelder_mead(
    obj_fn,
    x0: Sequence[float],
    steps: Sequence[float],
    *,
    max_iter: int = 180,
    ftol: float = 1e-13,
) -> tuple[list[float], float]:
    """轻量 N 维 Nelder-Mead 单纯形无导数寻优（纯 Python，零 SciPy 依赖，克服机电耦合参数斜谷脊线）。"""
    n = len(x0)
    simplex = [list(x0)]
    for i in range(n):
        pt = list(x0)
        pt[i] += float(steps[i])
        simplex.append(pt)
    vals = [float(obj_fn(p)) for p in simplex]
    for _ in range(max_iter):
        order = sorted(range(n + 1), key=lambda idx: vals[idx])
        simplex = [simplex[idx] for idx in order]
        vals = [vals[idx] for idx in order]
        if vals[-1] - vals[0] < ftol:
            break
        centroid = [sum(simplex[i][j] for i in range(n)) / n for j in range(n)]
        xr = [centroid[j] + (centroid[j] - simplex[-1][j]) for j in range(n)]
        vr = float(obj_fn(xr))
        if vals[0] <= vr < vals[-2]:
            simplex[-1], vals[-1] = xr, vr
        elif vr < vals[0]:
            xe = [centroid[j] + 2.0 * (xr[j] - centroid[j]) for j in range(n)]
            ve = float(obj_fn(xe))
            if ve < vr:
                simplex[-1], vals[-1] = xe, ve
            else:
                simplex[-1], vals[-1] = xr, vr
        else:
            xc = [centroid[j] + 0.5 * (simplex[-1][j] - centroid[j]) for j in range(n)]
            vc = float(obj_fn(xc))
            if vc < vals[-1]:
                simplex[-1], vals[-1] = xc, vc
            else:
                for i in range(1, n + 1):
                    simplex[i] = [simplex[0][j] + 0.5 * (simplex[i][j] - simplex[0][j]) for j in range(n)]
                    vals[i] = float(obj_fn(simplex[i]))
    return simplex[0], vals[0]


def fit_inductance_pulse(
    cols: dict[str, np.ndarray],
    phases: Sequence[str],
    scale: BaseScale,
    *,
    rs_pu: float,
    v_dead_pu: float,
    axis: str = "d",
    pre_phase: str = "pre_d",
    pulse_phase: str = "pulse_d",
    delta_mech_deg: float = 0.0,
) -> Stage2InductanceResult:
    """基于 20 kHz 组 18 实测 (u_ref, i_fbk) 序列积分最小二乘 + 精确 ZOH 寻优辨识 Ld 或 Lq。"""
    ax = axis.strip().lower()
    assert ax in ("d", "q")
    u_col = "ud_ref_PU" if ax == "d" else "uq_ref_PU"
    i_col = "id_fbk_PU" if ax == "d" else "iq_fbk_PU"
    p_name = "直轴同步电感" if ax == "d" else "交轴同步电感"
    p_sym = "Ld" if ax == "d" else "Lq"
    p_key = "ld" if ax == "d" else "lq"

    t_all = cols.get("t_foc_s")
    u_all = cols.get(u_col)
    i_all = cols.get(i_col)
    empty = np.empty(0, dtype=np.float64)

    if t_all is None or u_all is None or i_all is None or len(t_all) < 16 or rs_pu <= 0.0:
        fp = IdentifiedParam(p_key, "阶段2 · 静止电感", p_name, p_sym, 0.0, "PU", None, "mH", 0.0, "FAIL", "缺少组 18 遥测或前置 Rs 无效")
        return Stage2InductanceResult(False, ax, f"{p_sym} 辨识失败：遥测样本或前置 Rs 无效", fp, 0.0, empty, empty, empty, empty, ("输入数据不足",))

    n = min(len(t_all), len(u_all), len(i_all), len(phases))
    ph_arr = np.asarray(phases[:n])

    pre_idx = np.where(ph_arr == pre_phase)[0]
    if len(pre_idx) >= 4:
        pre_tail = pre_idx[-min(48, len(pre_idx)) :]
        i0_bias = float(np.median(i_all[pre_tail]))
        u0_bias = float(np.median(u_all[pre_tail]))
    else:
        i0_bias = 0.0
        u0_bias = 0.0

    p_idx = np.where(ph_arr == pulse_phase)[0]
    if len(p_idx) < 4:
        fp = IdentifiedParam(p_key, "阶段2 · 静止电感", p_name, p_sym, 0.0, "PU", None, "mH", 0.0, "FAIL", f"未捕获脉冲阶段 {pulse_phase}")
        return Stage2InductanceResult(False, ax, f"{p_sym} 辨识失败：脉冲阶段样本不足", fp, 0.0, empty, empty, empty, empty, ("脉冲样本过少",))

    # 利用主机 phase 标签定位粗窗口，再向后囊括关断后在途缓冲帧，最终以板卡 ISR 同拍 u_ref 增量精确定界脉冲导通平台
    relax_phase = pulse_phase.replace("pulse_", "relax_")
    r_idx = np.where(ph_arr == relax_phase)[0]
    i_start = max(0, int(p_idx[0]) - 8)
    i_end = (int(r_idx[-1]) + 1) if len(r_idx) > 0 else (int(p_idx[-1]) + 1)
    t_seg = t_all[i_start:i_end] - t_all[i_start]
    u_seg = u_all[i_start:i_end].astype(np.float64)
    i_seg = i_all[i_start:i_end].astype(np.float64)

    u_peak = float(np.max(u_seg))
    du_peak = u_peak - max(0.0, u0_bias)
    active_hits = np.where((u_seg - max(0.0, u0_bias)) > max(0.004, 0.12 * du_peak))[0]
    if len(active_hits) == 0 or du_peak < 0.008:
        fp = IdentifiedParam(p_key, "阶段2 · 静止电感", p_name, p_sym, 0.0, "PU", None, "mH", 0.0, "FAIL", "未检测到电压脉冲激励上升沿")
        return Stage2InductanceResult(False, ax, f"{p_sym} 辨识失败：未检测到有效脉冲激励", fp, 0.0, empty, empty, empty, empty, ("无电压跳变",))

    # 截掉脉冲末尾关断下降斜坡，仅保留上升沿与高电平导通平台
    flat_hits = np.where(u_seg >= u0_bias + 0.88 * du_peak)[0]
    k0 = max(0, int(active_hits[0]) - 1)
    k1 = min(len(u_seg), (int(flat_hits[-1]) + 1) if len(flat_hits) > 0 else (int(active_hits[-1]) + 1))
    if k1 - k0 < 6:
        k1 = min(len(u_seg), int(active_hits[-1]) + 2)

    t_s = t_seg[k0:k1] - t_seg[k0]
    u_raw_pu = u_seg[k0:k1]
    i_raw_pu = i_seg[k0:k1]
    di_pu = i_raw_pu - i0_bias
    di_peak = float(np.max(di_pu))
    i_peak_abs = float(np.max(i_raw_pu))

    if len(t_s) < 6 or di_peak < 0.010:
        fp = IdentifiedParam(p_key, "阶段2 · 静止电感", p_name, p_sym, 0.0, "PU", None, "mH", 0.0, "FAIL", f"脉冲电流增量响应过弱 (ΔI={di_peak:.4f} PU)")
        return Stage2InductanceResult(False, ax, f"{p_sym} 辨识失败：电流增量过小 ({di_peak:.4f} PU)", fp, 0.0, t_s * 1e3, i_raw_pu, empty, u_raw_pu, ("电流响应过小",))

    warnings: list[str] = []

    # 构造有效增量驱动电压 u_eff(t)：
    # - 凡尾段已进入无回落静止稳态平台（无论是否带预偏置电流，如 D 轴脉冲或锁轴 Q 轴脉冲），
    #   直接以稳态欧姆平衡 u_bias_eff = u_tail - rs_pu * di_tail 校准电压台阶死区偏置，既对齐稳态渐近线又保持铜阻 rs_pu 恒定不变；
    # - 若存在自由轴峰后反电势回落（无稳态平顶）：带预偏置时取 u - u0_bias，零电流起跳 Q 轴取三相 β 轴 Clarke 死区投影 (√3/2)*Vdead_d。
    vd_eff = max(0.0, float(v_dead_pu))
    use_bias_step = (u0_bias > 0.40 * vd_eff) and (i0_bias > 0.010)
    r_eff = float(rs_pu)
    k_peak = int(np.argmax(di_pu))
    if len(di_pu) >= 9:
        di_smooth = np.convolve(di_pu, np.full(5, 0.2), mode="valid")
        k_peak_sm = int(np.argmax(di_smooth)) + 2
        di_peak_sm = float(np.max(di_smooth))
    else:
        k_peak_sm = k_peak
        di_peak_sm = di_peak
    end_slice = slice(max(0, len(t_s) - max(4, int(len(t_s) * 0.16))), len(t_s))
    i_end_med = float(np.median(di_pu[end_slice])) if len(t_s) >= 8 else di_peak_sm
    peaked_early = k_peak_sm < int(len(t_s) * 0.80)
    has_clear_droop = peaked_early and (i_end_med < 0.90 * di_peak_sm)

    tail_slice = slice(int(len(t_s) * 0.68), len(t_s))
    i_tail_med = float(np.median(di_pu[tail_slice])) if len(t_s) >= 12 else di_peak_sm
    u_raw_tail = float(np.median(u_raw_pu[tail_slice])) if len(t_s) >= 12 else float(np.max(u_raw_pu))
    vd_axis = (vd_eff * (math.sqrt(3.0) * 0.5)) if ax == "q" else vd_eff
    base_bias_nom = u0_bias if use_bias_step else vd_axis
    i_ohm_est = max(0.0, u_raw_tail - base_bias_nom) / max(1e-6, r_eff)

    # D 轴磁锁无旋转反电势，稳态尾段偏差纯属静态死区/管压降增量；Q 轴尾段低于欧姆预期时属于运动反电势亏损，绝不能当作 t=0 静态电压偏置扣除
    has_emf_deficit = (ax == "q") and (i_ohm_est > 0.015) and (i_end_med < 0.94 * i_ohm_est)
    has_flat_tail = (not has_clear_droop) and (not has_emf_deficit) and (i_tail_med >= 0.95 * di_peak_sm) and (k_peak_sm >= int(len(t_s) * 0.35))

    if len(t_s) >= 20 and has_flat_tail and ax == "d":
        i_tail_std = float(np.std(di_pu[tail_slice]))
        base_bias = base_bias_nom
        if i_tail_med > 0.012 and i_tail_std < 0.065 * i_tail_med and u_raw_tail > 0.0:
            u_bias_local = u_raw_tail - r_eff * i_tail_med
            max_shift = max(0.35 * vd_eff, 0.22 * (u_raw_tail - base_bias), 0.008)
            if abs(u_bias_local - base_bias) <= max_shift:
                base_bias = u_bias_local
        u_eff = np.maximum(0.0, u_raw_pu - max(0.0, base_bias))
    else:
        u_eff = np.maximum(0.0, u_raw_pu - max(0.0, base_bias_nom))

    # 1. 积分型最小二乘闭式初值：tau_L * (di(t) - di(0)) = \int_0^t [u_eff - r_eff * di] d\tau
    hit_90 = np.where(di_pu >= 0.90 * di_peak)[0]
    k_rise_end = int(hit_90[0]) + 2 if len(hit_90) > 0 else len(t_s)
    k_rise_end = max(min(len(t_s), 6), min(len(t_s), k_rise_end))

    integrand = u_eff[:k_rise_end] - r_eff * di_pu[:k_rise_end]
    dt_arr = np.diff(t_s[:k_rise_end])
    trap = 0.5 * (integrand[:-1] + integrand[1:]) * dt_arr
    phi = np.concatenate([[0.0], np.cumsum(trap)])
    di_shift = di_pu[:k_rise_end] - di_pu[0]

    denom = float(np.dot(di_shift, di_shift))
    tau_l_init = float(np.dot(di_shift, phi) / denom) if denom > 1e-12 else (1e-3 * r_eff)
    tau_l_init = max(1e-6, tau_l_init)

    # 2. 纯静止转子 ZOH 离散状态方程对数网格 + 0/1 拍 TIM1 PWM 影子装载延迟联合寻优
    k_eval_end = min(len(t_s), max(k_rise_end + 10, int(k_rise_end * 2.10)))
    t_eval = t_s[:k_eval_end]
    u_eval = u_eff[:k_eval_end]
    di_eval = di_pu[:k_eval_end]

    lo = max(1e-7, tau_l_init * 0.25)
    hi = max(lo * 10.0, tau_l_init * 3.0)
    grid = np.geomspace(lo, hi, 64)
    best_tau_l = tau_l_init
    best_delay = 0
    best_mse = float("inf")
    for d_ticks in (0, 1):
        for cand in grid:
            pred = _simulate_rl_zoh(t_eval, u_eval, float(di_eval[0]), r_eff, float(cand), pwm_delay_ticks=d_ticks)
            mse = float(np.mean((di_eval - pred) ** 2))
            if mse < best_mse:
                best_mse = mse
                best_tau_l = float(cand)
                best_delay = d_ticks

    fine_grid = np.geomspace(max(1e-7, best_tau_l * 0.82), best_tau_l * 1.18, 48)
    for cand in fine_grid:
        pred = _simulate_rl_zoh(t_eval, u_eval, float(di_eval[0]), r_eff, float(cand), pwm_delay_ticks=best_delay)
        mse = float(np.mean((di_eval - pred) ** 2))
        if mse < best_mse:
            best_mse = mse
            best_tau_l = float(cand)

    di_fit_stalled = _simulate_rl_zoh(t_s, u_eff, float(di_pu[0]), r_eff, best_tau_l, pwm_delay_ticks=best_delay)
    mse_stalled_full = float(np.mean((di_pu - di_fit_stalled) ** 2))
    r2_stalled_full = _r2_score(di_pu, di_fit_stalled)

    di_fit_full = di_fit_stalled
    r2 = _r2_score(di_eval, di_fit_stalled[:k_eval_end])
    used_motional_emf = False

    # 3. 自由轴 Q 轴机电等效串联 RLC 反电势剥离：仅在确有明显峰后反电势回落 (has_motional_droop) 时激活，
    #    只保留最小完备物理自由度 (tau_L, gamma_em, kappa_theta)，严禁引入延迟/初角等过参数化自由度以保证电感全局可辨识性
    has_motional_droop = has_clear_droop or has_emf_deficit or (peaked_early and i_end_med < 0.96 * di_peak_sm and r2_stalled_full < 0.980)
    if ax == "q" and len(t_s) >= 20 and has_motional_droop:
        we_base = max(10.0, scale.w_elec_base_rads)
        em_best_mse = mse_stalled_full
        em_best_tau = best_tau_l
        em_best_pred = di_fit_stalled
        em_found = False

        nu_grid = np.geomspace(2.0, 500.0, 16)
        tau_seeds = (best_tau_l * 0.84, best_tau_l * 0.98)
        di0 = float(di_pu[0])
        gamma_cap = float(rs_pu) * 4000.0
        kap_cap = we_base * 12.0

        for d_ticks in (0, 1):
            seed_mse = float("inf")
            seed_p = [best_tau_l, 0.0, we_base * 1.4]
            for nu_val in nu_grid:
                g_cand = float(rs_pu) * float(nu_val)
                for tau_c in tau_seeds:
                    pred_c = _simulate_rl_motional_zoh(
                        t_s,
                        u_eff,
                        di0,
                        float(rs_pu),
                        float(tau_c),
                        pwm_delay_ticks=d_ticks,
                        gamma_em=g_cand,
                        kappa_theta=we_base * 1.4,
                    )
                    mse_c = float(np.mean((di_pu - pred_c) ** 2))
                    if mse_c < seed_mse:
                        seed_mse = mse_c
                        seed_p = [float(tau_c), g_cand, we_base * 1.4]

            def _em_obj(p_vec: Sequence[float], _dtk: int = d_ticks) -> float:
                if (
                    p_vec[0] <= 1e-7
                    or p_vec[1] < 0.0
                    or p_vec[1] > gamma_cap
                    or p_vec[2] < 0.0
                    or p_vec[2] > kap_cap
                ):
                    return 1e9
                pr = _simulate_rl_motional_zoh(
                    t_s,
                    u_eff,
                    di0,
                    float(rs_pu),
                    float(p_vec[0]),
                    pwm_delay_ticks=_dtk,
                    gamma_em=float(p_vec[1]),
                    kappa_theta=float(p_vec[2]),
                )
                return float(np.mean((di_pu - pr) ** 2))

            init_steps = (
                max(1e-6, seed_p[0] * 0.15),
                max(0.5, seed_p[1] * 0.25),
                max(10.0, seed_p[2] * 0.25),
            )
            opt_p, opt_mse = _nelder_mead(_em_obj, seed_p, init_steps, max_iter=140)
            if opt_p[1] > 1e-6 and opt_mse < em_best_mse:
                em_best_mse = opt_mse
                em_best_tau = float(opt_p[0])
                em_best_pred = _simulate_rl_motional_zoh(
                    t_s,
                    u_eff,
                    di0,
                    float(rs_pu),
                    float(opt_p[0]),
                    pwm_delay_ticks=d_ticks,
                    gamma_em=float(opt_p[1]),
                    kappa_theta=float(opt_p[2]),
                )
                em_found = True

        if em_found and em_best_mse < 0.75 * mse_stalled_full:
            best_tau_l = em_best_tau
            di_fit_full = em_best_pred
            r2 = _r2_score(di_pu, di_fit_full)
            used_motional_emf = True
        else:
            r2 = _r2_transient_step(t_s, di_pu, di_fit_stalled, best_tau_l / max(1e-6, rs_pu), di_peak_sm)
    else:
        r2 = _r2_transient_step(t_s, di_pu, di_fit_stalled, best_tau_l / max(1e-6, rs_pu), di_peak_sm)

    i_fit_full = di_fit_full + i0_bias
    i_pu = i_raw_pu
    u_pu = u_raw_pu

    # 换算回标幺值与物理值：tau_L = L_pu / w_elec_base => L_pu = tau_L * w_elec_base
    l_pu = best_tau_l * scale.w_elec_base_rads
    tau_e_s = best_tau_l / max(1e-6, rs_pu)
    tau_e_ms = tau_e_s * 1000.0
    l_mh = (l_pu * scale.l_base_h * 1000.0) if scale.is_valid_si else None

    min_dt_s = float(np.median(np.diff(t_s))) if len(t_s) > 1 else (1.0 / scale.foc_freq_hz)
    rise_samples = tau_e_s / max(1e-6, min_dt_s)

    unmodeled_motion = ax == "q" and abs(delta_mech_deg) > 12.0 and (not used_motional_emf)
    if unmodeled_motion:
        warnings.append(f"Q 轴脉冲期间检测到转子转动 (Δθm={delta_mech_deg:+.1f}°) 且未能闭环分离反电势，建议手扶锁轴复测")

    if l_pu <= 0.0 or r2 < 0.70:
        qual = "FAIL"
        warnings.append(f"RL 暂态拟合度过低 (R²={r2:.4f})")
    elif r2 < 0.92 or rise_samples < 2.5 or unmodeled_motion:
        qual = "WARN"
        if rise_samples < 2.5:
            warnings.append(f"电气时间常数 τe={tau_e_ms:.3f} ms 仅跨 {rise_samples:.1f} 个采样拍，接近采样分辨率下限")
        if r2 < 0.92:
            warnings.append(f"暂态波形存在非线性饱和或噪声干扰 (R²={r2:.4f})")
    else:
        qual = "OK"

    i_peak_txt = f"{i_peak_abs * scale.ibase_a:.2f} A" if scale.is_valid_si else f"{i_peak_abs:.3f}"
    emf_tag = " (已剥离自由轴起转反电势)" if used_motional_emf else ""
    note = f"电气时间常数 τe = {tau_e_ms:.2f} ms (约 {rise_samples:.1f} 拍), 峰值电流 {i_peak_txt}{emf_tag}"
    l_param = IdentifiedParam(
        key=p_key,
        stage="阶段2 · 静止电感",
        name=p_name,
        symbol=p_sym,
        pu_val=l_pu,
        pu_unit="PU",
        si_val=l_mh,
        si_unit="mH",
        r2=r2,
        quality=qual,
        note=note,
    )
    summary = f"{p_sym} = {l_param.si_text}, τe = {tau_e_ms:.2f} ms, R² = {r2:.4f}"
    return Stage2InductanceResult(
        ok=(qual != "FAIL"),
        axis=ax,
        summary=summary,
        l_param=l_param,
        tau_e_ms=tau_e_ms,
        t_ms=t_s * 1000.0,
        i_meas_pu=i_pu,
        i_fit_pu=i_fit_full,
        u_meas_pu=u_pu,
        warnings=tuple(warnings),
    )


def _r2_transient_step(
    t_s: np.ndarray,
    y_true: np.ndarray,
    y_pred: np.ndarray,
    tau_s: float,
    step_amp: float,
    *,
    t_offset_s: float = 0.0,
) -> float:
    """尺度不变一阶阶跃 R² 评估：按 ~8·τ 聚焦暂态上升与稳态衔接区，消除快响应电机在长平顶期被 ADC 白噪声稀释总方差。"""
    r2_full = _r2_score(y_true, y_pred)
    if len(t_s) < 16 or tau_s <= 0.0:
        return r2_full
    t_win = max(0.005, float(t_offset_s) + 8.0 * float(tau_s))
    if float(t_s[-1]) <= t_win * 1.15:
        return r2_full
    tail_sl = slice(int(len(t_s) * 0.60), len(t_s))
    tail_rms = float(np.sqrt(np.mean((y_true[tail_sl] - y_pred[tail_sl]) ** 2)))
    if tail_rms > 0.12 * max(1e-5, abs(step_amp)):
        return r2_full
    k_win = int(np.searchsorted(t_s, t_win, side="right"))
    k_win = max(min(len(t_s), 16), k_win)
    return max(r2_full, _r2_score(y_true[:k_win], y_pred[:k_win]))


# =============================================================================
# 阶段 3：空载开环自同步旋转辨识永磁磁链 ψf 与机械惯量/摩擦 (J/Tm, B, Tc)
# =============================================================================
def _extract_speed_nodes(
    t_s: np.ndarray,
    spd_meas: np.ndarray,
    spd_alt: np.ndarray | None,
    new_edge: np.ndarray | None,
    main_state: np.ndarray | None,
    hall_raw: np.ndarray | None = None,
    scale: BaseScale | None = None,
    elec_angle_deg: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, str]:
    """跨传感器通用无偏速度节点提取 (t_nodes, w_nodes, idx_nodes, mode_tag)，统一按整电周期 (360°e) 剥离空间几何纹波。

    - 离散开关霍尔 (`hall_6edge` / `hall_edge`)：支持 `hall_v1`（`hall_raw` 存在 >=3 个合法扇区码 1..6）与 `obs_v2`
      （无 `hall_raw` 时依据稀疏 `new_edge` 与相邻边沿 ~60° 电角步距识别离散六扇区），以连续 6 扇区调和平均
      `6 / sum(1 / w_j)` 精确重构跨 360° 电周期转速；
    - 连续传感器 (`elec_cycle_cont`，含 ABZ / ABS 磁编 / 无感)：按当地实时电周期 `Te(t) = 2π / ωe(t)`（限幅 8..40 ms）
      做零相位对称积分平均，同时消零外环定周期测速阶梯噪声与磁编/极距 `1fe, 2fe, ...` 空间偏心谐波。
    """
    n = len(t_s)
    if main_state is not None and len(main_state) == n and np.any(main_state == 5):
        run_mask = main_state == 5
    else:
        run_mask = np.ones(n, dtype=bool)

    n_run = max(1, int(np.sum(run_mask)))
    is_discrete_hall = False
    has_hall_codes = False
    edge_idx = np.empty(0, dtype=np.int64)
    if new_edge is not None and len(new_edge) == n:
        ne_bin = (new_edge > 0) & run_mask
        ne_rising = ne_bin.copy()
        ne_rising[1:] = ne_bin[1:] & (~ne_bin[:-1])
        cand_edges = np.where(ne_rising)[0]
        sparse_edges = (10 <= len(cand_edges)) and (int(np.sum(ne_bin)) < int(0.30 * n_run))
        if sparse_edges:
            if hall_raw is not None and len(hall_raw) == n:
                valid_codes = np.unique(hall_raw[run_mask & (hall_raw >= 1) & (hall_raw <= 6)])
                if len(valid_codes) >= 3:
                    is_discrete_hall = True
                    has_hall_codes = True
                    edge_idx = cand_edges
            elif elec_angle_deg is not None and len(elec_angle_deg) == n:
                # obs_v2 标准帧无 hall_raw 时：用稀疏换相沿相邻电角增量中位数是否落在 60° 扇区宽区间识别开关霍尔
                de = np.abs(((np.diff(elec_angle_deg[cand_edges]) + 180.0) % 360.0) - 180.0)
                if len(de) >= 8 and (42.0 <= float(np.median(de)) <= 78.0):
                    is_discrete_hall = True
                    edge_idx = cand_edges

    if is_discrete_hall:
        # 优先采用跨 6 个连续霍尔换相沿（严格 360° 完整电周期）的调和平均消除六扇区几何宽度误差
        if len(edge_idx) >= 20:
            t6_list: list[float] = []
            w6_list: list[float] = []
            k6_list: list[int] = []
            for m in range(6, len(edge_idx)):
                k_start = int(edge_idx[m - 6])
                k_end = int(edge_idx[m])
                dt_rev = float(t_s[k_end] - t_s[k_start])
                if dt_rev <= 6e-4 or dt_rev > 0.45:
                    continue
                if has_hall_codes and hall_raw is not None:
                    r0 = int(hall_raw[k_start])
                    r1 = int(hall_raw[k_end])
                    if (1 <= r0 <= 6) and (1 <= r1 <= 6) and (r0 != r1):
                        continue
                elif elec_angle_deg is not None:
                    d360 = abs(((float(elec_angle_deg[k_end]) - float(elec_angle_deg[k_start]) + 180.0) % 360.0) - 180.0)
                    if d360 > 30.0:
                        continue
                sec_indices = edge_idx[m - 5 : m + 1]
                sec_w = spd_meas[sec_indices].astype(np.float64)
                sec_dt = np.diff(t_s[edge_idx[m - 6 : m + 1]])
                if np.any(sec_w <= 0.03) or np.any(sec_dt <= 5e-5) or float(np.max(sec_dt)) > 0.18:
                    continue
                w_rev = 6.0 / float(np.sum(1.0 / sec_w))
                t_mid = 0.5 * float(t_s[k_start] + t_s[k_end])
                k_mid = (k_start + k_end) // 2
                t6_list.append(t_mid)
                w6_list.append(w_rev)
                k6_list.append(k_mid)
            if len(t6_list) >= 12:
                return (
                    np.asarray(t6_list, dtype=np.float64),
                    np.asarray(w6_list, dtype=np.float64),
                    np.asarray(k6_list, dtype=np.int64),
                    "hall_6edge",
                )

        if len(edge_idx) >= 14:
            t_list: list[float] = []
            w_list: list[float] = []
            k_list: list[int] = []
            for m in range(1, len(edge_idx)):
                k_prev = int(edge_idx[m - 1])
                k_cur = int(edge_idx[m])
                dt_sec = float(t_s[k_cur] - t_s[k_prev])
                w_val = float(spd_meas[k_cur])
                if dt_sec > 1e-4 and w_val > 0.04:
                    t_mid = 0.5 * float(t_s[k_prev] + t_s[k_cur])
                    k_mid = (k_prev + k_cur) // 2
                    t_list.append(t_mid)
                    w_list.append(w_val)
                    k_list.append(k_mid)
            if len(t_list) >= 10:
                return (
                    np.asarray(t_list, dtype=np.float64),
                    np.asarray(w_list, dtype=np.float64),
                    np.asarray(k_list, dtype=np.int64),
                    "hall_edge",
                )

    # 连续传感器通用路径（ABZ / ABS 磁编 / 无感）：按当地整电周期 Te(t) 自适应对称积分消零空间几何纹波
    src = spd_meas
    if float(np.max(np.abs(src))) < 0.02 and spd_alt is not None and len(spd_alt) == n:
        src = spd_alt

    dt_med = float(np.median(np.diff(t_s))) if n > 2 else 1e-4
    dt_safe = max(1e-6, dt_med)
    stride = max(1, int(round(0.015 / dt_safe)))
    probe_hw = max(2, int(round(0.015 / dt_safe)))
    max_half_s = 0.032  # 单侧最大半窗 32 ms (总窗宽上限 64 ms，兼顾低速整电周期去偏心与起转拐点保真)
    max_pad = max(probe_hw + 2, int(math.ceil(max_half_s / dt_safe)) + 2)
    we_base = scale.w_elec_base_rads if (scale is not None and scale.w_elec_base_rads > 1.0) else 0.0

    t_list = []
    w_list = []
    k_list = []
    for center in range(probe_hw, n - probe_hw, stride):
        if not run_mask[center]:
            continue
        p0 = max(0, center - probe_hw)
        p1 = min(n, center + probe_hw + 1)
        w_rough = float(np.mean(src[p0:p1]))
        if w_rough <= 0.04:
            continue
        if we_base > 0.0:
            # 第二遍按粗速度对应的一个电周期重估局部均值，避免 1fe 大幅偏心波峰拉偏窗口宽度
            te_0 = min(2.0 * max_half_s, max(3.0 * dt_safe, (2.0 * math.pi) / (w_rough * we_base)))
            hw0 = min(center, (n - 1) - center, max(1, int(round(0.5 * te_0 / dt_safe))))
            w_refined = float(np.mean(src[center - hw0 : center + hw0 + 1]))
            if w_refined <= 0.04:
                continue
            te_local_s = min(2.0 * max_half_s, max(3.0 * dt_safe, (2.0 * math.pi) / (w_refined * we_base)))
            # 亚采样精度严格对称箱型核：总等效宽度 (2*k_int + 1 + 2*frac)*dt == te_local_s，匀加速斜率项精确抵消为零
            half_span = max(0.0, 0.5 * (te_local_s / dt_safe) - 0.5)
            max_avail = min(center, (n - 1) - center, max_pad)
            k_int = min(int(math.floor(half_span)), max(0, max_avail - 1))
            frac = min(1.0, max(0.0, half_span - float(k_int))) if (k_int + 1 <= max_avail) else 0.0
            core_sum = float(np.sum(src[center - k_int : center + k_int + 1]))
            edge_sum = float(src[center - k_int - 1] + src[center + k_int + 1]) if frac > 1e-6 else 0.0
            w_val = (core_sum + frac * edge_sum) / (float(2 * k_int + 1) + 2.0 * frac)
        else:
            hw_fb = min(center, (n - 1) - center, max(1, stride // 3))
            w_val = float(np.mean(src[center - hw_fb : center + hw_fb + 1]))
        if w_val > 0.04:
            t_list.append(float(t_s[center]))
            w_list.append(w_val)
            k_list.append(center)

    return (
        np.asarray(t_list, dtype=np.float64),
        np.asarray(w_list, dtype=np.float64),
        np.asarray(k_list, dtype=np.int64),
        "elec_cycle_cont",
    )


def _simulate_mech_traj(
    dt_nodes: np.ndarray,
    te_avg_seg: np.ndarray,
    w0: float,
    tm_s: float,
    b_pu: float,
    tc_pu: float,
) -> np.ndarray:
    """精确零阶保持前向积分一阶机械运动方程，返回全速度节点重构轨迹。"""
    n_nd = len(dt_nodes) + 1
    w_sim = np.empty(n_nd, dtype=np.float64)
    w_sim[0] = max(0.0, w0)
    tm_eff = max(1e-6, tm_s)
    if b_pu > 1e-7:
        inv_b = 1.0 / b_pu
        rate = b_pu / tm_eff
        for j in range(n_nd - 1):
            alpha_m = math.exp(-float(dt_nodes[j]) * rate)
            w_inf = (float(te_avg_seg[j]) - tc_pu) * inv_b
            nxt = alpha_m * w_sim[j] + (1.0 - alpha_m) * w_inf
            w_sim[j + 1] = nxt if nxt > 0.0 else 0.0
    else:
        inv_tm = 1.0 / tm_eff
        for j in range(n_nd - 1):
            nxt = w_sim[j] + (float(te_avg_seg[j]) - tc_pu) * inv_tm * float(dt_nodes[j])
            w_sim[j + 1] = nxt if nxt > 0.0 else 0.0
    return w_sim


def fit_flux_and_mechanics(
    cols: dict[str, np.ndarray],
    phases: Sequence[str],
    scale: BaseScale,
    *,
    rs_pu: float,
    ld_pu: float,
    lq_pu: float,
    steady_prefix: str = "vq_step_",
    settle_frac: float = 0.50,
) -> Stage3RotationalResult:
    """基于组 16 (BIN_ADRC/CTRL) 连续旋转轨迹解耦辨识永磁磁链 ψf 与机械参数 (Tm/J, B, Tc)。"""
    t_all = cols.get("t_foc_s")
    uq = cols.get("uq_ref_PU")
    iq = cols.get("iq_fbk_PU")
    id_fbk = cols.get("id_fbk_PU")
    spd_meas = cols.get("spd_meas_PU")
    spd_alt = cols.get("spd_obs_PU")
    if spd_alt is None:
        spd_alt = cols.get("spd_filt_PU")
    new_edge = cols.get("new_edge")
    main_state = cols.get("main_state")
    hall_raw = cols.get("hall_raw")
    empty = np.empty(0, dtype=np.float64)

    def _fail(msg: str) -> Stage3RotationalResult:
        f_flx = IdentifiedParam("flux", "阶段3 · 旋转电磁与机械", "永磁体磁链", "ψf", 0.0, "PU", None, "Wb", 0.0, "FAIL", msg)
        f_j = IdentifiedParam("inertia", "阶段3 · 旋转电磁与机械", "系统转动惯量", "J", 0.0, "s", None, "kg·m²", 0.0, "FAIL", msg)
        f_b = IdentifiedParam("viscous_b", "阶段3 · 旋转电磁与机械", "粘滞摩擦系数", "B", 0.0, "PU", None, "N·m·s/rad", 0.0, "FAIL", msg)
        f_tc = IdentifiedParam("coulomb_tc", "阶段3 · 旋转电磁与机械", "库仑摩擦转矩", "Tc", 0.0, "PU", None, "N·m", 0.0, "FAIL", msg)
        return Stage3RotationalResult(False, f"阶段 3 失败：{msg}", f_flx, f_j, f_b, f_tc, empty, empty, empty, empty, empty, empty, empty, (msg,))

    if t_all is None or uq is None or iq is None or id_fbk is None or spd_meas is None or len(t_all) < 40:
        return _fail("未采集到有效的组 16 旋转遥测数据")
    if rs_pu <= 0.0:
        return _fail("前置定子电阻 Rs 无效，请先完成阶段 1")

    n = min(len(t_all), len(uq), len(iq), len(id_fbk), len(spd_meas), len(phases))
    t_s = (t_all[:n] - t_all[0]).astype(np.float64)
    uq_s = uq[:n].astype(np.float64)
    iq_s = iq[:n].astype(np.float64)
    id_s = id_fbk[:n].astype(np.float64)
    w_raw = spd_meas[:n].astype(np.float64)
    if float(np.max(np.abs(w_raw))) < 0.02 and spd_alt is not None and len(spd_alt) >= n:
        w_raw = spd_alt[:n].astype(np.float64)
    ph_arr = np.asarray(phases[:n])
    warnings: list[str] = []

    # -------------------------------------------------------------------------
    # Step 3a: 多稳速平台回归辨识永磁体磁链 ψf_pu
    #   Eq_pu = Uq_pu - Rs_pu * Iq_pu - w_pu * Ld_pu * Id_pu = ψf_pu * w_pu + Vdead_q
    # -------------------------------------------------------------------------
    step_names = sorted({str(p) for p in ph_arr if str(p).startswith(steady_prefix)})
    w_pts_list: list[float] = []
    eq_pts_list: list[float] = []

    for sname in step_names:
        idx = np.where(ph_arr == sname)[0]
        if len(idx) < 20:
            continue
        cut = idx[int(len(idx) * settle_frac) :]
        w_m = float(np.mean(w_raw[cut]))
        uq_m = float(np.mean(uq_s[cut]))
        iq_m = float(np.mean(iq_s[cut]))
        id_m = float(np.mean(id_s[cut]))
        if w_m >= 1.92:
            warnings.append(f"台阶 {sname} 转速 ({w_m:.3f} PU) 触及 Q14 遥测满量程上限，已剔除以防斜率失真")
            continue
        if w_m > 0.06:
            eq_m = uq_m - rs_pu * iq_m - w_m * max(0.0, ld_pu) * id_m
            w_pts_list.append(w_m)
            eq_pts_list.append(eq_m)

    w_pts = np.asarray(w_pts_list, dtype=np.float64)
    eq_pts = np.asarray(eq_pts_list, dtype=np.float64)
    if len(w_pts) < 2 or float(np.ptp(w_pts)) < 0.06:
        return _fail(f"有效稳态速度台阶不足 (点数={len(w_pts)}, Δω={float(np.ptp(w_pts)) if len(w_pts) else 0.0:.3f} PU)，请确认转轴未卡滞")

    a_flx = np.column_stack([w_pts, np.ones_like(w_pts)])
    sol_flx, _, _, _ = np.linalg.lstsq(a_flx, eq_pts, rcond=None)
    flux_pu = float(sol_flx[0])
    vdead_q_pu = float(sol_flx[1])
    if flux_pu <= 1e-4:
        return _fail(f"反电势斜率异常 (ψf_pu={flux_pu:.5f})，请核对传感器方向极性")

    r2_flux = _r2_score(eq_pts, flux_pu * w_pts + vdead_q_pu)
    w_line = np.linspace(0.0, float(np.max(w_pts)) * 1.08, 32)
    eq_line = flux_pu * w_line + vdead_q_pu

    flux_qual = "OK" if (r2_flux >= 0.97 and len(w_pts) >= 3) else "WARN"
    if r2_flux < 0.97:
        warnings.append(f"稳态反电势线性度偏低 (R²={r2_flux:.4f})")

    flux_si = (flux_pu * scale.flux_base_wb) if scale.is_valid_si else None
    if scale.is_valid_si and flux_si is not None:
        # 顺带换算国内电机铭牌常用的线反电势有效值常数 Ke (V_ll,rms / krpm) 供工程师直观核对
        # E_phase_peak(1000rpm) = p * (2*pi*1000/60) * flux_wb; E_ll_rms = sqrt(3)/sqrt(2) * E_phase_peak
        ke_v_krpm = math.sqrt(1.5) * float(scale.pole_pairs) * (2000.0 * math.pi / 60.0) * flux_si
        flux_note = (
            f"{len(w_pts)} 稳速点线性回归 ({np.min(w_pts)*scale.spd_base_rpm:.0f} .. "
            f"{np.max(w_pts)*scale.spd_base_rpm:.0f} rpm, 折合线反电势 Ke ≈ {ke_v_krpm:.2f} Vrms/krpm)"
        )
    else:
        flux_note = f"{len(w_pts)} 稳速点线性回归"
    flux_param = IdentifiedParam(
        key="flux",
        stage="阶段3 · 旋转电磁与机械",
        name="永磁体磁链",
        symbol="ψf",
        pu_val=flux_pu,
        pu_unit="PU",
        si_val=flux_si,
        si_unit="Wb",
        r2=r2_flux,
        quality=flux_qual,
        note=flux_note,
    )

    # -------------------------------------------------------------------------
    # Step 3b: 6 霍尔沿整电周期去纹波 + 输出误差 (Output-Error) 全轨迹无偏寻优辨识 Tm(J), B_pu, Tc_pu
    # -------------------------------------------------------------------------
    elec_angle = cols.get("elec_angle_deg")
    te_pu = flux_pu * iq_s + (max(0.0, ld_pu) - max(0.0, lq_pu)) * id_s * iq_s
    t_nodes, w_nodes, _, node_mode = _extract_speed_nodes(
        t_s,
        w_raw,
        spd_alt[:n].astype(np.float64) if (spd_alt is not None and len(spd_alt) >= n) else None,
        new_edge[:n] if (new_edge is not None and len(new_edge) >= n) else None,
        main_state[:n] if (main_state is not None and len(main_state) >= n) else None,
        hall_raw[:n] if (hall_raw is not None and len(hall_raw) >= n) else None,
        scale=scale,
        elec_angle_deg=elec_angle[:n].astype(np.float64) if (elec_angle is not None and len(elec_angle) >= n) else None,
    )

    if len(t_nodes) < 8 or float(np.ptp(w_nodes)) < 0.08:
        return _fail("动态加减速有效速度节点不足，无法可靠分离转动惯量与摩擦")

    dt_all = np.diff(t_s)
    cum_te = np.concatenate([[0.0], np.cumsum(0.5 * (te_pu[:-1] + te_pu[1:]) * dt_all)])
    cum_te_at_nodes = np.interp(t_nodes, t_s, cum_te)

    dt_nodes = np.maximum(1e-6, np.diff(t_nodes))
    te_avg_seg = np.diff(cum_te_at_nodes) / dt_nodes
    cum_w_at_nodes = np.concatenate([[0.0], np.cumsum(0.5 * (w_nodes[:-1] + w_nodes[1:]) * dt_nodes)])

    # 1) 提取稳速平台平均电磁转矩锚点 (dω/dt ≈ 0 => Te_ss = B * w_ss + Tc，与惯量 J 完全解耦)
    ss_w_list: list[float] = []
    ss_te_list: list[float] = []
    for sname in step_names:
        idx = np.where(ph_arr == sname)[0]
        if len(idx) < 20:
            continue
        cut = idx[int(len(idx) * settle_frac) :]
        w_m = float(np.mean(w_raw[cut]))
        if 0.06 < w_m < 0.96:
            ss_w_list.append(w_m)
            ss_te_list.append(float(np.mean(te_pu[cut])))

    # 2) 构建中长跨度动量积分窗口用于初值估计与给定 Tm 下的摩擦闭式求解
    n_nd = len(t_nodes)
    if node_mode in ("hall_6edge", "hall_edge"):
        raw_strides = (max(6, n_nd // 14), max(12, n_nd // 6), max(18, n_nd // 3))
        strides = sorted({max(6, (s // 6) * 6) if n_nd >= 18 else max(2, s) for s in raw_strides})
    else:
        strides = sorted({max(2, n_nd // 16), max(4, n_nd // 7), max(8, n_nd // 3)})

    win_dw_dt: list[float] = []
    win_w_avg: list[float] = []
    win_te_avg: list[float] = []
    for st in strides:
        if st >= n_nd:
            continue
        for a in range(0, n_nd - st):
            b = a + st
            dt_ab = float(t_nodes[b] - t_nodes[a])
            if dt_ab < 0.08 or dt_ab > 3.0:
                continue
            if float(np.max(dt_nodes[a:b])) > 0.35:
                continue
            win_dw_dt.append(float(w_nodes[b] - w_nodes[a]) / dt_ab)
            win_w_avg.append(float(cum_w_at_nodes[b] - cum_w_at_nodes[a]) / dt_ab)
            win_te_avg.append(float(cum_te_at_nodes[b] - cum_te_at_nodes[a]) / dt_ab)

    if len(win_dw_dt) < 6:
        # 短序列回退宽松窗口
        for st in sorted({max(1, n_nd // 10), max(2, n_nd // 4)}):
            for a in range(0, max(0, n_nd - st)):
                b = a + st
                dt_ab = float(t_nodes[b] - t_nodes[a])
                if 0.01 < dt_ab <= 3.0 and float(np.max(dt_nodes[a:b])) <= 0.35:
                    win_dw_dt.append(float(w_nodes[b] - w_nodes[a]) / dt_ab)
                    win_w_avg.append(float(cum_w_at_nodes[b] - cum_w_at_nodes[a]) / dt_ab)
                    win_te_avg.append(float(cum_te_at_nodes[b] - cum_te_at_nodes[a]) / dt_ab)

    if len(win_dw_dt) < 4:
        return _fail("有效连续积分窗口不足")

    arr_dw_dt = np.asarray(win_dw_dt, dtype=np.float64)
    arr_w_avg = np.asarray(win_w_avg, dtype=np.float64)
    arr_te_avg = np.asarray(win_te_avg, dtype=np.float64)

    x_init = np.column_stack([arr_dw_dt, arr_w_avg, np.ones_like(arr_w_avg)])
    theta_init = _nnls_small(x_init, arr_te_avg, (True, True, True))
    tm_init = max(1e-3, float(theta_init[0]))

    # 拼装给定 Tm 下求解 (B, Tc) 的摩擦线性设计矩阵（融合全轨迹积分守恒与高权重稳态平台平衡点）
    if len(ss_w_list) >= 2:
        ss_weight = max(2.0, math.sqrt(len(arr_w_avg) / len(ss_w_list)))
        a_fric = np.vstack([
            np.column_stack([arr_w_avg, np.ones_like(arr_w_avg)]),
            ss_weight * np.column_stack([np.asarray(ss_w_list), np.ones(len(ss_w_list))]),
        ])
        ss_te_weighted = ss_weight * np.asarray(ss_te_list, dtype=np.float64)
    else:
        a_fric = np.column_stack([arr_w_avg, np.ones_like(arr_w_avg)])
        ss_te_weighted = np.empty(0, dtype=np.float64)

    w0_base = float(np.median(w_nodes[: min(4, n_nd)]))

    def _eval_tm_candidate(tm_cand: float) -> tuple[float, float, float, np.ndarray]:
        rhs_win = arr_te_avg - tm_cand * arr_dw_dt
        rhs = np.concatenate([rhs_win, ss_te_weighted]) if len(ss_te_weighted) > 0 else rhs_win
        bt = _nnls_small(a_fric, rhs, (True, True))
        b_c, tc_c = float(bt[0]), float(bt[1])
        sim_c = _simulate_mech_traj(dt_nodes, te_avg_seg, w0_base, tm_cand, b_c, tc_c)
        mse_c = float(np.mean((w_nodes - sim_c) ** 2))
        return mse_c, b_c, tc_c, sim_c

    # 3) 输出误差 (Output-Error) 双级对数网格全局寻优：自变量噪声仅在输出残差，彻底消除回归衰减偏置
    tm_lo = min(5e-4, tm_init * 0.15)
    tm_hi = max(1.50, tm_init * 10.0)
    best_tm = tm_init
    best_mse, best_b, best_tc, w_sim = _eval_tm_candidate(tm_init)

    for cand in np.geomspace(tm_lo, tm_hi, 56):
        mse_c, b_c, tc_c, sim_c = _eval_tm_candidate(float(cand))
        if mse_c < best_mse:
            best_mse, best_tm, best_b, best_tc, w_sim = mse_c, float(cand), b_c, tc_c, sim_c

    for cand in np.geomspace(max(1e-5, best_tm * 0.72), best_tm * 1.38, 40):
        mse_c, b_c, tc_c, sim_c = _eval_tm_candidate(float(cand))
        if mse_c < best_mse:
            best_mse, best_tm, best_b, best_tc, w_sim = mse_c, float(cand), b_c, tc_c, sim_c

    # 4) 局部坐标微调 (Tm, B, Tc, w0) 精细对齐初值与阻尼斜率
    best_w0 = w0_base
    step_scales = [0.08, 0.025, 0.008]
    for sc_step in step_scales:
        for _ in range(3):
            for idx_p in range(4):
                cur_vals = [best_tm, best_b, best_tc, best_w0]
                base_v = cur_vals[idx_p]
                delta = max(1e-5 if idx_p < 3 else 1e-4, abs(base_v) * sc_step)
                for sgn in (-1.0, 1.0):
                    trial = list(cur_vals)
                    trial[idx_p] = base_v + sgn * delta
                    if idx_p == 0 and trial[0] <= 1e-5:
                        continue
                    if idx_p in (1, 2, 3) and trial[idx_p] < 0.0:
                        trial[idx_p] = 0.0
                    sim_t = _simulate_mech_traj(dt_nodes, te_avg_seg, trial[3], trial[0], trial[1], trial[2])
                    mse_t = float(np.mean((w_nodes - sim_t) ** 2))
                    if mse_t < best_mse:
                        best_mse = mse_t
                        best_tm, best_b, best_tc, best_w0 = trial[0], trial[1], trial[2], trial[3]
                        w_sim = sim_t

    tm_s = best_tm
    b_pu = best_b
    tc_pu = best_tc

    if tm_s <= 1e-5:
        return _fail("辨识机械时间常数异常趋零，请检查加减速激励电流跨度")

    r2_mech = _r2_score(w_nodes, w_sim)
    mech_qual = "OK" if r2_mech >= 0.92 else ("WARN" if r2_mech >= 0.72 else "FAIL")
    if r2_mech < 0.92:
        warnings.append(f"机械加减速轨迹拟合优度偏低 (R²={r2_mech:.4f})，可能存在负载脉动或齿槽转矩干扰")

    j_si = (tm_s * scale.mech_scale_nms_rad) if scale.is_valid_si else None
    b_si = (b_pu * scale.mech_scale_nms_rad) if scale.is_valid_si else None
    tc_si = (tc_pu * scale.t_base_nm) if scale.is_valid_si else None

    if node_mode == "hall_6edge":
        src_tag = "Hall 6沿整电周期去纹波"
    elif node_mode == "hall_edge":
        src_tag = "Hall 换相沿中点对齐"
    else:
        src_tag = "整电周期连续分段积分"
    j_param = IdentifiedParam(
        key="inertia",
        stage="阶段3 · 旋转电磁与机械",
        name="系统转动惯量",
        symbol="J",
        pu_val=tm_s,
        pu_unit="s",
        si_val=j_si,
        si_unit="kg·m²",
        r2=r2_mech,
        quality=mech_qual,
        note=f"{src_tag} ({n_nd} 节点轨迹寻优)",
    )
    b_param = IdentifiedParam(
        key="viscous_b",
        stage="阶段3 · 旋转电磁与机械",
        name="粘滞摩擦系数",
        symbol="B",
        pu_val=b_pu,
        pu_unit="PU",
        si_val=b_si,
        si_unit="N·m·s/rad",
        r2=r2_mech,
        quality=mech_qual if mech_qual != "FAIL" else "WARN",
        note="与转速成正比的粘滞阻尼项",
    )
    tc_param = IdentifiedParam(
        key="coulomb_tc",
        stage="阶段3 · 旋转电磁与机械",
        name="库仑摩擦转矩",
        symbol="Tc",
        pu_val=tc_pu,
        pu_unit="PU",
        si_val=tc_si,
        si_unit="N·m",
        r2=r2_mech,
        quality=mech_qual if mech_qual != "FAIL" else "WARN",
        note="恒定转向滑动干摩擦转矩项",
    )

    ok = (flux_qual != "FAIL") and (mech_qual != "FAIL")
    summary = f"ψf = {flux_param.si_text} (R²={r2_flux:.4f}); J = {j_param.si_text} (R²={r2_mech:.4f})"
    return Stage3RotationalResult(
        ok=ok,
        summary=summary,
        flux_param=flux_param,
        inertia_param=j_param,
        viscous_param=b_param,
        coulomb_param=tc_param,
        w_pts_pu=w_pts,
        eq_pts_pu=eq_pts,
        w_fit_line_pu=w_line,
        eq_fit_line_pu=eq_line,
        t_mech_s=t_nodes,
        w_meas_traj_pu=w_nodes,
        w_sim_traj_pu=w_sim,
        warnings=tuple(warnings),
    )


# =============================================================================
# 多轮离线辨识鲁棒加权融合（剔除偶发离群轮 + 按 1/(1-R²) 加权收敛）
# =============================================================================
def _fuse_weighted_scalar(vals: Sequence[float], r2s: Sequence[float]) -> tuple[float, float, list[int], int]:
    """对多轮标量估计执行中位数离群筛查与 R² 逆残差方差加权，返回 (融合值, 融合R², 内点下标列表, 代表轮下标)。"""
    n = len(vals)
    if n == 0:
        return 0.0, 0.0, [], 0
    if n == 1:
        return float(vals[0]), float(r2s[0]), [0], 0

    arr = np.asarray(vals, dtype=np.float64)
    med = float(np.median(arr))
    inliers = [i for i in range(n) if abs(float(arr[i]) - med) <= 0.25 * max(abs(med), 1e-9)]
    if len(inliers) < 2:
        inliers = list(range(n))

    weights = [1.0 / max(0.002, 1.0 - max(0.0, min(1.0, float(r2s[i])))) for i in inliers]
    w_sum = sum(weights)
    fused_v = sum(w * float(vals[i]) for w, i in zip(weights, inliers)) / w_sum
    fused_r2 = sum(w * float(r2s[i]) for w, i in zip(weights, inliers)) / w_sum
    rep_idx = min(inliers, key=lambda i: abs(float(vals[i]) - fused_v))
    return float(fused_v), float(fused_r2), inliers, int(rep_idx)


def fuse_stage1_results(results: Sequence[Stage1RsResult], scale: BaseScale) -> Stage1RsResult:
    """融合多轮阶段 1 直流电阻与死区压降辨识结果。"""
    if not results:
        raise ValueError("results must not be empty")
    valid = [r for r in results if r.ok and r.rs_param.pu_val > 1e-6]
    if not valid:
        return max(results, key=lambda r: r.rs_param.r2)
    if len(valid) == 1:
        return valid[0]

    rs_pu, r2_fused, inliers, rep_idx = _fuse_weighted_scalar(
        [r.rs_param.pu_val for r in valid],
        [r.rs_param.r2 for r in valid],
    )
    vd_weights = [1.0 / max(0.002, 1.0 - max(0.0, min(1.0, valid[i].vdead_param.r2))) for i in inliers]
    vd_pu = sum(w * valid[i].vdead_param.pu_val for w, i in zip(vd_weights, inliers)) / sum(vd_weights)

    rep = valid[rep_idx]
    i_pts = np.concatenate([valid[i].i_pts_pu for i in inliers if len(valid[i].i_pts_pu) > 0])
    u_pts = np.concatenate([valid[i].u_pts_pu for i in inliers if len(valid[i].u_pts_pu) > 0])
    i_fit = np.linspace(0.0, float(np.max(i_pts)) * 1.08, 32) if len(i_pts) > 0 else rep.i_fit_pu
    u_fit = rs_pu * i_fit + vd_pu

    rs_si = (rs_pu * scale.z_base_ohm) if scale.is_valid_si else None
    vd_si = (vd_pu * scale.vbase_v) if scale.is_valid_si else None
    qual = "OK" if r2_fused >= 0.96 else "WARN"
    n_steps = len(rep.i_pts_pu) if len(rep.i_pts_pu) > 0 else 4
    note_rs = (
        f"{n_steps} 台阶差分回归 (Id = {np.min(i_pts)*scale.ibase_a:.2f} .. {np.max(i_pts)*scale.ibase_a:.2f} A)"
        if (scale.is_valid_si and len(i_pts) > 0)
        else rep.rs_param.note
    )
    rs_p = IdentifiedParam("rs", "阶段1 · 静止电阻", "定子单相电阻", "Rs", rs_pu, "PU", rs_si, "Ω", r2_fused, qual, note_rs)
    vd_p = IdentifiedParam("v_dead", "阶段1 · 静止电阻", "逆变器等效死区压降", "Vdead", vd_pu, "PU", vd_si, "V", r2_fused, qual, rep.vdead_param.note)
    summary = f"Rs = {rs_p.si_text}, Vdead = {vd_p.si_text}, R² = {r2_fused:.4f}"
    return Stage1RsResult(True, summary, rs_p, vd_p, i_pts, u_pts, i_fit, u_fit, rep.warnings)


def fuse_stage2_results(results: Sequence[Stage2InductanceResult], scale: BaseScale) -> Stage2InductanceResult:
    """融合多轮阶段 2 不同齿槽初相下的 D/Q 轴脉冲暂态电感辨识结果。"""
    if not results:
        raise ValueError("results must not be empty")
    valid = [r for r in results if r.ok and r.l_param.pu_val > 1e-7]
    if not valid:
        return max(results, key=lambda r: r.l_param.r2)
    if len(valid) == 1:
        return valid[0]

    l_pu, r2_fused, inliers, rep_idx = _fuse_weighted_scalar(
        [r.l_param.pu_val for r in valid],
        [r.l_param.r2 for r in valid],
    )
    rep = valid[rep_idx]
    ratio = l_pu / max(1e-12, rep.l_param.pu_val)
    tau_e_ms = rep.tau_e_ms * ratio
    l_mh = (l_pu * scale.l_base_h * 1000.0) if scale.is_valid_si else None

    min_dt_s = float(np.median(np.diff(rep.t_ms)) / 1000.0) if len(rep.t_ms) > 1 else (1.0 / max(100.0, scale.foc_freq_hz))
    rise_samples = (tau_e_ms / 1000.0) / max(1e-6, min_dt_s)
    i_peak_abs = float(np.max(np.abs(rep.i_meas_pu))) if len(rep.i_meas_pu) > 0 else 0.0
    i_peak_txt = f"{i_peak_abs * scale.ibase_a:.2f} A" if scale.is_valid_si else f"{i_peak_abs:.3f}"
    emf_tag = " (已剥离自由轴起转反电势)" if "已剥离自由轴起转反电势" in rep.l_param.note else ""
    note = f"电气时间常数 τe = {tau_e_ms:.2f} ms (约 {rise_samples:.1f} 拍), 峰值电流 {i_peak_txt}{emf_tag}"

    qual = "OK" if (r2_fused >= 0.92 and rise_samples >= 2.5 and rep.l_param.quality == "OK") else "WARN"
    p0 = rep.l_param
    l_p = IdentifiedParam(p0.key, p0.stage, p0.name, p0.symbol, l_pu, "PU", l_mh, "mH", r2_fused, qual, note)
    summary = f"{l_p.symbol} = {l_p.si_text}, τe = {tau_e_ms:.2f} ms, R² = {r2_fused:.4f}"
    _ = inliers
    return Stage2InductanceResult(True, rep.axis, summary, l_p, tau_e_ms, rep.t_ms, rep.i_meas_pu, rep.i_fit_pu, rep.u_meas_pu, rep.warnings)


def fuse_stage3_results(results: Sequence[Stage3RotationalResult], scale: BaseScale) -> Stage3RotationalResult:
    """融合多轮阶段 3 旋转反电势磁链与机械惯量/摩擦轨迹辨识结果。"""
    if not results:
        raise ValueError("results must not be empty")
    valid = [r for r in results if r.ok and r.flux_param.pu_val > 1e-5 and r.inertia_param.pu_val > 1e-5]
    if not valid:
        return max(results, key=lambda r: r.flux_param.r2 + r.inertia_param.r2)
    if len(valid) == 1:
        return valid[0]

    flux_pu, r2_flux, flx_inliers, rep_flx_idx = _fuse_weighted_scalar(
        [r.flux_param.pu_val for r in valid],
        [r.flux_param.r2 for r in valid],
    )
    tm_s, r2_mech, mech_inliers, rep_mech_idx = _fuse_weighted_scalar(
        [r.inertia_param.pu_val for r in valid],
        [r.inertia_param.r2 for r in valid],
    )
    m_weights = [1.0 / max(0.002, 1.0 - max(0.0, min(1.0, valid[i].inertia_param.r2))) for i in mech_inliers]
    mw_sum = sum(m_weights)
    b_pu = sum(w * valid[i].viscous_param.pu_val for w, i in zip(m_weights, mech_inliers)) / mw_sum
    tc_pu = sum(w * valid[i].coulomb_param.pu_val for w, i in zip(m_weights, mech_inliers)) / mw_sum

    rep_flx = valid[rep_flx_idx]
    rep_mech = valid[rep_mech_idx]

    w_pts = np.concatenate([valid[i].w_pts_pu for i in flx_inliers if len(valid[i].w_pts_pu) > 0])
    eq_pts = np.concatenate([valid[i].eq_pts_pu for i in flx_inliers if len(valid[i].eq_pts_pu) > 0])
    if len(w_pts) >= 2:
        vd_q_est = float(np.median(eq_pts - flux_pu * w_pts))
        w_line = np.linspace(0.0, float(np.max(w_pts)) * 1.08, 32)
        eq_line = flux_pu * w_line + vd_q_est
    else:
        w_line = rep_flx.w_fit_line_pu
        eq_line = rep_flx.eq_fit_line_pu

    flux_si = (flux_pu * scale.flux_base_wb) if scale.is_valid_si else None
    j_si = (tm_s * scale.mech_scale_nms_rad) if scale.is_valid_si else None
    b_si = (b_pu * scale.mech_scale_nms_rad) if scale.is_valid_si else None
    tc_si = (tc_pu * scale.t_base_nm) if scale.is_valid_si else None

    if scale.is_valid_si and flux_si is not None and len(w_pts) > 0:
        ke_v_krpm = math.sqrt(1.5) * float(scale.pole_pairs) * (2000.0 * math.pi / 60.0) * flux_si
        n_plat = len(rep_flx.w_pts_pu) if len(rep_flx.w_pts_pu) > 0 else 3
        flux_note = (
            f"{n_plat} 稳速点线性回归 ({np.min(w_pts)*scale.spd_base_rpm:.0f} .. "
            f"{np.max(w_pts)*scale.spd_base_rpm:.0f} rpm, 折合线反电势 Ke ≈ {ke_v_krpm:.2f} Vrms/krpm)"
        )
    else:
        flux_note = rep_flx.flux_param.note

    flux_qual = "OK" if r2_flux >= 0.97 else "WARN"
    mech_qual = "OK" if r2_mech >= 0.92 else "WARN"
    flx_p = IdentifiedParam("flux", "阶段3 · 旋转电磁与机械", "永磁体磁链", "ψf", flux_pu, "PU", flux_si, "Wb", r2_flux, flux_qual, flux_note)
    j_p = IdentifiedParam("inertia", "阶段3 · 旋转电磁与机械", "系统转动惯量", "J", tm_s, "s", j_si, "kg·m²", r2_mech, mech_qual, rep_mech.inertia_param.note)
    b_p = IdentifiedParam("viscous_b", "阶段3 · 旋转电磁与机械", "粘滞摩擦系数", "B", b_pu, "PU", b_si, "N·m·s/rad", r2_mech, mech_qual, rep_mech.viscous_param.note)
    tc_p = IdentifiedParam("coulomb_tc", "阶段3 · 旋转电磁与机械", "库仑摩擦转矩", "Tc", tc_pu, "PU", tc_si, "N·m", r2_mech, mech_qual, rep_mech.coulomb_param.note)
    summary = f"ψf = {flx_p.si_text} (R²={r2_flux:.4f}); J = {j_p.si_text} (R²={r2_mech:.4f})"
    return Stage3RotationalResult(
        True,
        summary,
        flx_p,
        j_p,
        b_p,
        tc_p,
        w_pts,
        eq_pts,
        w_line,
        eq_line,
        rep_mech.t_mech_s,
        rep_mech.w_meas_traj_pu,
        rep_mech.w_sim_traj_pu,
        rep_mech.warnings,
    )


# =============================================================================
# 阶段 4（纯闭环动态测试）：仅测量闭环动态响应并反解固件当前生效参数（零隐式对比）
# =============================================================================
def evaluate_closed_loop_current(
    cols: dict[str, np.ndarray],
    phases: Sequence[str],
    scale: BaseScale,
    *,
    pre_phase: str = "cl_pre_d",
    step_phase: str = "cl_step_d",
) -> ClosedLoopCurVerifyResult:
    """基于内环二进制遥测 (id_ref, id_fbk, ud_ref) 测量力矩闭环电流带宽、动态指标并反解固件 PI 零点时间常数。"""
    t_all = cols.get("t_foc_s")
    r_all = cols.get("id_ref_PU")
    y_all = cols.get("id_fbk_PU")
    u_all = cols.get("ud_ref_PU")
    empty = np.empty(0, dtype=np.float64)

    def _fail(msg: str) -> ClosedLoopCurVerifyResult:
        fi = IdentifiedParam("verify_cur", "阶段4 · 闭环动态测试", "电流内环带宽与零点", "fc_id", 0.0, "PU", None, "Hz", 0.0, "FAIL", msg)
        return ClosedLoopCurVerifyResult(False, f"电流环测试失败：{msg}", fi, 0.0, 0.0, 0.0, 0.0, 0.0, None, None, empty, empty, empty, empty, empty, (msg,))

    if t_all is None or r_all is None or y_all is None or len(t_all) < 20:
        return _fail("缺少内环二进制 (BIN_INNER) 闭环电流遥测样本")

    n = min(len(t_all), len(r_all), len(y_all), len(phases))
    ph_arr = np.asarray(phases[:n])
    pre_idx = np.where(ph_arr == pre_phase)[0]
    step_idx = np.where(ph_arr == step_phase)[0]
    if len(step_idx) < 8:
        return _fail(f"未捕获电流闭环阶跃阶段 {step_phase}")

    if len(pre_idx) >= 4:
        pre_tail = pre_idx[-min(48, len(pre_idx)) :]
        r0 = float(np.median(r_all[pre_tail]))
        y0 = float(np.median(y_all[pre_tail]))
        u0 = float(np.median(u_all[pre_tail])) if (u_all is not None and len(u_all) >= n) else 0.0
    else:
        r0 = float(r_all[step_idx[0]])
        y0 = float(y_all[step_idx[0]])
        u0 = float(u_all[step_idx[0]]) if (u_all is not None and len(u_all) >= n) else 0.0

    i_start = max(0, int(step_idx[0]) - 6)
    i_end = min(n, int(step_idx[-1]) + 1)
    t_seg = t_all[i_start:i_end] - t_all[i_start]
    r_seg = r_all[i_start:i_end].astype(np.float64)
    y_seg = y_all[i_start:i_end].astype(np.float64)
    u_seg = u_all[i_start:i_end].astype(np.float64) if (u_all is not None and len(u_all) >= n) else np.zeros_like(r_seg)

    dr_peak = float(np.max(r_seg)) - r0
    act = np.where((r_seg - r0) > max(0.003, 0.08 * dr_peak))[0]
    if len(act) == 0 or dr_peak < 0.008:
        return _fail("未检测到有效闭环电流参考阶跃")

    # 仅截取阶跃高平台保持窗口
    hi_hits = np.where((r_seg - r0) >= 0.85 * dr_peak)[0]
    k0 = max(0, int(act[0]) - 1)
    k1 = min(len(r_seg), (int(hi_hits[-1]) + 1) if len(hi_hits) > 0 else len(r_seg))
    if k1 - k0 < 10:
        return _fail("闭环阶跃有效高电平样本过短")

    t_s = t_seg[k0:k1] - t_seg[k0]
    r_pu = r_seg[k0:k1]
    y_pu = y_seg[k0:k1]
    u_pu = u_seg[k0:k1]

    tail_sl = slice(int(len(t_s) * 0.65), len(t_s))
    r_ss = float(np.median(r_pu[tail_sl]))
    y_ss = float(np.median(y_pu[tail_sl]))
    dr_ss = max(1e-5, r_ss - r0)
    dy_peak = float(np.max(y_pu)) - y0
    if len(y_pu) >= 7:
        dy_peak_sm = float(np.max(np.convolve(y_pu - y0, np.full(3, 1.0 / 3.0), mode="valid")))
    else:
        dy_peak_sm = dy_peak
    overshoot_pct = max(0.0, (dy_peak_sm - max(1e-5, y_ss - y0)) / dr_ss * 100.0)
    ss_err_pct = abs(y_ss - r_ss) / dr_ss * 100.0

    # 1. 拟合从斜坡参考 id_ref(t) 到实测 id_fbk(t) 的精确零阶保持一阶闭环时间常数 τ_cl (消除 IqRampStep 斜坡对带宽测量的影响)
    dr_arr = np.maximum(0.0, r_pu - r0)
    dy_arr = y_pu - y0
    best_mse = float("inf")
    best_tau_cl = 0.002
    best_ideal = dy_arr.copy()
    for d_tk in (0, 1):
        for tau_c in np.geomspace(1.5e-4, 0.12, 84):
            pr = _simulate_rl_zoh(t_s, dr_arr, float(dy_arr[0]), 1.0, float(tau_c), pwm_delay_ticks=d_tk)
            m = float(np.mean((dy_arr - pr) ** 2))
            if m < best_mse:
                best_mse = m
                best_tau_cl = float(tau_c)
                best_ideal = pr
    for tau_c in np.geomspace(max(1e-4, best_tau_cl * 0.80), best_tau_cl * 1.25, 40):
        for d_tk in (0, 1):
            pr = _simulate_rl_zoh(t_s, dr_arr, float(dy_arr[0]), 1.0, float(tau_c), pwm_delay_ticks=d_tk)
            m = float(np.mean((dy_arr - pr) ** 2))
            if m < best_mse:
                best_mse = m
                best_tau_cl = float(tau_c)
                best_ideal = pr

    tau_cl_ms = best_tau_cl * 1000.0
    fc_meas_hz = 1.0 / (2.0 * math.pi * best_tau_cl)
    i_ideal_pu = best_ideal + y0
    ramp_done = np.where(dr_arr >= 0.95 * dr_ss)[0]
    t_ramp_end = float(t_s[int(ramp_done[0])]) if len(ramp_done) > 0 else 0.0
    r2_first = _r2_transient_step(t_s, y_pu, i_ideal_pu, best_tau_cl, dr_ss, t_offset_s=t_ramp_end)

    # 2. 从未饱和 PI 输出律 ud_ref[k] - ud0 = Kp*de[k] + Ki*sum(e[1..k]) 无损反解固件配置的零点时间常数 τe_fw = Kp / (Ki * f_FOC)
    tau_e_fw_ms: float | None = None
    tau_e_plant_ms: float | None = None
    if float(np.ptp(u_pu)) > 0.008 and float(np.max(np.abs(u_pu))) < 0.94:
        err_arr = r_pu - y_pu
        du_pi = u_pu - u_pu[0]
        de_pi = err_arr - err_arr[0]
        # 兼容采样分频 div >= 1：每样本间隔对应的 FOC 拍数为 round(dt * foc_freq_hz)
        ticks_step = np.concatenate([[0.0], np.maximum(1.0, np.round(np.diff(t_s) * scale.foc_freq_hz))])
        ie_pi = np.cumsum(err_arr * ticks_step) - err_arr[0] * ticks_step[0]
        a_pi = np.column_stack([de_pi, ie_pi])
        sol_pi = _nnls_small(a_pi, du_pi, (True, True))
        kp_fw, ki_fw = float(sol_pi[0]), float(sol_pi[1])
        r2_pi = _r2_score(du_pi, a_pi @ sol_pi)
        if r2_pi >= 0.92 and kp_fw > 1e-4 and ki_fw > 1e-6:
            tau_e_fw_ms = (kp_fw / (ki_fw * scale.foc_freq_hz)) * 1000.0

        u_ss = float(np.median(u_pu[tail_sl]))
        dy_ss = y_ss - y0
        du_ss = u_ss - u0
        if dy_ss > 0.010 and du_ss > 0.005:
            r_cl_pu = du_ss / dy_ss
            du_plant = np.maximum(0.0, u_pu - u0)
            p_mse = float("inf")
            p_tau = r_cl_pu * 0.0015
            for d_tk in (0, 1):
                for tc in np.geomspace(1e-5, 0.05, 64):
                    pr_p = _simulate_rl_zoh(t_s, du_plant, float(dy_arr[0]), r_cl_pu, float(tc), pwm_delay_ticks=d_tk)
                    mp = float(np.mean((dy_arr - pr_p) ** 2))
                    if mp < p_mse:
                        p_mse = mp
                        p_tau = float(tc)
            if _r2_score(dy_arr, _simulate_rl_zoh(t_s, du_plant, float(dy_arr[0]), r_cl_pu, p_tau, pwm_delay_ticks=1)) >= 0.90:
                tau_e_plant_ms = (p_tau / r_cl_pu) * 1000.0

    warnings: list[str] = []
    if fc_meas_hz <= 0.0 or r2_first < 0.78 or overshoot_pct > 35.0 or ss_err_pct > 20.0:
        qual = "FAIL"
        if r2_first < 0.78:
            warnings.append(f"电流闭环阶跃响应明显偏离一阶模型 (R²={r2_first:.4f})，请核查电流环增益或相序")
        if overshoot_pct > 35.0:
            warnings.append(f"电流阶跃超调过大 ({overshoot_pct:.1f}%)")
    elif r2_first < 0.93 or overshoot_pct > 12.0 or ss_err_pct > 8.0:
        qual = "WARN"
        if overshoot_pct > 12.0:
            warnings.append(f"电流阶跃存在动态超调 ({overshoot_pct:.1f}%)")
    else:
        qual = "OK"

    parts = [f"τcl={tau_cl_ms:.2f} ms, 超调 {overshoot_pct:.1f}%, 稳态误差 {ss_err_pct:.1f}%"]
    if tau_e_fw_ms is not None:
        parts.append(f"反解固件 PI 零点 τe_fw={tau_e_fw_ms:.2f} ms")
    note = " | ".join(parts)

    row_item = IdentifiedParam(
        key="verify_cur",
        stage="阶段4 · 闭环动态测试",
        name="电流内环带宽与零点",
        symbol="fc_id",
        pu_val=fc_meas_hz / max(1.0, scale.foc_freq_hz),
        pu_unit="PU",
        si_val=fc_meas_hz,
        si_unit="Hz",
        r2=r2_first,
        quality=qual,
        note=note,
    )
    summary = f"fc_id = {row_item.si_text}, R² = {r2_first:.4f} ({note})"
    return ClosedLoopCurVerifyResult(
        ok=(qual != "FAIL"),
        summary=summary,
        row_item=row_item,
        fc_meas_hz=fc_meas_hz,
        tau_cl_ms=tau_cl_ms,
        overshoot_pct=overshoot_pct,
        ss_err_pct=ss_err_pct,
        r2_first_order=r2_first,
        tau_e_fw_ms=tau_e_fw_ms,
        tau_e_plant_ms=tau_e_plant_ms,
        t_ms=t_s * 1000.0,
        i_ref_pu=r_pu,
        i_fbk_pu=y_pu,
        i_ideal_pu=i_ideal_pu,
        u_ref_pu=u_pu,
        warnings=tuple(warnings),
    )


def evaluate_closed_loop_speed(
    cols: dict[str, np.ndarray],
    phases: Sequence[str],
    scale: BaseScale,
    *,
    low_phase: str = "cl_spd_low1",
    acc_phase: str = "cl_spd_acc",
    dec_phase: str = "cl_spd_dec",
) -> ClosedLoopSpdVerifyResult:
    """基于组 16 (BIN_ADRC) 测量速度闭环跟踪动态，并由 LESO2 守恒恒等式反解固件当前 b0_fw 与 ωo（零隐式对比）。"""
    t_all = cols.get("t_foc_s")
    w_ref_all = cols.get("spd_ref_PU")
    w_meas_all = cols.get("spd_meas_PU")
    w_obs_all = cols.get("spd_obs_PU")
    if w_obs_all is None:
        w_obs_all = cols.get("spd_filt_PU")
    dist_all = cols.get("spd_dist_obs_PU")
    iq_obs_all = cols.get("iq_sync_PU")
    if iq_obs_all is None:
        iq_obs_all = cols.get("iq_obs_PU")
    iq_fbk_all = cols.get("iq_fbk_PU")
    empty = np.empty(0, dtype=np.float64)

    def _fail(msg: str) -> ClosedLoopSpdVerifyResult:
        fi = IdentifiedParam("verify_spd", "阶段4 · 闭环动态测试", "速度外环跟踪与固件 b0", "b0_fw", 0.0, "1/s", None, "1/s", 0.0, "FAIL", msg)
        return ClosedLoopSpdVerifyResult(False, f"速度环测试失败：{msg}", fi, 0.0, 0.0, 0.0, 0.0, None, None, None, empty, empty, empty, empty, empty, (msg,))

    w_primary = w_obs_all if (w_obs_all is not None and float(np.max(np.abs(w_obs_all))) > 0.02) else w_meas_all
    if t_all is None or w_ref_all is None or w_primary is None or iq_fbk_all is None or len(t_all) < 40:
        return _fail("缺少组 16 速度闭环遥测样本")

    n = min(len(t_all), len(w_ref_all), len(w_primary), len(iq_fbk_all), len(phases))
    t_s = (t_all[:n] - t_all[0]).astype(np.float64)
    w_ref = w_ref_all[:n].astype(np.float64)
    w_obs = (w_obs_all[:n].astype(np.float64)) if (w_obs_all is not None and len(w_obs_all) >= n) else w_primary[:n].astype(np.float64)
    w_meas = (w_meas_all[:n].astype(np.float64)) if (w_meas_all is not None and len(w_meas_all) >= n) else w_obs
    dist_obs = (dist_all[:n].astype(np.float64)) if (dist_all is not None and len(dist_all) >= n) else np.zeros(n, dtype=np.float64)
    iq_obs = (iq_obs_all[:n].astype(np.float64)) if (iq_obs_all is not None and len(iq_obs_all) >= n) else iq_fbk_all[:n].astype(np.float64)
    iq_fbk = iq_fbk_all[:n].astype(np.float64)
    ph_arr = np.asarray(phases[:n])

    low_idx = np.where(ph_arr == low_phase)[0]
    acc_idx = np.where(ph_arr == acc_phase)[0]
    dec_idx = np.where(ph_arr == dec_phase)[0]
    if len(acc_idx) < 20:
        return _fail(f"未捕获速度闭环加速阶段 {acc_phase}")

    i0_win = int(low_idx[int(len(low_idx) * 0.45)]) if len(low_idx) >= 10 else int(acc_idx[0])
    i1_win = (int(dec_idx[-1]) + 1) if len(dec_idx) > 0 else (int(acc_idx[-1]) + 1)

    t_win = t_s[i0_win:i1_win] - t_s[i0_win]
    w_ref_win = w_ref[i0_win:i1_win]
    w_obs_win = w_obs[i0_win:i1_win]
    w_meas_win = w_meas[i0_win:i1_win]
    dist_win = dist_obs[i0_win:i1_win]
    iq_win = iq_fbk[i0_win:i1_win]

    # 1. 整电周期零相位陷波去霍尔扇区纹波 + 速度闭环一阶动态拟合
    low_tail = low_idx[int(len(low_idx) * 0.55) :] if len(low_idx) >= 10 else acc_idx[:6]
    acc_tail = acc_idx[int(len(acc_idx) * 0.55) :]
    w2_ref = float(np.median(w_ref[acc_tail]))
    dt_med = float(np.median(np.diff(t_s))) if len(t_s) > 1 else (1.0 / max(100.0, scale.foc_freq_hz))
    n2_rpm_est = max(60.0, abs(w2_ref) * max(60.0, scale.spd_base_rpm))
    te_elec_s = 60.0 / (max(1, scale.pole_pairs) * n2_rpm_est)
    win_samples = int(round(min(0.050, max(0.002, te_elec_s)) / max(1e-6, dt_med)))
    if win_samples >= 3 and len(w_obs) > win_samples * 2:
        if win_samples % 2 == 0:
            win_samples += 1
        pad_half = win_samples // 2
        w_padded = np.pad(w_obs, (pad_half, pad_half), mode="edge")
        kernel = np.full(win_samples, 1.0 / float(win_samples), dtype=np.float64)
        w_obs_clean = np.convolve(w_padded, kernel, mode="valid")
    else:
        w_obs_clean = w_obs

    w_obs_clean_win = w_obs_clean[i0_win:i1_win]
    w1_ss = float(np.mean(w_obs_clean[low_tail]))
    w2_ss = float(np.mean(w_obs_clean[acc_tail]))
    dw_step = max(0.04, abs(w2_ref - w1_ss))
    w_peak_clean = float(np.max(w_obs_clean[acc_idx]))
    w_ss_anchor = max(w2_ref, w2_ss)
    overshoot_pct = max(0.0, (w_peak_clean - w_ss_anchor) / dw_step * 100.0)
    ss_err_rpm = abs(w2_ss - w2_ref) * scale.spd_base_rpm
    ss_ripple_rpm = float(np.std(w_obs_clean[acc_tail])) * scale.spd_base_rpm

    best_spd_mse = float("inf")
    best_w_ideal = w_ref_win
    for tau_s_cand in np.geomspace(1e-3, 0.35, 64):
        pr_w = _simulate_rl_zoh(t_win, w_ref_win, float(w_obs_clean_win[0]), 1.0, float(tau_s_cand), pwm_delay_ticks=0)
        ms_w = float(np.mean((w_obs_clean_win - pr_w) ** 2))
        if ms_w < best_spd_mse:
            best_spd_mse = ms_w
            best_w_ideal = pr_w
    r2_track = _r2_score(w_obs_clean_win, best_w_ideal)

    # 2. 真实电机闭环机电增益 b0_real：采用加减速活跃窗口对称差分精确抵消稳态摩擦偏置
    b0_real_per_s: float | None = None
    if len(low_tail) >= 6 and len(acc_tail) >= 6 and (w2_ss - w1_ss) > 0.05:
        dw_band_lo = w1_ss + 0.12 * (w2_ss - w1_ss)
        dw_band_hi = w1_ss + 0.88 * (w2_ss - w1_ss)
        acc_active = acc_idx[(w_obs_clean[acc_idx] >= dw_band_lo) & (w_obs_clean[acc_idx] <= dw_band_hi)]
        dec_active = (
            dec_idx[(w_obs_clean[dec_idx] >= dw_band_lo) & (w_obs_clean[dec_idx] <= dw_band_hi)]
            if len(dec_idx) >= 10
            else np.empty(0, dtype=np.int64)
        )
        if len(acc_active) >= 8 and len(dec_active) >= 8:
            ka0, ka1 = int(acc_active[0]), int(acc_active[-1])
            kd0, kd1 = int(dec_active[0]), int(dec_active[-1])
            dt_acc = float(t_s[ka1] - t_s[ka0])
            dt_dec = float(t_s[kd1] - t_s[kd0])
            if dt_acc > 0.015 and dt_dec > 0.015:
                wdot_acc = float(w_obs_clean[ka1] - w_obs_clean[ka0]) / dt_acc
                wdot_dec = float(w_obs_clean[kd1] - w_obs_clean[kd0]) / dt_dec
                iq_acc_mean = float(np.trapezoid(iq_fbk[ka0 : ka1 + 1], t_s[ka0 : ka1 + 1]) / dt_acc)
                iq_dec_mean = float(np.trapezoid(iq_fbk[kd0 : kd1 + 1], t_s[kd0 : kd1 + 1]) / dt_dec)
                if (iq_acc_mean - iq_dec_mean) > 0.004 and (wdot_acc - wdot_dec) > 0.05:
                    b0_cand = (wdot_acc - wdot_dec) / (iq_acc_mean - iq_dec_mean)
                    if 2.0 <= b0_cand <= 5000.0:
                        b0_real_per_s = b0_cand

        if b0_real_per_s is None:
            iq1_ss = float(np.mean(iq_fbk[low_tail]))
            iq2_ss = float(np.mean(iq_fbk[acc_tail]))
            k_a = int((low_tail[0] + low_tail[-1]) // 2)
            k_b = int((acc_tail[0] + acc_tail[-1]) // 2)
            if k_b > k_a + 10:
                t_ab = t_s[k_a : k_b + 1]
                w_ab = w_obs_clean[k_a : k_b + 1]
                iq_ab = iq_fbk[k_a : k_b + 1]
                alpha_w = np.clip((w_ab - w1_ss) / max(1e-4, w2_ss - w1_ss), 0.0, 1.0)
                iq_fric = iq1_ss + (iq2_ss - iq1_ss) * alpha_w
                q_net = float(np.sum(0.5 * ((iq_ab[:-1] - iq_fric[:-1]) + (iq_ab[1:] - iq_fric[1:])) * np.diff(t_ab)))
                if q_net > 1e-4:
                    b0_cand = float(w_obs_clean[k_b] - w_obs_clean[k_a]) / q_net
                    if 2.0 <= b0_cand <= 5000.0:
                        b0_real_per_s = b0_cand

    # 3. 利用 FOC_LESO2 精确积分守恒恒等式 Δz1(t) = b0_fw * ∫(iq_obs + z2)dt + (2*b0_fw/wo)*Δz2(t) 反解固件配置的 b0_fw
    b0_fw_per_s: float | None = None
    wo_fw_rads: float | None = None
    if dist_all is not None and float(np.ptp(dist_win)) > 1e-4:
        u_obs_win = iq_obs[i0_win:i1_win]
        s_sum = u_obs_win + dist_win
        dt_w = np.diff(t_win)
        phi_u = np.concatenate([[0.0], np.cumsum(0.5 * (s_sum[:-1] + s_sum[1:]) * dt_w)])
        dz1 = w_obs_win - w_obs_win[0]
        dz2 = dist_win - dist_win[0]
        a_leso = np.column_stack([phi_u, dz2])
        sol_leso = _nnls_small(a_leso, dz1, (True, True))
        b0_c, k12_c = float(sol_leso[0]), float(sol_leso[1])
        r2_leso = _r2_score(dz1, a_leso @ sol_leso)
        if r2_leso >= 0.96 and 2.0 <= b0_c <= 5000.0:
            b0_fw_per_s = b0_c
            if k12_c > 1e-5:
                wo_fw_rads = (2.0 * b0_c) / k12_c

    warnings: list[str] = []
    if r2_track < 0.70 or overshoot_pct > 40.0:
        qual = "FAIL"
        if r2_track < 0.70:
            warnings.append(f"速度闭环轨迹跟踪度过低 (R²={r2_track:.4f})")
        if overshoot_pct > 40.0:
            warnings.append(f"速度阶跃超调过大 ({overshoot_pct:.1f}%)")
    elif r2_track < 0.90 or overshoot_pct > 15.0:
        qual = "WARN"
        if overshoot_pct > 15.0:
            warnings.append(f"速度阶跃超调偏大 ({overshoot_pct:.1f}%)")
    else:
        qual = "OK"

    if b0_fw_per_s is not None:
        disp_val: float | None = b0_fw_per_s
        disp_unit = "1/s"
        sym = "b0_fw"
        p_list: list[str] = []
        if wo_fw_rads is not None and 10.0 <= wo_fw_rads <= 5000.0:
            p_list.append(f"反解固件 ωo≈{wo_fw_rads:.0f} rad/s")
        if b0_real_per_s is not None:
            p_list.append(f"闭环加减速实测 b0≈{b0_real_per_s:.1f} 1/s")
        p_list.append(f"超调 {overshoot_pct:.1f}%, 稳态误差 {ss_err_rpm:.1f} rpm")
        note = " | ".join(p_list)
    else:
        disp_val = ss_err_rpm
        disp_unit = "rpm"
        sym = "Δn_ss"
        p_list = [f"速度阶跃超调 {overshoot_pct:.1f}%, 稳态误差 {ss_err_rpm:.1f} rpm (纹波 ±{ss_ripple_rpm:.1f} rpm)"]
        if b0_real_per_s is not None:
            p_list.append(f"闭环加减速实测 b0≈{b0_real_per_s:.1f} 1/s")
        note = " | ".join(p_list)

    row_item = IdentifiedParam(
        key="verify_spd",
        stage="阶段4 · 闭环动态测试",
        name="速度外环跟踪与固件 b0",
        symbol=sym,
        pu_val=(disp_val or 0.0),
        pu_unit=disp_unit,
        si_val=disp_val,
        si_unit=disp_unit,
        r2=r2_track,
        quality=qual,
        note=note,
    )
    summary = f"{sym} = {row_item.si_text}, 跟踪 R² = {r2_track:.4f} ({note})"

    step_dec = max(1, len(t_win) // 800)
    return ClosedLoopSpdVerifyResult(
        ok=(qual != "FAIL"),
        summary=summary,
        row_item=row_item,
        overshoot_pct=overshoot_pct,
        ss_err_rpm=ss_err_rpm,
        ss_ripple_rpm=ss_ripple_rpm,
        r2_track=r2_track,
        b0_fw_per_s=b0_fw_per_s,
        wo_fw_rads=wo_fw_rads,
        b0_real_per_s=b0_real_per_s,
        t_s=t_win[::step_dec],
        w_ref_pu=w_ref_win[::step_dec],
        w_fbk_pu=w_meas_win[::step_dec],
        w_obs_pu=w_obs_win[::step_dec],
        dist_obs_pu=dist_win[::step_dec],
        iq_fbk_pu=iq_win[::step_dec],
        warnings=tuple(warnings),
    )


# =============================================================================
# 阶段 5（显式触发对比分析）：固件当前生效参数 vs 电机开环辨识参数
# =============================================================================
def build_explicit_param_comparison(
    scale: BaseScale,
    *,
    stage1: Stage1RsResult | None,
    stage2_d: Stage2InductanceResult | None,
    stage2_q: Stage2InductanceResult | None = None,
    stage3: Stage3RotationalResult | None = None,
    verify_cur: ClosedLoopCurVerifyResult | None = None,
    verify_spd: ClosedLoopSpdVerifyResult | None = None,
) -> ParamCompareReport:
    """将已完成的电机开环辨识参数 (①~③) 与固件闭环动态测试结果 (④) 做显式定量对比与调参方向诊断。"""
    items: list[ParamCompareItem] = []
    warnings: list[str] = []
    _ = stage2_q

    # 1. D 轴电流内环零极点时间常数对比: τe_fw vs Ld / Rs
    if verify_cur is not None and stage1 is not None and stage2_d is not None:
        rs_pu = stage1.rs_param.pu_val
        ld_pu = stage2_d.l_param.pu_val
        tau_ident_ms: float | None = None
        if rs_pu > 1e-6 and ld_pu > 1e-6 and scale.w_elec_base_rads > 0.0:
            tau_ident_ms = (ld_pu / (scale.w_elec_base_rads * rs_pu)) * 1000.0

        ident_txt = (
            f"τe = {tau_ident_ms:.2f} ms (Ld={stage2_d.l_param.si_text} / Rs={stage1.rs_param.si_text})"
            if tau_ident_ms is not None
            else "—"
        )
        fw_tau = verify_cur.tau_e_fw_ms
        fw_txt = f"τe_fw = {fw_tau:.2f} ms (Kp / Ki·f_FOC)" if fw_tau is not None else "未反解 (电压饱和或非标准 PI)"

        mis_pct: float | None = None
        mis_txt = "—"
        if fw_tau is not None and tau_ident_ms is not None and tau_ident_ms > 0.02:
            mis_pct = ((fw_tau - tau_ident_ms) / tau_ident_ms) * 100.0
            mis_txt = f"{mis_pct:+.1f}%"

        dyn_txt = (
            f"fc_id={verify_cur.fc_meas_hz:.1f} Hz (τcl={verify_cur.tau_cl_ms:.2f} ms), "
            f"超调 {verify_cur.overshoot_pct:.1f}%, R²={verify_cur.r2_first_order:.4f}"
        )

        if (not verify_cur.ok) or (mis_pct is not None and abs(mis_pct) > 45.0):
            q_cur = "FAIL"
            dir_s = "偏大（固件 Ld 偏大或 Rs 偏小）" if (mis_pct or 0.0) > 0 else "偏小（固件 Ld 偏小或 Rs 偏大）"
            concl_cur = f"零极点失配过大 ({mis_txt}，固件 Ld/Rs {dir_s})，建议按辨识 Rs、Ld 更新固件参数"
            warnings.append(f"电流内环零点 τe_fw 与辨识 Ld/Rs 失配过大 ({mis_txt})")
        elif verify_cur.row_item.quality == "WARN" or (mis_pct is not None and abs(mis_pct) > 12.0):
            q_cur = "WARN"
            if mis_pct is not None and abs(mis_pct) > 12.0:
                dir_s = "偏大（固件 Ld 偏大或 Rs 偏小）" if mis_pct > 0 else "偏小（固件 Ld 偏小或 Rs 偏大）"
                concl_cur = f"固件 PI 零点存在偏差 ({mis_txt}，固件 Ld/Rs {dir_s})，可按辨识 Rs、Ld 更新优化"
                warnings.append(f"电流内环零点 τe_fw ({fw_tau:.2f} ms) 与辨识 Ld/Rs ({tau_ident_ms:.2f} ms) 偏差 {mis_txt}")
            else:
                concl_cur = f"时间常数匹配 ({mis_txt})，但阶跃动态超调/拟合度存在轻微告警"
        else:
            q_cur = "OK"
            if mis_pct is not None:
                concl_cur = f"零极点对消匹配良好（偏差 {mis_txt} 在 ±12% 内），电流内环无需调整"
            else:
                concl_cur = "电流内环一阶阶跃跟踪良好"

        items.append(
            ParamCompareItem(
                key="cmp_cur_tau",
                dimension="电流内环零极点时间常数 τe (Ld / Rs)",
                fw_text=fw_txt,
                ident_text=ident_txt,
                mismatch_pct=mis_pct,
                mismatch_text=mis_txt,
                dynamic_text=dyn_txt,
                quality=q_cur,
                conclusion=concl_cur,
            )
        )

    # 2. 速度外环 / LESO2 机电惯量增益对比: b0_fw vs ψf / J
    if verify_spd is not None and stage3 is not None:
        flx_pu = stage3.flux_param.pu_val
        tm_s = stage3.inertia_param.pu_val
        b0_ident: float | None = (flx_pu / tm_s) if (flx_pu > 1e-4 and tm_s > 1e-5) else None
        ident_b0_txt = (
            f"b0_ident = {b0_ident:.2f} 1/s (ψf={stage3.flux_param.si_text}, J={stage3.inertia_param.si_text})"
            if b0_ident is not None
            else "—"
        )

        b0_fw = verify_spd.b0_fw_per_s
        wo_fw = verify_spd.wo_fw_rads
        if b0_fw is not None:
            wo_part = f", ωo≈{wo_fw:.0f} rad/s" if (wo_fw is not None and 10.0 <= wo_fw <= 5000.0) else ""
            fw_b0_txt = f"b0_fw = {b0_fw:.2f} 1/s (LESO2{wo_part})"
        else:
            fw_b0_txt = "纯 PI 速度环 (无 LESO2 b0 状态)"

        mis_b0: float | None = None
        mis_b0_txt = "—"
        if b0_fw is not None and b0_ident is not None and b0_ident > 1e-3:
            mis_b0 = ((b0_fw - b0_ident) / b0_ident) * 100.0
            mis_b0_txt = f"{mis_b0:+.1f}%"

        dyn_parts: list[str] = []
        if verify_spd.b0_real_per_s is not None:
            dyn_parts.append(f"闭环加减速实测 b0≈{verify_spd.b0_real_per_s:.1f} 1/s")
        dyn_parts.append(
            f"超调 {verify_spd.overshoot_pct:.1f}%, 稳态误差 {verify_spd.ss_err_rpm:.1f} rpm, R²={verify_spd.r2_track:.4f}"
        )
        dyn_b0_txt = " | ".join(dyn_parts)

        if (not verify_spd.ok) or (b0_fw is not None and mis_b0 is not None and abs(mis_b0) > 45.0):
            q_spd = "FAIL"
            dir_b = "固件 J 偏小或 ψf 偏大" if (mis_b0 or 0.0) > 0 else "固件 J 偏大或 ψf 偏小"
            concl_spd = f"机电增益 b0 严重失配 ({mis_b0_txt}，{dir_b})，建议按辨识 ψf、J 更新固件参数"
            warnings.append(f"速度环机电增益 b0_fw 与辨识 ψf/J 严重失配 ({mis_b0_txt})")
        elif verify_spd.row_item.quality == "WARN" or (b0_fw is not None and mis_b0 is not None and abs(mis_b0) > 12.0):
            q_spd = "WARN"
            if b0_fw is not None and mis_b0 is not None and abs(mis_b0) > 12.0:
                dir_b = "固件 J 偏小或 ψf 偏大" if mis_b0 > 0 else "固件 J 偏大或 ψf 偏小"
                concl_spd = f"固件机电增益存在偏差 ({mis_b0_txt}，{dir_b})，可按辨识 ψf、J 更新优化"
                warnings.append(f"固件 LESO2 b0_fw ({b0_fw:.1f} 1/s) 与辨识 b0 ({b0_ident:.1f} 1/s) 偏差 {mis_b0_txt}")
            else:
                concl_spd = f"增益匹配 ({mis_b0_txt})，但速度阶跃动态存在轻微超调或跟踪告警"
        else:
            q_spd = "OK"
            if b0_fw is not None and mis_b0 is not None:
                concl_spd = f"机电增益 b0 与实测磁链/惯量匹配良好（偏差 {mis_b0_txt} 在 ±12% 内）"
            else:
                concl_spd = "速度外环加减速闭环跟踪平稳"

        items.append(
            ParamCompareItem(
                key="cmp_spd_b0",
                dimension="速度外环 / LESO2 机电增益 b0 (∝ ψf / J)",
                fw_text=fw_b0_txt,
                ident_text=ident_b0_txt,
                mismatch_pct=mis_b0,
                mismatch_text=mis_b0_txt,
                dynamic_text=dyn_b0_txt,
                quality=q_spd,
                conclusion=concl_spd,
            )
        )

    if not items:
        return ParamCompareReport(
            ok=False,
            overall_quality="FAIL",
            headline="无法生成对比报告：缺少已完成的电机参数辨识或闭环动态测试结果",
            items=(),
            warnings=("请先完成电机参数辨识与闭环动态测试后再执行对比分析",),
        )

    quals = {it.quality for it in items}
    if "FAIL" in quals:
        overall = "FAIL"
        head = "对比分析完成：当前固件参数与电机实测物理特性存在明显失配，建议按辨识结果更新"
    elif "WARN" in quals:
        overall = "WARN"
        head = "对比分析完成：当前固件参数基本可用，部分环路存在可优化偏差"
    else:
        overall = "OK"
        head = "对比分析完成：当前固件电流环与速度环参数均与电机实测本体高度匹配"

    return ParamCompareReport(
        ok=(overall != "FAIL"),
        overall_quality=overall,
        headline=head,
        items=tuple(items),
        warnings=tuple(warnings),
    )


# =============================================================================
# 离线合成物理真值回归自检（接入 `pmsm_cli.py self-test`）
# =============================================================================
def run_offline_self_test() -> tuple[bool, str]:
    """采用已知精确 SI 物理参数的非理想 PMSM 模型（含死区、斜坡、Q14 量化、Hall 离散捕获与白噪声）闭环验证辨识精度。"""
    rng = np.random.default_rng(20261220)
    scale = BaseScale(
        vbase_v=48.0 / math.sqrt(3.0),
        ibase_a=20.0,
        spd_base_rpm=1000.0,
        pole_pairs=7,
        foc_freq_hz=20000.0,
        pwm_arr_ticks=4250,
        pwm_deadtime_ns=500,
        source="firmware",
    )

    # 设定被测电机真实物理参数 (Profile A 量级 + 凸极比)
    rs_true_ohm = 1.089
    ld_true_h = 0.00159
    lq_true_h = 0.00210
    flux_true_wb = 0.02363
    j_true_kgm2 = 0.00060
    b_true_nms = 0.00014
    tc_true_nm = 0.018
    vdead_true_v = 0.62

    rs_true_pu = rs_true_ohm / scale.z_base_ohm
    ld_true_pu = ld_true_h / scale.l_base_h
    lq_true_pu = lq_true_h / scale.l_base_h
    flux_true_pu = flux_true_wb / scale.flux_base_wb
    tm_true_s = j_true_kgm2 / scale.mech_scale_nms_rad
    b_true_pu = b_true_nms / scale.mech_scale_nms_rad
    tc_true_pu = tc_true_nm / scale.t_base_nm
    vd_true_pu = vdead_true_v / scale.vbase_v

    q14 = 16384.0
    dt = 1.0 / scale.foc_freq_hz

    def _quant_q14(arr: np.ndarray) -> np.ndarray:
        return np.round(np.clip(arr, -2.0, 1.999938) * q14) / q14

    # 1. 合成阶段 1 四台阶直流测试数据
    ud_list: list[np.ndarray] = []
    id_list: list[np.ndarray] = []
    ph1: list[str] = []
    i_cur = 0.0
    u_cur = 0.0
    tau_d_s = ld_true_h / scale.z_base_ohm
    for k_step, i_cmd_est in enumerate((0.08, 0.16, 0.24, 0.32)):
        u_target = vd_true_pu + rs_true_pu * i_cmd_est
        n_pts = 1600  # 80 ms/step
        u_arr = np.empty(n_pts)
        i_arr = np.empty(n_pts)
        for m in range(n_pts):
            u_cur = min(u_target, u_cur + 0.007 * 1.0)
            u_eff = max(0.0, u_cur - vd_true_pu)
            i_cur += ((u_eff - rs_true_pu * i_cur) / tau_d_s) * dt
            u_arr[m] = u_cur
            i_arr[m] = i_cur + rng.normal(0.0, 0.0004)
        ud_list.append(_quant_q14(u_arr))
        id_list.append(_quant_q14(i_arr))
        ph1.extend([f"dc_step_{k_step}"] * n_pts)

    cols1 = {
        "ud_ref_PU": np.concatenate(ud_list),
        "id_fbk_PU": np.concatenate(id_list),
    }
    res1 = fit_rs_dc_steps(cols1, ph1, scale)
    assert res1.ok, f"Stage1 self-test failed: {res1.summary}"
    assert abs(res1.rs_param.si_val - rs_true_ohm) / rs_true_ohm < 0.02, f"Rs err: {res1.rs_param.si_val} vs {rs_true_ohm}"

    # 2. 合成阶段 2 D/Q 轴斜坡受限电压脉冲暂态数据（Q 轴注入真实自由空载转子起转反电势下凹耦合）
    for ax, l_true_h_ax, l_true_pu_ax in (("d", ld_true_h, ld_true_pu), ("q", lq_true_h, lq_true_pu)):
        u_cmd = recommend_pulse_voltage_pu(res1.rs_param.pu_val, res1.vdead_param.pu_val, target_i_pu=0.20)
        n_pre = 100
        n_pls = 400  # 20 ms（复现实机通信往返期间自由转子大幅起转下凹）
        n_tot = n_pre + n_pls
        u_seq = np.zeros(n_tot)
        i_seq = np.zeros(n_tot)
        ph2 = [f"pre_{ax}"] * n_pre + [f"pulse_{ax}"] * n_pls
        u_now = 0.0
        u_applied = 0.0
        i_now = 0.0
        w_free_pu = 0.0
        th_free_e = 0.0
        vd_ax_true = (vd_true_pu * (math.sqrt(3.0) * 0.5)) if ax == "q" else vd_true_pu
        tau_ax = l_true_h_ax / scale.z_base_ohm
        alpha_true = math.exp(-dt * rs_true_pu / tau_ax)
        for m in range(n_pre, n_tot):
            i_seq[m] = i_now
            u_now = min(u_cmd, u_now + 0.0071)
            u_seq[m] = u_now
            u_eff = max(0.0, u_applied - vd_ax_true)
            emf_q = (flux_true_pu * w_free_pu * math.cos(th_free_e)) if ax == "q" else 0.0
            i_now = alpha_true * i_now + (1.0 - alpha_true) * ((u_eff - emf_q) / rs_true_pu)
            if ax == "q":
                te_q = flux_true_pu * i_now * math.cos(th_free_e)
                t_net = (te_q - tc_true_pu) if (te_q > tc_true_pu or w_free_pu > 0.0) else 0.0
                w_free_pu = max(0.0, w_free_pu + (t_net / tm_true_s) * dt)
                th_free_e += (w_free_pu * scale.w_elec_base_rads) * dt
            u_applied = u_now
        d_mech_deg = math.degrees(th_free_e / scale.pole_pairs) if ax == "q" else 0.0
        i_noisy = _quant_q14(i_seq + rng.normal(0.0, 0.00035, size=n_tot))
        u_q14 = _quant_q14(u_seq)
        cols2 = {
            "t_foc_s": np.arange(n_tot, dtype=np.float64) * dt,
            f"u{ax}_ref_PU": u_q14,
            f"i{ax}_fbk_PU": i_noisy,
        }
        res2 = fit_inductance_pulse(
            cols2,
            ph2,
            scale,
            rs_pu=res1.rs_param.pu_val,
            v_dead_pu=res1.vdead_param.pu_val,
            axis=ax,
            pre_phase=f"pre_{ax}",
            pulse_phase=f"pulse_{ax}",
            delta_mech_deg=d_mech_deg,
        )
        assert res2.ok and res2.l_param.quality == "OK", f"Stage2 ({ax}) failed: {res2.summary} [{res2.l_param.quality}]"
        assert res2.l_param.r2 >= 0.99, f"L{ax} R²={res2.l_param.r2:.4f} < 0.99"
        rel_l = abs((res2.l_param.si_val or 0.0) - l_true_h_ax * 1e3) / (l_true_h_ax * 1e3)
        assert rel_l < 0.04, f"L{ax} err={rel_l:.3%}: got {res2.l_param.si_val} mH vs {l_true_h_ax*1e3} mH"
        if ax == "d":
            res2d = res2
            ld_est_pu = res2.l_param.pu_val
        else:
            res2q = res2
            lq_est_pu = res2.l_param.pu_val

    # 3. 合成阶段 3 MODE_VOLTAGE 三台阶升压 + 受控降压旋转数据（含真实非对称六扇区 Hall 几何误差 ±10%）
    div3 = 2  # 10 kHz 采数
    dt3 = dt * div3
    schedule = [
        ("vq_step_1", 0.19, 0.75),
        ("vq_step_2", 0.31, 0.80),
        ("vq_step_3", 0.43, 0.80),
        ("vq_decel", 0.19, 0.80),
    ]
    n3 = sum(int(round(dur / dt3)) for _, _, dur in schedule)
    t3 = np.arange(n3, dtype=np.float64) * dt3
    uq3 = np.empty(n3)
    iq3 = np.empty(n3)
    id3 = np.zeros(n3)
    spd_hall = np.zeros(n3)
    new_edge3 = np.zeros(n3, dtype=np.uint8)
    hall_raw3 = np.zeros(n3, dtype=np.uint8)
    state3 = np.full(n3, 5, dtype=np.uint8)
    ph3: list[str] = []

    w_now = 0.0
    iq_now = 0.0
    uq_now = 0.0
    elec_rad = 0.0
    nom_span = math.pi / 3.0
    # 注入总和严格为 2π、单扇区偏离高达 ±10% 的非对称霍尔扇区宽度，复现实机 ±45 rpm 单扇区测速锯齿
    asym_spans = tuple(nom_span * r for r in (0.90, 1.09, 0.94, 1.08, 0.92, 1.07))
    hall_codes = (4, 6, 2, 3, 1, 5)
    sec_idx = 0
    last_edge_t = 0.0
    hall_w_hold = 0.0
    tau_q = lq_true_h / scale.z_base_ohm

    cursor = 0
    for pname, uq_cmd, dur in schedule:
        cnt = int(round(dur / dt3))
        for _ in range(cnt):
            if uq_now < uq_cmd:
                uq_now = min(uq_cmd, uq_now + 0.0071 * div3)
            else:
                uq_now = max(uq_cmd, uq_now - 0.0071 * div3)
            vd_signed = vd_true_pu * (1.0 if iq_now >= 0.0 else -1.0)
            diq = ((uq_now - vd_signed - flux_true_pu * w_now - rs_true_pu * iq_now) / tau_q) * dt3
            iq_now += diq
            te_now = flux_true_pu * iq_now
            tf_now = b_true_pu * w_now + (tc_true_pu if w_now > 1e-4 else 0.0)
            w_now = max(0.0, w_now + ((te_now - tf_now) / tm_true_s) * dt3)

            d_theta_e = (w_now * scale.w_elec_base_rads) * dt3
            elec_rad += d_theta_e
            edge_flag = 0
            cur_span = asym_spans[sec_idx]
            if elec_rad >= cur_span:
                elec_rad -= cur_span
                t_cur = cursor * dt3
                if last_edge_t > 0.0 and (t_cur - last_edge_t) > 1e-5:
                    # 固件按名义 60° (nom_span) 除以真实非等宽扇区耗时 -> 产生大幅单扇区测速锯齿纹波
                    omega_e_meas = nom_span / (t_cur - last_edge_t)
                    hall_w_hold = omega_e_meas / scale.w_elec_base_rads
                    edge_flag = 1
                last_edge_t = t_cur
                sec_idx = (sec_idx + 1) % 6

            uq3[cursor] = uq_now
            iq3[cursor] = iq_now + rng.normal(0.0, 0.0005)
            spd_hall[cursor] = hall_w_hold
            new_edge3[cursor] = edge_flag
            hall_raw3[cursor] = hall_codes[sec_idx]
            ph3.append(pname)
            cursor += 1

    cols3 = {
        "t_foc_s": t3,
        "uq_ref_PU": _quant_q14(uq3),
        "iq_fbk_PU": _quant_q14(iq3),
        "id_fbk_PU": _quant_q14(id3),
        "spd_meas_PU": _quant_q14(spd_hall),
        "new_edge": new_edge3,
        "hall_raw": hall_raw3,
        "main_state": state3,
    }
    res3 = fit_flux_and_mechanics(
        cols3,
        ph3,
        scale,
        rs_pu=res1.rs_param.pu_val,
        ld_pu=ld_est_pu,
        lq_pu=lq_est_pu,
    )
    assert res3.ok, f"Stage3 self-test failed: {res3.summary}"
    rel_flux = abs((res3.flux_param.si_val or 0.0) - flux_true_wb) / flux_true_wb
    rel_j = abs((res3.inertia_param.si_val or 0.0) - j_true_kgm2) / j_true_kgm2
    assert rel_flux < 0.025, f"Flux err={rel_flux:.3%}: {res3.flux_param.si_val} vs {flux_true_wb}"
    assert rel_j < 0.05, f"Inertia err={rel_j:.3%}: {res3.inertia_param.si_val} vs {j_true_kgm2}"

    # 4. 合成闭环核验 ① (TORQUE D 轴 PI 闭环阶跃) 与 ② (VELOCITY LESO2 + LSEF 闭环阶跃) 自检
    fc_design_hz = 100.0
    kp_cur = (ld_true_h * 2.0 * math.pi * fc_design_hz) / scale.z_base_ohm
    ki_cur = (rs_true_ohm * 2.0 * math.pi * fc_design_hz) / (scale.foc_freq_hz * scale.z_base_ohm)
    n_cpre, n_cstp = 120, 600
    n_ctot = n_cpre + n_cstp
    id_ref_cl = np.zeros(n_ctot)
    id_fbk_cl = np.zeros(n_ctot)
    ud_ref_cl = np.zeros(n_ctot)
    ph_cl1 = ["cl_pre_d"] * n_cpre + ["cl_step_d"] * n_cstp
    r_cur = 0.025
    y_cur = 0.025
    integ_cur = vd_true_pu + rs_true_pu * y_cur
    alpha_d_cl = math.exp(-dt * rs_true_pu / (ld_true_h / scale.z_base_ohm))
    for k in range(n_ctot):
        r_tgt = 0.025 if k < n_cpre else 0.080
        r_cur = min(r_tgt, r_cur + 0.006)
        id_ref_cl[k] = r_cur
        id_fbk_cl[k] = y_cur + rng.normal(0.0, 0.00025)
        e_k = r_cur - id_fbk_cl[k]
        integ_cur += ki_cur * e_k
        u_cmd_k = max(-0.95, min(0.95, kp_cur * e_k + integ_cur))
        ud_ref_cl[k] = u_cmd_k
        u_eff_k = max(0.0, u_cmd_k - vd_true_pu)
        y_cur = alpha_d_cl * y_cur + (1.0 - alpha_d_cl) * (u_eff_k / rs_true_pu)

    vcl_cur = evaluate_closed_loop_current(
        {
            "t_foc_s": np.arange(n_ctot, dtype=np.float64) * dt,
            "id_ref_PU": _quant_q14(id_ref_cl),
            "id_fbk_PU": _quant_q14(id_fbk_cl),
            "ud_ref_PU": _quant_q14(ud_ref_cl),
        },
        ph_cl1,
        scale,
    )
    assert vcl_cur.ok and vcl_cur.row_item.quality == "OK", f"Closed-loop cur verify failed: {vcl_cur.summary}"
    assert "辨识" not in vcl_cur.row_item.note, "Stage 4 cur note must not leak implicit comparison"
    assert abs(vcl_cur.fc_meas_hz - fc_design_hz) / fc_design_hz < 0.12, f"fc_meas err: {vcl_cur.fc_meas_hz}"
    assert vcl_cur.tau_e_fw_ms is not None and abs(vcl_cur.tau_e_fw_ms - (ld_true_h / rs_true_ohm * 1e3)) < 0.15

    b0_true = flux_true_pu / tm_true_s
    wo_true = 150.0
    b1_l = 2.0 * wo_true * dt
    b2_l = (wo_true * wo_true * dt) / b0_true
    b0_ts_l = b0_true * dt
    kp_spd = 27.0 / b0_true
    n_sl1, n_sacc, n_sdec = 2400, 5600, 4000
    n_stot = n_sl1 + n_sacc + n_sdec
    t_cl2 = np.arange(n_stot, dtype=np.float64) * dt
    wref_cl2 = np.empty(n_stot)
    wmeas_cl2 = np.empty(n_stot)
    wobs_cl2 = np.empty(n_stot)
    z2_cl2 = np.empty(n_stot)
    iq_cl2 = np.empty(n_stot)
    ph_cl2 = ["cl_spd_low1"] * n_sl1 + ["cl_spd_acc"] * n_sacc + ["cl_spd_dec"] * n_sdec
    w_r = 0.24
    z1_s = 0.24
    z2_s = -(tc_true_pu + b_true_pu * 0.24) / flux_true_pu
    wr_s = 0.24
    cl_elec_rad = 0.0
    cl_sec = 0
    cl_last_et = 0.0
    cl_hall_hold = 0.24
    for k in range(n_stot):
        if n_sl1 <= k < (n_sl1 + n_sacc):
            wr_s = min(0.42, wr_s + 2.0 * dt)
        elif k >= (n_sl1 + n_sacc):
            wr_s = max(0.24, wr_s - 0.6 * dt)
        u_iq = max(-0.25, min(0.25, kp_spd * (wr_s - z1_s) - z2_s))
        iq_f = (tc_true_pu + b_true_pu * w_r) / flux_true_pu
        w_r = max(0.0, w_r + b0_true * (u_iq - iq_f) * dt)
        cl_elec_rad += (w_r * scale.w_elec_base_rads) * dt
        if cl_elec_rad >= asym_spans[cl_sec]:
            cl_elec_rad -= asym_spans[cl_sec]
            tc_now = k * dt
            if cl_last_et > 0.0 and (tc_now - cl_last_et) > 1e-5:
                cl_hall_hold = (nom_span / (tc_now - cl_last_et)) / scale.w_elec_base_rads
            cl_last_et = tc_now
            cl_sec = (cl_sec + 1) % 6
        wm_k = cl_hall_hold + rng.normal(0.0, 0.0008)
        wref_cl2[k], wmeas_cl2[k], wobs_cl2[k], z2_cl2[k], iq_cl2[k] = wr_s, wm_k, z1_s, z2_s, u_iq
        err_l = z1_s - wm_k
        z1_s = z1_s + b0_ts_l * (u_iq + z2_s) - b1_l * err_l
        z2_s = z2_s - b2_l * err_l

    vcl_spd = evaluate_closed_loop_speed(
        {
            "t_foc_s": t_cl2,
            "spd_ref_PU": _quant_q14(wref_cl2),
            "spd_meas_PU": _quant_q14(wmeas_cl2),
            "spd_obs_PU": _quant_q14(wobs_cl2),
            "spd_dist_obs_PU": _quant_q14(z2_cl2),
            "iq_sync_PU": _quant_q14(iq_cl2),
            "iq_fbk_PU": _quant_q14(iq_cl2 + rng.normal(0.0, 0.0003, size=n_stot)),
        },
        ph_cl2,
        scale,
    )
    assert vcl_spd.ok and vcl_spd.row_item.quality == "OK", f"Closed-loop spd verify failed: {vcl_spd.summary}"
    assert "辨识" not in vcl_spd.row_item.note, "Stage 4 spd note must not leak implicit comparison"
    assert vcl_spd.b0_fw_per_s is not None and abs(vcl_spd.b0_fw_per_s - b0_true) / b0_true < 0.03

    # 5. 显式参数对比报告自检（匹配态 -> OK；人为失配态 -> WARN/FAIL）
    cmp_rep = build_explicit_param_comparison(
        scale,
        stage1=res1,
        stage2_d=res2d,
        stage2_q=res2q,
        stage3=res3,
        verify_cur=vcl_cur,
        verify_spd=vcl_spd,
    )
    assert cmp_rep.ok and cmp_rep.overall_quality == "OK" and len(cmp_rep.items) == 2, f"Explicit compare failed: {cmp_rep.headline}"

    # 6. 跨传感器通用性自检：模拟 ABZ 编码器 ZLatched 常驻置 1 (new_edge≡1, hall_raw≡0) + 1fe 偏心谐波 + 200 Hz 高带宽长平顶电流环
    abz_w_cont = np.empty(n3)
    abz_elec = 0.0
    w_sim_abz = 0.0
    iq_sim_abz = 0.0
    uq_sim_abz = 0.0
    w_zoh_2k = 0.0
    cur_k = 0
    for pname, uq_cmd, dur in schedule:
        cnt = int(round(dur / dt3))
        for _ in range(cnt):
            uq_sim_abz = min(uq_cmd, uq_sim_abz + 0.0071 * div3) if uq_sim_abz < uq_cmd else max(uq_cmd, uq_sim_abz - 0.0071 * div3)
            vd_s = vd_true_pu if iq_sim_abz >= 0.0 else -vd_true_pu
            iq_sim_abz += ((uq_sim_abz - vd_s - flux_true_pu * w_sim_abz - rs_true_pu * iq_sim_abz) / tau_q) * dt3
            te_a = flux_true_pu * iq_sim_abz
            tf_a = b_true_pu * w_sim_abz + (tc_true_pu if w_sim_abz > 1e-4 else 0.0)
            w_sim_abz = max(0.0, w_sim_abz + ((te_a - tf_a) / tm_true_s) * dt3)
            abz_elec += (w_sim_abz * scale.w_elec_base_rads) * dt3
            if cur_k % 5 == 0:
                w_zoh_2k = w_sim_abz * (1.0 + 0.07 * math.sin(abz_elec))
            abz_w_cont[cur_k] = w_zoh_2k + rng.normal(0.0, 0.0010)
            cur_k += 1
    cols3_abz = dict(cols3)
    cols3_abz["spd_meas_PU"] = _quant_q14(abz_w_cont)
    cols3_abz["new_edge"] = np.ones(n3, dtype=np.uint8)   # ZLatched 常驻锁存位恒为 1
    cols3_abz["hall_raw"] = np.zeros(n3, dtype=np.uint8)  # 非 Hall 传感器扇区码恒为 0
    res3_abz = fit_flux_and_mechanics(
        cols3_abz,
        ph3,
        scale,
        rs_pu=res1.rs_param.pu_val,
        ld_pu=ld_est_pu,
        lq_pu=lq_est_pu,
    )
    assert res3_abz.ok and "整电周期连续分段积分" in res3_abz.inertia_param.note, f"ABZ node dispatch failed: {res3_abz.inertia_param.note}"
    assert res3_abz.inertia_param.r2 >= 0.995, f"ABZ inertia R² too low: {res3_abz.inertia_param.r2:.4f}"
    assert abs((res3_abz.inertia_param.si_val or 0.0) - j_true_kgm2) / j_true_kgm2 < 0.05

    # 200 Hz 快电流环 + 65 ms 长平顶 ADC 噪声窗口一阶 R² 尺度不变性校验
    fc_fast_hz = 200.0
    n_fpre, n_fstp = 120, 1300  # 65 ms @ 20 kHz
    n_ftot = n_fpre + n_fstp
    kp_f = (0.00044 * 2.0 * math.pi * fc_fast_hz) / scale.z_base_ohm
    ki_f = (0.60 * 2.0 * math.pi * fc_fast_hz) / (scale.foc_freq_hz * scale.z_base_ohm)
    rs_f_pu = 0.60 / scale.z_base_ohm
    alpha_f = math.exp(-dt * rs_f_pu / (0.00044 / scale.z_base_ohm))
    r_f_arr, y_f_arr, u_f_arr = np.zeros(n_ftot), np.zeros(n_ftot), np.zeros(n_ftot)
    rf_c, yf_c = 0.025, 0.025
    int_f = vd_true_pu + rs_f_pu * yf_c
    for k in range(n_ftot):
        rf_c = min(0.025 if k < n_fpre else 0.080, rf_c + 0.010)
        r_f_arr[k] = rf_c
        y_f_arr[k] = yf_c + rng.normal(0.0, 0.0016)  # ~±0.064 A RMS ADC 底噪
        ef = rf_c - y_f_arr[k]
        int_f += ki_f * ef
        uc = max(-0.95, min(0.95, kp_f * ef + int_f))
        u_f_arr[k] = uc
        yf_c = alpha_f * yf_c + (1.0 - alpha_f) * (max(0.0, uc - vd_true_pu) / rs_f_pu)
    vcl_fast = evaluate_closed_loop_current(
        {
            "t_foc_s": np.arange(n_ftot, dtype=np.float64) * dt,
            "id_ref_PU": _quant_q14(r_f_arr),
            "id_fbk_PU": _quant_q14(y_f_arr),
            "ud_ref_PU": _quant_q14(u_f_arr),
        },
        ["cl_pre_d"] * n_fpre + ["cl_step_d"] * n_fstp,
        scale,
    )
    assert vcl_fast.ok and vcl_fast.row_item.quality == "OK" and vcl_fast.r2_first_order >= 0.95, (
        f"Fast 200Hz current loop R² check failed: {vcl_fast.summary}"
    )

    # 7. 默认 3 轮抗离群融合自检：掺入 1 轮 +42% 齿槽离群估计时，中位数内点筛查 + R² 加权应精确收敛至真值且不污染说明文本
    outlier_d = Stage2InductanceResult(
        True,
        "d",
        "outlier",
        IdentifiedParam(
            "ld",
            "阶段2 · 静止电感",
            "直轴同步电感",
            "Ld",
            res2d.l_param.pu_val * 1.42,
            "PU",
            (res2d.l_param.si_val or 0.0) * 1.42,
            "mH",
            0.88,
            "WARN",
            res2d.l_param.note,
        ),
        res2d.tau_e_ms * 1.42,
        res2d.t_ms,
        res2d.i_meas_pu,
        res2d.i_fit_pu,
        res2d.u_meas_pu,
        (),
    )
    fused_s1 = fuse_stage1_results([res1, res1, res1], scale)
    fused_s2d = fuse_stage2_results([res2d, outlier_d, res2d], scale)
    fused_s3 = fuse_stage3_results([res3, res3_abz, res3], scale)
    assert fused_s1.ok and "轮" not in fused_s1.rs_param.note
    assert fused_s2d.ok and abs(fused_s2d.l_param.pu_val - res2d.l_param.pu_val) / res2d.l_param.pu_val < 1e-6
    assert "轮" not in fused_s2d.l_param.note
    assert fused_s3.ok and "轮" not in fused_s3.flux_param.note and "轮" not in fused_s3.inertia_param.note

    return (
        True,
        f"Rs={res1.rs_param.si_val:.3f}Ω, Ld={ld_est_pu*scale.l_base_h*1e3:.3f}mH, "
        f"Lq={lq_est_pu*scale.l_base_h*1e3:.3f}mH, ψf={res3.flux_param.si_val:.5f}Wb, "
        f"J={res3.inertia_param.si_val:.6f}kg·m², fc_cl={vcl_cur.fc_meas_hz:.1f}Hz, b0_fw={vcl_spd.b0_fw_per_s:.1f}s⁻¹, cmp={cmp_rep.overall_quality}",
    )
