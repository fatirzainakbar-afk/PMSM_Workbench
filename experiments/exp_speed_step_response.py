#!/usr/bin/env python3
"""
通用内置工况示例 — 速度阶跃响应与稳态精度测试 (Speed Step Response)
======================================================================
特点：
  - 仅依赖开放协议标准固定地址 (`0x0000` / `0x0100..0x011C` / `0xFE00`) 与标准遥测流，
    兼容所有实现 Level 2 (CMD + DATA) 开放协议的电机固件（含评估板、产品板及第三方固件）；
  - 同时作为自定义工况脚本的官方编写范本：复制本文件到任意本地目录修改后，
    在上位机「自动化实验」页点击「载入目录」选中该文件夹即可直接运行。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

import time
from typing import Any

import numpy as np

import _telem_capture as tc
from workbench.experiments.base import BaseExperiment, ExperimentContext, MetricColumn, ParamSpec


def _pick_first_col(cols: dict[str, np.ndarray], candidates: tuple[str, ...]) -> np.ndarray | None:
    for name in candidates:
        arr = cols.get(name)
        if arr is not None and len(arr) > 0:
            return arr
    return None


def _analyze_step_run(
    cols: dict[str, np.ndarray],
    phases: list[str],
    target_pu: float,
) -> dict[str, Any]:
    """基于标准转速/电流反馈列计算上升时间、超调量、稳态精度与电流峰值。"""
    out: dict[str, Any] = {}
    t = cols.get("t_foc_s")
    spd = _pick_first_col(cols, ("spd_fbk_PU", "spd_obs_PU", "spd_meas_PU", "spd_filt_PU"))
    iq = _pick_first_col(cols, ("iq_fbk_PU", "iq_ref_PU"))
    if t is None or spd is None or len(t) < 20:
        return out

    ph = np.asarray(phases[: len(t)])
    run_idx = np.where(ph == "step_run")[0]
    if len(run_idx) < 10:
        return out

    t_seg = t[run_idx] - t[run_idx[0]]
    s_seg = spd[run_idx]
    sgn = 1.0 if target_pu >= 0.0 else -1.0
    mag_target = abs(target_pu)
    s_signed = s_seg * sgn

    # 1. 上升时间 (10% -> 90% 目标值)
    if mag_target > 1e-4:
        i10 = np.where(s_signed >= 0.10 * mag_target)[0]
        i90 = np.where(s_signed >= 0.90 * mag_target)[0]
        if len(i10) > 0 and len(i90) > 0 and i90[0] >= i10[0]:
            out["rise_ms"] = round(float(t_seg[i90[0]] - t_seg[i10[0]]) * 1000.0, 2)

        # 2. 阶跃超调量 (%)
        peak_val = float(np.max(s_signed))
        overshoot = max(0.0, (peak_val - mag_target) / mag_target * 100.0)
        out["overshoot_pct"] = round(overshoot, 2)

    # 3. 后半段稳态均值与纹波标准差
    tail_start = len(s_seg) // 2
    s_ss = s_seg[tail_start:]
    if len(s_ss) >= 5:
        out["ss_mean_pu"] = round(float(np.mean(s_ss)), 5)
        out["ss_ripple_std"] = round(float(np.std(s_ss)), 5)

    # 4. 阶跃过程交轴电流峰值
    if iq is not None and len(iq) == len(t):
        out["iq_peak_pu"] = round(float(np.max(np.abs(iq[run_idx]))), 4)

    return out


class SpeedStepResponseExperiment(BaseExperiment):
    exp_code = "STD_001"
    exp_id = "speed_step_response"
    name = "速度阶跃响应与稳态测试（通用示例）"
    category = "通用标准"
    order = 5
    summary = (
        "面向所有实现 Level 2 (CMD+DATA) 协议的通用速度环自动化测试：自动遍历多档目标转速，"
        "完成「静止基线 → 阶跃运行 → 停机恢复」无损录波并计算上升时间、超调量、稳态纹波与电流峰值。"
    )
    requires_motion = True
    required_modes = (tc.CTRL_MODE_VELOCITY,)
    writes_od_params = False
    default_tag = "speed_step"

    def param_specs(self) -> list[ParamSpec]:
        return [
            ParamSpec(
                "speeds",
                "目标转速列表 (PU)",
                "float_list",
                "0.20, 0.40",
                group="1. 阶跃工况",
                tooltip="逗号分隔的有符号标幺转速列表，例如 0.20, 0.40, -0.20",
            ),
            ParamSpec(
                "stop_mode",
                "停机策略",
                "choice",
                0,
                group="1. 阶跃工况",
                choices=((0, "0: FREE (自由滑行)"), (1, "1: BRAKE (电子刹车)")),
            ),
            ParamSpec(
                "telem_group",
                "遥测协议组 (0x0106)",
                "choice",
                1,
                group="2. 采样与时序",
                choices=(
                    (1, "1: JF SPEED (4ch 通用推荐)"),
                    (16, "16: BIN_CTRL (12ch 32B 科研帧)"),
                ),
                tooltip="组 1 (JustFloat 4ch) 几乎所有 Level 2 固件都支持；组 16 适用于实现 32B 二进制帧的固件",
            ),
            ParamSpec("div", "采样分频 (0x011C)", "int", 1, min_val=1, max_val=20, step=1, group="2. 采样与时序"),
            ParamSpec("idle_s", "启动前基线 (s)", "float", 0.25, min_val=0.05, max_val=5.0, step=0.05, group="2. 采样与时序"),
            ParamSpec("run_s", "阶跃持续时长 (s)", "float", 2.0, min_val=0.3, max_val=30.0, step=0.2, group="2. 采样与时序"),
            ParamSpec("stop_s", "停机观察时长 (s)", "float", 0.8, min_val=0.1, max_val=10.0, step=0.1, group="2. 采样与时序"),
            ParamSpec("max_spd_pu", "超速护栏 (PU)", "float", 0.85, min_val=0.1, max_val=1.5, step=0.05, group="3. 安全护栏与导出"),
            ParamSpec("max_iq_pu", "过流护栏 (PU)", "float", 0.60, min_val=0.05, max_val=1.2, step=0.05, group="3. 安全护栏与导出"),
            ParamSpec("tag", "批次标签", "str", "speed_step", group="3. 安全护栏与导出"),
            ParamSpec("save_csv", "额外导出 CSV", "bool", False, group="3. 安全护栏与导出"),
            ParamSpec("save_png", "额外导出 PNG 图", "bool", False, group="3. 安全护栏与导出"),
        ]

    def metric_columns(self) -> list[MetricColumn]:
        return [
            MetricColumn("target_pu", "目标(PU)"),
            MetricColumn("rise_ms", "上升(ms)"),
            MetricColumn("overshoot_pct", "超调(%)"),
            MetricColumn("ss_mean_pu", "稳态均值"),
            MetricColumn("ss_ripple_std", "稳态纹波"),
            MetricColumn("iq_peak_pu", "Iq峰值"),
        ]

    def recommend_params(
        self,
        sys_snap: dict[str, Any],
        current_params: dict[str, Any],
    ) -> tuple[dict[str, Any], str]:
        acc = float(sys_snap.get("spd_acc_max_pu") or 0.0)
        dec = float(sys_snap.get("spd_dec_max_pu") or 0.0)
        if acc <= 1e-4 or dec <= 1e-4:
            return {}, ""
        speeds = current_params.get("speeds") or [0.40]
        v_max = max((abs(float(s)) for s in speeds), default=0.40)
        t_acc = v_max / acc
        t_dec = v_max / dec
        rec_run = round(max(1.5, t_acc + 1.2), 1)
        rec_stop = round(max(0.8, t_dec + 0.5), 1)
        reason = (
            f"当前板卡 Acc={acc:.3f} PU/s, Dec={dec:.3f} PU/s, 最大转速 v={v_max:.2f} PU "
            f"→ 加速 {t_acc:.2f}s / 减速 {t_dec:.2f}s；推荐 阶跃持续={rec_run:.1f}s, 停机观察={rec_stop:.1f}s"
        )
        return {"run_s": rec_run, "stop_s": rec_stop}, reason

    def check_support(
        self,
        caps: Any,
        profile: Any = None,
        params: dict[str, Any] | None = None,
    ) -> tuple[bool, str]:
        _ = (profile, params)
        if caps is not None and bool(getattr(caps.links, "cmd_connected", False)) and caps.identity is not None:
            if tc.CTRL_MODE_VELOCITY not in getattr(caps.ui, "supported_ctrl_modes", (tc.CTRL_MODE_VELOCITY,)):
                return False, "当前固件未启用速度闭环模式 (MODE_VELOCITY)"
        return True, ""

    def validate_params(self, params: dict[str, Any]) -> tuple[bool, str]:
        speeds = params.get("speeds") or []
        if not speeds:
            return False, "请至少输入 1 个目标转速 (PU)。"
        max_spd = float(params.get("max_spd_pu", 0.85))
        for s in speeds:
            if abs(float(s)) < 1e-4:
                return False, "目标转速列表不能包含 0（请填写非零转速）。"
            if abs(float(s)) >= max_spd:
                return False, f"目标转速 {s:+.3f} PU 大于或等于超速护栏 {max_spd:.2f} PU。"
        return True, ""

    def estimate_runs(self, params: dict[str, Any]) -> int:
        return len(params.get("speeds") or [])

    def format_confirm_text(self, params: dict[str, Any]) -> str:
        speeds = params.get("speeds") or []
        spd_txt = ", ".join(f"{float(s):+.2f}" for s in speeds)
        return (
            f"即将执行通用速度阶跃响应测试（共 {len(speeds)} 档转速）：\n"
            f"  目标转速 (PU) : [{spd_txt}]\n"
            f"  单次时长      : 基线 {params['idle_s']} s → 运行 {params['run_s']} s → 停机 {params['stop_s']} s\n"
            f"  软护栏        : |Spd| ≤ {params['max_spd_pu']} PU, |Iq| ≤ {params['max_iq_pu']} PU\n\n"
            "请确认电机周围无干涉，运行期间可随时按 Space / Esc 急停。"
        )

    def run(self, ctx: ExperimentContext, params: dict[str, Any]) -> None:
        speeds = [float(s) for s in params["speeds"]]
        stop_mode = int(params["stop_mode"])
        telem_group = int(params["telem_group"])
        div = int(params["div"])
        idle_s = float(params["idle_s"])
        run_s = float(params["run_s"])
        stop_s = float(params["stop_s"])
        max_spd = float(params["max_spd_pu"])
        max_iq = float(params["max_iq_pu"])
        save_csv = bool(params["save_csv"])
        save_png = bool(params["save_png"])

        # 保存入口配置以便 finally 还原
        entry_snap = ctx.snapshot_od()
        ctx.log(f"=== 开始速度阶跃测试: {len(speeds)} 档转速, 遥测组={telem_group}, 分频={div} ===")

        try:
            ctx.safe_stop()
            time.sleep(0.15)
            ctx.write_reg(tc.REG_CTRL_MODE, tc.CTRL_MODE_VELOCITY, "CTRL_MODE=VELOCITY")
            ctx.write_reg(tc.REG_STOP_MODE, stop_mode, f"STOP_MODE={stop_mode}")
            schema = ctx.prepare_stream(telem_group, div)

            for idx, target_pu in enumerate(speeds, start=1):
                ctx.check_abort(f"step_{idx}")
                sgn_tag = "pos" if target_pu >= 0 else "neg"
                label = f"step_{idx:02d}_{sgn_tag}_{abs(target_pu):.2f}pu".replace(".", "p")
                ctx.progress(idx - 1, len(speeds), f"[{idx}/{len(speeds)}] 目标 {target_pu:+.2f} PU")
                ctx.log(f"--- [{idx}/{len(speeds)}] 开始 {label} (target={target_pu:+.3f} PU) ---")

                pre_snap = dict(entry_snap) if idx == 1 else ctx.snapshot_od()
                status = "PASS"
                err_msg = ""

                ctx.write_q16(tc.REG_SPD_TARGET, target_pu, f"SPD_TARGET={target_pu:+.3f}")
                ctx.start_record("idle_pre", div)
                try:
                    ctx.wait(idle_s, "idle_pre", schema=schema, check_motion=False, max_spd_pu=max_spd, max_iq_pu=max_iq)
                    ctx.mark("step_run", f"RUN_CMD=1 target={target_pu:+.3f}")
                    ctx.write_reg(tc.REG_RUN_CMD, 1, "RUN_CMD=1")
                    ctx.wait(run_s, "step_run", schema=schema, check_motion=True, max_spd_pu=max_spd, max_iq_pu=max_iq)
                    ctx.mark("stop_post", "RUN_CMD=0")
                    ctx.safe_stop()
                    ctx.wait(stop_s, "stop_post", schema=schema, check_motion=False, max_spd_pu=max_spd, max_iq_pu=max_iq)
                except tc.AbortRunError as exc:
                    status = "ABORT"
                    err_msg = str(exc)
                    ctx.safe_stop()
                    ctx.stop_and_archive(
                        label=label,
                        schema=schema,
                        div=div,
                        status=status,
                        error=err_msg,
                        save_csv=save_csv,
                        save_png=save_png,
                        pre_snap=pre_snap,
                        post_snap=None,
                        analyzer=lambda c, p, _e, t=target_pu: {"target_pu": round(t, 3), **_analyze_step_run(c, p, t)},
                    )
                    raise

                row = ctx.stop_and_archive(
                    label=label,
                    schema=schema,
                    div=div,
                    status=status,
                    error=err_msg,
                    save_csv=save_csv,
                    save_png=save_png,
                    pre_snap=pre_snap,
                    post_snap=None,
                    analyzer=lambda c, p, _e, t=target_pu: {"target_pu": round(t, 3), **_analyze_step_run(c, p, t)},
                )
                m = row.get("metrics", {})
                ctx.log(
                    f"✓ {label} 完成: n={row['frames']}, rise={m.get('rise_ms', '—')} ms, "
                    f"overshoot={m.get('overshoot_pct', '—')}%, ss={m.get('ss_mean_pu', '—')} ± {m.get('ss_ripple_std', '—')} PU"
                )
                if idx < len(speeds):
                    time.sleep(0.35)
        finally:
            ctx.safe_stop()
            # 仅在通信仍在线时还原入口模式与停机策略，失联态由宿主 recover_after_failure 统一快速收口
            if ctx.modbus.is_connected():
                if isinstance(entry_snap.get("stop_mode"), int):
                    ctx.modbus.write_u32(tc.REG_STOP_MODE, int(entry_snap["stop_mode"]))
                if isinstance(entry_snap.get("ctrl_mode"), int):
                    ctx.modbus.write_u32(tc.REG_CTRL_MODE, int(entry_snap["ctrl_mode"]))
