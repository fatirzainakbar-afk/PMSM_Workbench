#!/usr/bin/env python3
"""
PMSM SDK V3 台架纯数学诊断与霍尔代数引擎（零硬件依赖）
===================================================================
提供：
  - 三相电流采样极性与 A/B/C 通道配对 18 模板最小二乘分类器 + 低侧 A 相反相检测
  - 120° 霍尔格雷环校验、居中电角反推原始扇区、正转表合成与 30° 交界 3 候选择优
  - 双向速度对称度计算
  - 离线算法自检入口 (`run_offline_self_test`)
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Sequence

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402

SQRT3 = math.sqrt(3.0)
HALF_SQRT3 = SQRT3 * 0.5

CANONICAL_HALL_SEQ: tuple[int, ...] = (4, 6, 2, 3, 1, 5)
# mtr_sensor_hall.c: s_HallSectorBaseAngle = {60074, 5461, 16384, 27307, 38229, 49152}
# 对应的 HALL_ANGLE_CENTER = (base + (width >> 1)) & 0xFFFF (ElecOffset_ticks == 0)
HALL_SECTOR_CENTERS: tuple[int, ...] = (65535, 10922, 21845, 32768, 43690, 54613)

_PHASE_NAMES: tuple[str, str, str] = ("A(U)", "B(V)", "C(W)")
_PHASE_MACROS: tuple[str, str, str] = (
    "BOARD_AFE_CUR_SIGN_A",
    "BOARD_AFE_CUR_SIGN_B",
    "BOARD_AFE_CUR_SIGN_C",
)


# ============================================================
# 三相电流采样极性与通道置换分类器
# ============================================================
@dataclass(frozen=True)
class CurrentTemplate:
    code: str
    label: str
    perm: tuple[int, int, int]
    signs: tuple[int, int, int]
    mat: tuple[float, float, float, float]  # (d1, d2, q1, q2)


@dataclass(frozen=True)
class CurrentDiag:
    ok: bool
    code: str
    summary: str
    recommendation: str
    est_i0_pu: float
    best_template: CurrentTemplate | None
    rel_err: float
    v3_asym: float
    v1: tuple[float, float]
    v2: tuple[float, float]
    v3: tuple[float, float]


def _inline_clarke_dq_at_zero(ma: float, mb: float, mc: float) -> tuple[float, float]:
    """复现 MotorCore INLINE_3SHUNT 共模扣除 + Clarke + Park(theta=0) 的精确线性映射。"""
    id_val = (2.0 * ma - mb - mc) / 3.0
    iq_val = (mb - mc) / SQRT3
    return id_val, iq_val


def _simulate_inline_matrix(
    perm: tuple[int, int, int],
    signs: tuple[int, int, int],
) -> tuple[float, float, float, float]:
    """计算给定通道置换 perm 与符号 signs 下的归一化 2x2 观测矩阵 (d1, d2, q1, q2)。

    物理定子稳态电流（归一化 I0 = 1）:
      Vector 1 (Ud=+U0, Uq=0): (Ia, Ib, Ic) = (+1.0, -0.5, -0.5)
      Vector 2 (Ud=0, Uq=+U0): (Ia, Ib, Ic) = ( 0.0, +sqrt(3)/2, -sqrt(3)/2)
    """
    i_v1 = (1.0, -0.5, -0.5)
    i_v2 = (0.0, HALF_SQRT3, -HALF_SQRT3)

    m1 = tuple(signs[k] * i_v1[perm[k]] for k in range(3))
    m2 = tuple(signs[k] * i_v2[perm[k]] for k in range(3))
    d1, q1 = _inline_clarke_dq_at_zero(m1[0], m1[1], m1[2])
    d2, q2 = _inline_clarke_dq_at_zero(m2[0], m2[1], m2[2])
    return (d1, d2, q1, q2)


def _build_current_templates() -> tuple[CurrentTemplate, ...]:
    templates: list[CurrentTemplate] = []
    # 1. 正常通道顺序 (A, B, C) 下的全部 8 种符号组合
    for sa in (1, -1):
        for sb in (1, -1):
            for sc in (1, -1):
                signs = (sa, sb, sc)
                if signs == (1, 1, 1):
                    code = "OK"
                    label = "三相极性与通道配对完全正常 (+A,+B,+C)"
                elif signs == (-1, -1, -1):
                    code = "ALL_INVERTED"
                    label = "三相电流采样极性整体取反 (-A,-B,-C)"
                else:
                    flipped = [n for n, s in zip(_PHASE_NAMES, signs) if s < 0]
                    code = "SIGN_FLIP"
                    label = f"局部相电流极性取反 ({', '.join(flipped)} 反相)"
                templates.append(
                    CurrentTemplate(
                        code=code,
                        label=label,
                        perm=(0, 1, 2),
                        signs=signs,
                        mat=_simulate_inline_matrix((0, 1, 2), signs),
                    )
                )

    # 2. 全部 5 种非恒等通道置换 × 全局符号 ±1（10 种正交模板）
    perms: tuple[tuple[int, int, int], ...] = (
        (0, 2, 1),
        (1, 0, 2),
        (2, 1, 0),
        (1, 2, 0),
        (2, 0, 1),
    )
    for perm in perms:
        p_txt = ",".join(_PHASE_NAMES[i] for i in perm)
        for g in (1, -1):
            g_txt = "同相" if g > 0 else "且整体反相"
            templates.append(
                CurrentTemplate(
                    code="CHANNEL_SWAP",
                    label=f"采样/PWM 相序错位 (读作 [{p_txt}], {g_txt})",
                    perm=perm,
                    signs=(g, g, g),
                    mat=_simulate_inline_matrix(perm, (g, g, g)),
                )
            )
    return tuple(templates)


CURRENT_TEMPLATES: tuple[CurrentTemplate, ...] = _build_current_templates()


def _format_sign_fix_hint(signs: tuple[int, int, int]) -> str:
    flipped_macros = [m for m, s in zip(_PHASE_MACROS, signs) if s < 0]
    if not flipped_macros:
        return "无需修改 board_cfg.h。"
    return (
        "请在 Config/board_cfg.h 中将以下宏取反 (+1.0 <-> -1.0) 后重新编译烧录: "
        + ", ".join(flipped_macros)
    )


def _format_swap_fix_hint(perm: tuple[int, int, int], global_sign: int) -> str:
    mapping = ", ".join(
        f"采样{_PHASE_NAMES[k]} 实际测到了 {_PHASE_NAMES[perm[k]]}"
        for k in range(3)
        if perm[k] != k
    )
    sign_note = "；此外三相整体反相，需同步翻转 BOARD_AFE_CUR_SIGN_{A,B,C}" if global_sign < 0 else ""
    return f"请核对 ADC 注入通道与 TIM1 U/V/W 相序映射 ({mapping}){sign_note}。"


def diagnose_current_polarity(
    v1: tuple[float, float],
    v2: tuple[float, float],
    v3: tuple[float, float],
    *,
    min_mag_pu: float = 0.008,
) -> CurrentDiag:
    """依据 LOCK_AXIS (0°) 三矢量观测值判别电流采样极性与通道配对。"""
    id1, iq1 = v1
    id2, iq2 = v2
    id3, iq3 = v3
    m1 = math.hypot(id1, iq1)
    m2 = math.hypot(id2, iq2)
    m3 = math.hypot(id3, iq3)

    if max(m1, m2, m3) < min_mag_pu:
        return CurrentDiag(
            ok=False,
            code="NO_CURRENT",
            summary=f"三矢量采样电流幅值过小 (max={max(m1, m2, m3):.4f} PU < {min_mag_pu:.4f} PU)",
            recommendation="请检查直流母线是否已上电、电机三相线是否可靠连接、或适当调大 --u-open 后重试。",
            est_i0_pu=max(m1, m2, m3),
            best_template=None,
            rel_err=1.0,
            v3_asym=1.0,
            v1=v1,
            v2=v2,
            v3=v3,
        )

    meas = (id1, id2, iq1, iq2)
    meas_norm = math.sqrt(sum(x * x for x in meas))
    if meas_norm < 1e-9:
        meas_norm = 1e-9

    scored: list[tuple[float, float, CurrentTemplate]] = []
    for tpl in CURRENT_TEMPLATES:
        dot = sum(a * b for a, b in zip(meas, tpl.mat))
        norm_t2 = sum(b * b for b in tpl.mat)
        scale = max(dot / norm_t2, 0.0)
        err = math.sqrt(sum((a - scale * b) ** 2 for a, b in zip(meas, tpl.mat))) / meas_norm
        scored.append((err, scale, tpl))
    scored.sort(key=lambda item: item[0])

    best_err, best_scale, best_tpl = scored[0]
    v3_asym = math.hypot(id3 + id1, iq3 + iq1) / max(m1, m3, 1e-6)

    if best_tpl.code == "OK" and best_err < 0.18:
        mag_ratio_12 = iq2 / max(id1, 1e-6) if id1 > 0.0 else 0.0
        mag_ratio_13 = (-id3) / max(id1, 1e-6) if id1 > 0.0 else 0.0
        cross_1 = abs(iq1) / max(abs(id1), 1e-6)
        cross_2 = abs(id2) / max(abs(iq2), 1e-6)

        if id3 >= 0.0 or v3_asym >= 0.35 or not (0.70 <= mag_ratio_13 <= 1.40):
            return CurrentDiag(
                ok=False,
                code="V3_ASYM",
                summary=(
                    f"+Ud/+Uq 看似正常，但 -Ud 反向矢量异常 "
                    f"(v1=({id1:+.4f},{iq1:+.4f}), v3=({id3:+.4f},{iq3:+.4f}), 非对称={v3_asym * 100:.1f}%)"
                ),
                recommendation=(
                    "若本板为下桥臂三电阻拓扑 (LOWSIDE_3SHUNT)，高度疑似 A 相单独反相，请检查 "
                    "BOARD_AFE_CUR_SIGN_A；若为内联拓扑，请检查 A 相零漂或运放偏置是否饱和。"
                ),
                est_i0_pu=best_scale,
                best_template=best_tpl,
                rel_err=best_err,
                v3_asym=v3_asym,
                v1=v1,
                v2=v2,
                v3=v3,
            )

        if (
            id1 > 0.0
            and iq2 > 0.0
            and cross_1 < 0.22
            and cross_2 < 0.22
            and 0.72 <= mag_ratio_12 <= 1.38
        ):
            return CurrentDiag(
                ok=True,
                code="OK",
                summary=(
                    f"三相电流极性与通道配对正常 (I0≈{best_scale:.4f} PU, "
                    f"残差={best_err * 100:.1f}%, ±Ud对称差={v3_asym * 100:.1f}%)"
                ),
                recommendation="无需修改 board_cfg.h，可安全进入后续开环与闭环阶段。",
                est_i0_pu=best_scale,
                best_template=best_tpl,
                rel_err=best_err,
                v3_asym=v3_asym,
                v1=v1,
                v2=v2,
                v3=v3,
            )

    if best_err < 0.28 and best_tpl.code in ("ALL_INVERTED", "SIGN_FLIP"):
        return CurrentDiag(
            ok=False,
            code=best_tpl.code,
            summary=f"检出{best_tpl.label} (匹配残差={best_err * 100:.1f}%, 估算 I0≈{best_scale:.4f} PU)",
            recommendation=_format_sign_fix_hint(best_tpl.signs),
            est_i0_pu=best_scale,
            best_template=best_tpl,
            rel_err=best_err,
            v3_asym=v3_asym,
            v1=v1,
            v2=v2,
            v3=v3,
        )

    if best_err < 0.28 and best_tpl.code == "CHANNEL_SWAP":
        return CurrentDiag(
            ok=False,
            code="CHANNEL_SWAP",
            summary=f"检出{best_tpl.label} (匹配残差={best_err * 100:.1f}%, 估算 I0≈{best_scale:.4f} PU)",
            recommendation=_format_swap_fix_hint(best_tpl.perm, best_tpl.signs[0]),
            est_i0_pu=best_scale,
            best_template=best_tpl,
            rel_err=best_err,
            v3_asym=v3_asym,
            v1=v1,
            v2=v2,
            v3=v3,
        )

    second_err, _, second_tpl = scored[1]
    return CurrentDiag(
        ok=False,
        code="AMBIGUOUS",
        summary=(
            f"电流响应未清晰匹配标准模型 (最近候选: {best_tpl.label} err={best_err * 100:.1f}%, "
            f"次近: {second_tpl.label} err={second_err * 100:.1f}%)"
        ),
        recommendation="请检查是否存在单相断线、通道混接并叠加局部反相、或调高 --u-open 使 I0 >= 0.03 PU 后复测。",
        est_i0_pu=best_scale,
        best_template=best_tpl,
        rel_err=best_err,
        v3_asym=v3_asym,
        v1=v1,
        v2=v2,
        v3=v3,
    )


# ============================================================
# 霍尔 120° 格雷环代数与 30° 交界三候选择优
# ============================================================
def is_valid_hall_gray_cycle(seq: Sequence[int]) -> bool:
    """校验 6 扇区表是否为标准 120° 霍尔单比特格雷环（即 [4,6,2,3,1,5] 的 12 种旋转/翻转之一）。"""
    if len(seq) != 6 or sorted(seq) != [1, 2, 3, 4, 5, 6]:
        return False
    for i in range(6):
        a = int(seq[i])
        b = int(seq[(i + 1) % 6])
        if bin(a ^ b).count("1") != 1:
            return False
    return True


def rotate_hall_seq(seq: Sequence[int], shift: int = 1) -> tuple[int, ...]:
    s = shift % 6
    t = tuple(int(x) for x in seq)
    return t[s:] + t[:s]


def infer_hall_sector_index(elec_ticks: int, *, max_err_ticks: int = 350) -> tuple[int | None, int]:
    """根据 HALL_ANGLE_CENTER 电角度输出唯一反推逻辑扇区下标 0..5。"""
    elec_u16 = elec_ticks & 0xFFFF
    best_idx = 0
    best_err = 0x7FFF
    for idx, center in enumerate(HALL_SECTOR_CENTERS):
        err = bc.wrap_delta_u16(elec_u16, center)
        if abs(err) < abs(best_err):
            best_idx = idx
            best_err = err
    if abs(best_err) > max_err_ticks:
        return None, best_err
    return best_idx, best_err


def synthesize_hall_cw_seq(
    cur_seq: Sequence[int],
    locked_raw_sector: int,
    dir_sign: int,
) -> tuple[int, ...]:
    """由当前合法 120° 霍尔环 cur_seq、0° 锁轴原始扇区码 r0 及拖转方向 dir_sign 合成精确正转表。"""
    if not is_valid_hall_gray_cycle(cur_seq):
        raise ValueError(f"cur_seq 非合法 120° 霍尔格雷环: {cur_seq}")
    if dir_sign not in (-1, 1):
        raise ValueError(f"dir_sign 必须为 +1 或 -1: {dir_sign}")
    if locked_raw_sector not in cur_seq:
        raise ValueError(f"locked_raw_sector ({locked_raw_sector}) 不在 {cur_seq} 中")
    pos0 = list(cur_seq).index(locked_raw_sector)
    return tuple(int(cur_seq[(pos0 + dir_sign * k) % 6]) for k in range(6))


def compute_speed_asymmetry(spd_pos: float, spd_neg: float) -> tuple[bool, float]:
    """计算 VOLTAGE/TORQUE 正反转速度对称度，返回 (方向是否均正确, 相对不对称度 [0, 1+])。"""
    if spd_pos <= 0.0 or spd_neg >= 0.0:
        return False, 1.0
    a = abs(spd_pos)
    b = abs(spd_neg)
    denom = max(a, b, 1e-9)
    return True, abs(a - b) / denom


@dataclass(frozen=True)
class HallCandidateEval:
    shift: int
    seq: tuple[int, ...]
    status: str
    spd_pos: float
    spd_neg: float
    asym: float
    detail: str


def build_hall_candidates(
    cur_seq: Sequence[int],
    locked_raw_sector: int,
    dir_sign: int,
) -> tuple[tuple[int, tuple[int, ...]], ...]:
    """构造以 0° 锁轴扇区 r0 为中心的 (0, +1, -1) 三组正转表候选，用于消除 30° 霍尔交界 1 扇区歧义。"""
    base = synthesize_hall_cw_seq(cur_seq, locked_raw_sector, dir_sign)
    return (
        (0, base),
        (1, rotate_hall_seq(base, 1)),
        (-1, rotate_hall_seq(base, -1)),
    )


def pick_best_hall_candidate(evals: Sequence[HallCandidateEval]) -> HallCandidateEval | None:
    """从已完成 VOLTAGE ±Uq 评估的候选中选出双向均正常旋转且最对称的最优表。"""
    valid = [
        e
        for e in evals
        if e.status in ("PASS", "WARN") and e.spd_pos > 0.005 and e.spd_neg < -0.005
    ]
    if not valid:
        return None
    valid.sort(key=lambda e: (round(e.asym, 4), -min(abs(e.spd_pos), abs(e.spd_neg)), abs(e.shift)))
    return valid[0]


# ============================================================
# 离线自检（纯 Python 算法回归，不依赖串口或硬件）
# ============================================================
def run_offline_self_test() -> int:
    print("正在执行 pmsm_bench 离线算法自检...")

    # 1. 全部 8 种 INLINE_3SHUNT 符号组合分类准确度
    for sa in (1, -1):
        for sb in (1, -1):
            for sc in (1, -1):
                signs = (sa, sb, sc)
                d1, d2, q1, q2 = _simulate_inline_matrix((0, 1, 2), signs)
                scale = 0.045
                v1 = (scale * d1, scale * q1)
                v2 = (scale * d2, scale * q2)
                v3 = (-scale * d1, -scale * q1)
                diag = diagnose_current_polarity(v1, v2, v3)
                if signs == (1, 1, 1):
                    assert diag.ok and diag.code == "OK", f"预期 OK, 实际 {diag}"
                else:
                    assert not diag.ok, f"符号 {signs} 不应通过: {diag}"
                    assert diag.best_template is not None and diag.best_template.signs == signs, (
                        f"符号 {signs} 分类错误: {diag}"
                    )

    # 2. 全部 5 种非恒等通道置换 × ±1 全局符号分类准确度
    for perm in ((0, 2, 1), (1, 0, 2), (2, 1, 0), (1, 2, 0), (2, 0, 1)):
        for g in (1, -1):
            d1, d2, q1, q2 = _simulate_inline_matrix(perm, (g, g, g))
            scale = 0.05
            diag = diagnose_current_polarity(
                (scale * d1, scale * q1),
                (scale * d2, scale * q2),
                (-scale * d1, -scale * q1),
            )
            assert not diag.ok and diag.code == "CHANNEL_SWAP", f"通道置换 {perm}/{g} 分类错误: {diag}"
            assert diag.best_template is not None and diag.best_template.perm == perm, f"置换不符: {diag}"

    # 3. LOWSIDE_3SHUNT A 相单反（v1/v2 看似正常，v3 反号）拦截测试
    diag_ls = diagnose_current_polarity((+0.04, 0.0), (0.0, +0.04), (+0.04, 0.0))
    assert not diag_ls.ok and diag_ls.code == "V3_ASYM", f"LOWSIDE A 反相未拦住: {diag_ls}"

    # 4. 零电流/开路拦截测试
    diag_open = diagnose_current_polarity((0.001, -0.001), (0.0, 0.002), (-0.001, 0.0))
    assert not diag_open.ok and diag_open.code == "NO_CURRENT", f"开路未拦住: {diag_open}"

    # 5. 全部 12 种合法 120° 霍尔序列 × 全部 12 种真实物理目标序列合成测试
    all_12: list[tuple[int, ...]] = []
    for k in range(6):
        all_12.append(rotate_hall_seq(CANONICAL_HALL_SEQ, k))
        all_12.append(rotate_hall_seq(tuple(reversed(CANONICAL_HALL_SEQ)), k))
    assert len(set(all_12)) == 12
    assert all(is_valid_hall_gray_cycle(s) for s in all_12)
    assert not is_valid_hall_gray_cycle((1, 2, 3, 4, 5, 6))

    for cur_seq in all_12:
        for true_seq in all_12:
            r0 = true_seq[0]
            pos_cur_0 = cur_seq.index(r0)
            pos_cur_1 = cur_seq.index(true_seq[1])
            dir_sign = 1 if (pos_cur_1 - pos_cur_0) % 6 == 1 else -1

            probe_seq = rotate_hall_seq(cur_seq, 1)
            true_idx_in_probe = probe_seq.index(r0)
            elec_angle = HALL_SECTOR_CENTERS[true_idx_in_probe]
            inferred_idx, err = infer_hall_sector_index(elec_angle)
            assert inferred_idx == true_idx_in_probe and err == 0
            inferred_r0 = probe_seq[inferred_idx]
            assert inferred_r0 == r0

            rebuilt = synthesize_hall_cw_seq(cur_seq, inferred_r0, dir_sign)
            assert rebuilt == true_seq, f"Hall 合成失败: cur={cur_seq}, true={true_seq}, got={rebuilt}"

    # 6. 打包/解包、速度对称性与 30° 霍尔交界三候选择优检查
    for seq in all_12:
        packed = mt.pack_hall_seq(seq)
        assert mt.unpack_hall_seq(packed) == seq
    assert compute_speed_asymmetry(0.20, -0.20) == (True, 0.0)
    ok_d, asym = compute_speed_asymmetry(0.20, 0.10)
    assert not ok_d and asym == 1.0

    cands = build_hall_candidates((4, 6, 2, 3, 1, 5), 5, 1)
    assert cands == (
        (0, (5, 4, 6, 2, 3, 1)),
        (1, (4, 6, 2, 3, 1, 5)),
        (-1, (1, 5, 4, 6, 2, 3)),
    )
    winner = pick_best_hall_candidate(
        [
            HallCandidateEval(0, cands[0][1], "FAIL", 0.057, 0.0, 1.0, "rev stall"),
            HallCandidateEval(1, cands[1][1], "PASS", 0.062, -0.060, 0.032, "symmetric"),
        ]
    )
    assert winner is not None and winner.shift == 1 and winner.seq == (4, 6, 2, 3, 1, 5)

    print("PMSM_BENCH_SELF_TEST_PASS (8 符号 + 10 置换 + 低侧 A 反相 + 144 组霍尔 + 3 候选择优)")
    return 0
