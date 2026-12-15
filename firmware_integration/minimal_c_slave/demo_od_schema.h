/**
 * @file      demo_od_schema.h
 * @brief     第三方通用 PMSM 演示固件 (Minimal C99 Slave) 外部对象字典描述文件 (DEMO_od_profile.json) 自动生成契约指纹
 * @note
 * - 本文件由 `pmsm_cli.py od-check --emit-schema` 基于 `DEMO_od_profile.json` 自动生成，请勿手工修改哈希值。
 * - 固件在 `0xFE22 (KIT_OD_SYS_OD_SCHEMA_HASH)` 导出 `APP_OD_SCHEMA_HASH`，上位机加载 JSON 时自动比对。
 ******************************************************************************
 */

#ifndef DEMO_OD_SCHEMA_H
#define DEMO_OD_SCHEMA_H

#define APP_OD_SCHEMA_HASH           (0x978C605FUL) /**< `DEMO_od_profile.json` FNV-1a 32 位业务字典契约指纹 (`0xFE22`) */
#define APP_OD_PROFILE_OBJECT_COUNT  (12U)           /**< `DEMO_od_profile.json` 业务对象条目总数 */

#endif /* DEMO_OD_SCHEMA_H */
/* =========================================================
 * End of File: demo_od_schema.h
 * ========================================================= */
