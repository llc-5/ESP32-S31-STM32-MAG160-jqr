/* ============================================================================
 * guard.c/.h —— 过热保护：阈值判定 + 断电锁定 + 热像快照 + 云端 AI 对比
 *
 * 流程（每次被测板上电 = 继电器闭合）：
 *   1. 继电器闭合瞬间抓一张热像基准图（base.png）存 TF/SPIFFS
 *   2. 持续测温：
 *        >= 报警阈值(默认 70.0℃) 持续 warn_ms(默认 3000ms) → 触发报警档
 *        >= 损坏阈值(默认 90.0℃) 连续 cut_n(默认 2) 帧   → 触发损坏档
 *   3. 触发后：立刻断继电器（本地，先断）→ 锁定（存 NVS）→
 *        后台保存当前热像图(now.png) + 把 基准图+当前图+温度 送 deepseek-flash 对比
 *        → 成功：用 AI 生成的报警文案 TTS 播报；失败/断网：播本地预置语音「温度异常，已断电」
 *        → AI 对比结果补发：失败每 15s 重试，成功后写进事件供网页/小程序读取
 *   4. 人工解除锁定（网页按钮 / 后续按键）→ 播报「是否上电」→ 语音说「上电」才能再次闭合
 *
 * 存储：外接 SPI SD 卡（CS=44 SCK=40 MOSI=42 MISO=39，J2-18~21）挂到 /sd；
 *       未插卡时自动回退 SPIFFS 的 /spiffs/guard/（掉电重启后仍可读）。
 * ========================================================================== */
#ifndef __GUARD_H
#define __GUARD_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化：读 NVS 配置/锁定标志、挂载 SPI SD、分配 PSRAM 缓冲。放在 cmd_link_init 之后调用 */
esp_err_t guard_init(void);

/* 启动后台任务（保存图片、AI 对比、重试）。放在 guard_init 之后 */
esp_err_t guard_start(void);

/* 热像每帧回调（thermal 任务里调）：保留最近一帧并做阈值判定 */
void guard_on_frame(const uint8_t *idx, uint16_t w, uint16_t h,
                    int32_t tmax_mc, int32_t tmin_mc, float fps);

/* 继电器控制（所有入口都走这里，锁定态拒绝闭合）：返回 true=执行成功 */
bool guard_set_relay(bool on);

/* 语音「上电」入口：0=成功 1=已锁定被拒 2=命令链路失败 */
int  guard_power_on(void);

bool guard_relay_on(void);
bool guard_locked(void);

/* 人工解除锁定（网页按钮/按键）：清锁定标志，并让喇叭播「是否上电」 */
void guard_reset(void);

/* 阈值配置（单位 0.1℃；warn_ms 毫秒；cut_n 连续帧数） */
void guard_get_cfg(int *thr_warn, int *thr_cut, int *warn_ms, int *cut_n);
bool guard_set_cfg(int thr_warn, int thr_cut, int warn_ms, int cut_n);

/* 网页/小程序用：最近事件 JSON 与图片文件路径 */
size_t guard_event_json(char *out, size_t cap);
const char *guard_img_path(bool base_img);

#ifdef __cplusplus
}
#endif

#endif /* __GUARD_H */