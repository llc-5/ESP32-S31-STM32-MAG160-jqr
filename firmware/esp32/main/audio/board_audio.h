/* ============================================================================
 * 板载音频：ES8311 编解码 + NS4150B 功放 + 板载麦克风
 *
 * 引脚来自 ESP32-S31-Function-CoreBoard-1 原理图网络名（J2 上没有引出，
 * 属于板内固定连接，接摄像头不会与这些脚冲突）：
 *   I2C  SCL=GPIO50  SDA=GPIO51
 *   I2S  MCLK=GPIO52 BCLK=GPIO53 WS=GPIO55
 *        麦克风数据(ASDOUT, codec→ESP)=GPIO54
 *        放音数据(DSDIN,  ESP→codec)=GPIO56
 *   PA   PA_CTRL=GPIO57（NS4150B 使能，高有效）
 *
 * 本文件先只做自检：I2C 扫描 → 打开 codec → 放 1kHz 音 → 录 2s 算 RMS。
 * 目的：确认引脚映射正确、能听能说，再往上叠唤醒词与命令词。
 * ========================================================================== */

#ifndef BOARD_AUDIO_H
#define BOARD_AUDIO_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 自检结果，供串口日志与网页进度上报 */
typedef struct {
    bool i2c_bus_ok;      /* I2C 总线创建成功 */
    bool codec_found;     /* 0x18 应答 */
    bool open_ok;         /* codec 打开成功 */
    bool play_ok;         /* 放音调用返回成功 */
    bool rec_ok;          /* 录音调用返回成功 */
    int  rec_rms_l;       /* 左声道 RMS（16bit 满量程 32768） */
    int  rec_rms_r;       /* 右声道 RMS */
    int  rec_peak;        /* 峰值绝对值 */
    int  i2c_devices;     /* 扫描到的 I2C 器件数 */
    uint8_t i2c_addr[8];  /* 扫描到的地址 */
} ba_selftest_t;

esp_err_t ba_init(void);
bool ba_ready(void);
const ba_selftest_t *ba_run_selftest(void);
esp_err_t ba_play_pcm(const int16_t *stereo, int frames);
esp_err_t ba_play_tone(int freq_hz, int ms, int amp);
esp_err_t ba_record(int16_t *stereo, int frames);
esp_err_t ba_record_mono(int16_t *mono, int frames);
esp_err_t ba_tx_silence(int frames);
/* 接收环形缓冲里还积压多少帧（单声道帧数）。联网识别时用来判断要不要清积压 */
int ba_rx_backlog(void);
/* 启动常驻送静音任务：持续锁住 I2S 时钟，消除录音里的随机空帧 */
esp_err_t ba_start_keepalive(void);
/* 暂停/恢复送静音（麦克风直通喇叭试听时用，避免零块夹进人声） */
void ba_keepalive_pause(bool pause);

/* 播报：把立体声 PCM 塞进内部队列，由送静音任务顺序写入 I2S（避免跨任务并发写卡死）。
 * 队列满返回 ESP_ERR_NO_MEM，调用方稍后重试；ba_play_busy() 为 false 表示已放完。 */
esp_err_t ba_play_push(const int16_t *stereo, int frames);
bool ba_play_busy(void);
/* 播报：把立体声 PCM 交给送静音任务顺序写入 I2S（单写者，节奏=实时）。
 * 调用方需保证 stereo 在 ba_play_busy() 变 false 之前一直有效。 */
esp_err_t ba_play_start(const int16_t *stereo, int frames);
/* 诊断：读功放使能脚(PA_CTRL)的实际电平，1=已使能、0=功放没开（喇叭必然没声） */
int ba_pa_level(void);
/* 手动设置功放使能脚（诊断用：判断能不能拉高、是不是低有效） */
esp_err_t ba_pa_set(int level);
/* 读 ES8311 寄存器（诊断：0x31 的 bit5 是 DAC 静音，0x32 是 DAC 数字音量） */
esp_err_t ba_codec_reg(uint8_t reg, uint8_t *val);
/* 走 codec 设备路径同步放音（esp_codec_dev_write，会阻塞到数据进 DMA） */
esp_err_t ba_play_codec(const int16_t *stereo, int frames);
/* 设置 DAC 输出音量（0~100），返回底层错误码 */
esp_err_t ba_set_volume(int vol);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_AUDIO_H */
