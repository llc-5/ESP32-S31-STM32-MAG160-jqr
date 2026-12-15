# -*- coding: utf-8 -*-
"""把 Windows TTS 录好的 wav 生成 voice_prompt.c（16kHz/16bit/单声道 PCM C 数组）。

用法：
    python tools/gen_voice_prompt.py

素材清单在下方 PROMPTS 内维护；改文案后重新跑本脚本，voice_prompt.c 会被整体覆盖。
源 wav 由系统 TTS（System.Speech）录制，任意采样率/声道都会被归一到 16kHz 单声道。
"""
import os
import struct
import wave

SR = 16000
GAIN = 0.75
PAD = 800  # 前后各 50ms 静音（16k 下 800 样本）

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT_C = os.path.join(ROOT, "main", "audio", "voice_prompt.c")
OUT_H = os.path.join(ROOT, "main", "audio", "voice_prompt.h")

# (源 wav 路径, C 数组名, 中文说明)
PROMPTS = [
    (r"E:\MAG\prompt_cfg_done.wav",   "VOICE_CFG_DONE",     "配置完成咯"),
    (r"E:\MAG\prompt_good_morning.wav", "VOICE_GOOD_MORNING", "早上好"),
]


def read_mono(path):
    w = wave.open(path)
    nch, sw, fr, nf = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
    raw = w.readframes(nf)
    w.close()
    if sw != 2:
        raise SystemExit("源 wav 必须是 16bit: %s" % path)
    samples = struct.unpack("<%dh" % (len(raw) // 2), raw)
    if nch == 2:
        samples = [(samples[i] + samples[i + 1]) // 2 for i in range(0, len(samples), 2)]
    return samples, fr


def resample(src, src_sr):
    if src_sr == SR:
        return list(src)
    out_len = int(round(len(src) * SR / src_sr))
    if out_len <= 0:
        return []
    res = []
    for i in range(out_len):
        pos = i * src_sr / SR
        j = int(pos)
        frac = pos - j
        a = src[j] if j < len(src) else 0
        b = src[j + 1] if j + 1 < len(src) else a
        res.append(int(a + (b - a) * frac))
    return res


def to_array(src_wav, arr_name, desc):
    mono, fr = read_mono(src_wav)
    pcm = resample(mono, fr)
    pcm = [int(x * GAIN) for x in pcm]
    pcm = [max(-32768, min(32767, x)) for x in pcm]
    body = [0] * PAD + pcm + [0] * PAD
    lines = []
    lines.append("const int16_t %s[] = {" % arr_name)
    for i in range(0, len(body), 16):
        lines.append(",".join(str(body[i + k]) for k in range(min(16, len(body) - i))) + ",")
    lines.append("};")
    lines.append("")
    lines.append("const unsigned %s_SAMPLES = %d;" % (arr_name, len(body)))
    sec = "  # %s（%s，%d 样本 / %.2f 秒）" % (arr_name, desc, len(body), len(body) / SR)
    return sec, "\n".join(lines), len(body)


def main():
    decls = []
    defs = []
    secs = []
    for wav, name, desc in PROMPTS:
        sec, block, count = to_array(wav, name, desc)
        secs.append(sec)
        defs.append(block)
        decls.append("extern const int16_t %s[];" % name)
        decls.append("extern const unsigned %s_SAMPLES;   /* 单声道样本数 */" % name)

    c = []
    c.append("/* 自动生成，勿手改。")
    c.append(" * 素材：Windows TTS Kangkang，16kHz / 16bit / 单声道，增益 0.75，前后各 800 样本静音")
    for s in secs:
        c.append(" *" + s)
    c.append(" */")
    c.append("#include <stdint.h>")
    c.append('#include "voice_prompt.h"')
    c.append("")
    c.append("\n\n".join(defs))
    c.append("")
    with open(OUT_C, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(c))

    h = []
    h.append("/* 语音提示音（预生成 PCM，存 flash 常量区，不占 RAM）")
    h.append(" *")
    for s in secs:
        h.append(" *" + s)
    h.append(" */")
    h.append("")
    h.append("#ifndef VOICE_PROMPT_H")
    h.append("#define VOICE_PROMPT_H")
    h.append("")
    h.append("#include <stdint.h>")
    h.append("")
    h.append('#ifdef __cplusplus')
    h.append('extern "C" {')
    h.append('#endif')
    h.append("")
    h += decls
    h.append("")
    h.append('#ifdef __cplusplus')
    h.append("}")
    h.append('#endif')
    h.append("")
    h.append("#endif /* VOICE_PROMPT_H */")
    h.append("")
    with open(OUT_H, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(h))

    print("written:", OUT_C)
    print("written:", OUT_H)


if __name__ == "__main__":
    main()
