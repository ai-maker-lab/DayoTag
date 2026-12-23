/*
 * micband_vad2 —— RNNoise 二级 VAD。
 * 角色:一级 WebRTC VAD(常开,免费)负责"疑似有声"开门;本模块只在两个
 * 短窗口跑(开门确认 1s + 连续开门每 20s 复核 1s),日均算力摊销≈0,
 * 专杀一级的两类误判:瞬态噪声骗开门、持续噪声(风扇)让门永不关。
 * 输入 20ms@16k(320 样本),内部 ×3 线性插值到 48k 喂 RNNoise(仅分析,
 * 录音本体永不经过重采样)。
 */
#ifndef MICBAND_VAD2_H
#define MICBAND_VAD2_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 创建 RNNoise 状态(内嵌模型)。失败返回 false → 调用方退化为纯一级(fail-open)。 */
bool micband_vad2_setup(void);
void micband_vad2_reset(void);

/* 喂 20ms@16k,返回本窗 VAD 概率最大值(0..1);未初始化返回 -1。仅录音 worker 上下文调用。 */
float micband_vad2_feed_20ms(const int16_t *pcm320);

#ifdef __cplusplus
}
#endif

#endif /* MICBAND_VAD2_H */
