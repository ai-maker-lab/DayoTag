/* micband_vad2 —— RNNoise 二级 VAD 胶水(见 micband_vad2.h)。 */
#include "micband_vad2.h"

#include "micband_denoise_api.h"

#include <rtthread.h>

#define VAD2_IN_SAMPLES_16K 320   /* 20ms @16k */
#define VAD2_FRAME_48K 480        /* RNNoise 固定帧:10ms @48k */

static DenoiseState *g_vad2_state = RT_NULL;
static int16_t g_vad2_prev_sample = 0;  /* ×3 插值的跨帧连续性 */
/* 单线程专用静态缓冲(唯一调用方=mbvad2 线程),避免 6KB 级栈压力 */
static float g_vad2_in48[VAD2_IN_SAMPLES_16K * 3];
static float g_vad2_out48[VAD2_FRAME_48K];

bool micband_vad2_setup(void) {
  if (g_vad2_state) return true;
  g_vad2_state = rnnoise_create(RT_NULL);  /* NULL = 内置模型 */
  if (!g_vad2_state) {
    rt_kprintf("[micband] vad2 rnnoise create failed; stage-2 disabled\n");
    return false;
  }
  rt_kprintf("[micband] vad2 rnnoise ready (frame=10ms@48k, upsample 16k x3)\n");
  return true;
}

void micband_vad2_reset(void) {
  if (g_vad2_state) rnnoise_destroy(g_vad2_state);
  g_vad2_state = RT_NULL;
  g_vad2_prev_sample = 0;
}

float micband_vad2_feed_20ms(const int16_t *pcm320) {
  if (!g_vad2_state || !pcm320) return -1.0f;

  /* 16k→48k 线性插值 ×3(仅分析用;RNNoise 期望 int16 量程的 float) */
  int16_t prev = g_vad2_prev_sample;
  for (int i = 0; i < VAD2_IN_SAMPLES_16K; ++i) {
    const int16_t cur = pcm320[i];
    const float a = (float)prev;
    const float d = (float)cur - a;
    g_vad2_in48[i * 3 + 0] = a + d * (1.0f / 3.0f);
    g_vad2_in48[i * 3 + 1] = a + d * (2.0f / 3.0f);
    g_vad2_in48[i * 3 + 2] = (float)cur;
    prev = cur;
  }
  g_vad2_prev_sample = prev;

  /* 20ms@48k = 两个 RNNoise 帧,取概率最大值(宁可多信一分,少误杀) */
  float prob = 0.0f;
  for (int f = 0; f < 2; ++f) {
    const float p = rnnoise_process_frame(g_vad2_state,
                                          g_vad2_out48,
                                          g_vad2_in48 + f * VAD2_FRAME_48K);
    if (p > prob) prob = p;
  }
  return prob;
}
