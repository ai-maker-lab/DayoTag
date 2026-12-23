#pragma once

#include <stddef.h>
#include <stdint.h>

namespace micband {

static constexpr int kSampleRate = 16000;
static constexpr int kDigitalGain = 2;
static constexpr int32_t kSoftLimitThreshold = 24576;
static constexpr int32_t kSoftLimitKnee = 8192;
// 录音 codec ADC 增益改在 micband_sf32_platform_port.c(MICBAND_MIC_CODEC_GAIN_DB,
// 覆写 SDK g_adc_volume):电平过低法证后 12→30dB,详见彼处注释。

struct RecordingGainResult {
  int16_t sample;
  bool limited;
};

// Quiet speech still receives the configured digital gain, but peaks above
// 2.5 dBFS enter a smooth compression knee instead of hard-clipping.
inline RecordingGainResult applyRecordingGain(int16_t input) {
  const int32_t boosted = static_cast<int32_t>(input) * kDigitalGain;
  const bool negative = boosted < 0;
  const int32_t magnitude = negative ? -boosted : boosted;
  if (magnitude <= kSoftLimitThreshold) {
    return {static_cast<int16_t>(boosted), false};
  }
  const int32_t over = magnitude - kSoftLimitThreshold;
  const int32_t headroom = 32767 - kSoftLimitThreshold;
  const int32_t compressed = kSoftLimitThreshold + static_cast<int32_t>(
      (static_cast<int64_t>(headroom) * over) / (over + kSoftLimitKnee));
  return {
      static_cast<int16_t>(negative ? -compressed : compressed),
      true,
  };
}

#ifndef MICBAND_BLE_PAYLOAD_MAX
#define MICBAND_BLE_PAYLOAD_MAX 244
#endif
static constexpr size_t kBlePayloadMax = MICBAND_BLE_PAYLOAD_MAX;

static constexpr const char *kBleDeviceName = "Micband";
static constexpr const char *kBleServiceUuid = "12345678-1234-5678-1234-56789abcdef0";
static constexpr const char *kBleNotifyUuid = "12345678-1234-5678-1234-56789abcdef1";
static constexpr const char *kBleControlUuid = "12345678-1234-5678-1234-56789abcdef2";

class Crc32 {
public:
  void init() {
    for (uint32_t i = 0; i < 256; i++) {
      uint32_t c = i;
      for (int b = 0; b < 8; b++) {
        c = (c >> 1) ^ (0xEDB88320 & (-(int32_t)(c & 1)));
      }
      table_[i] = c;
    }
  }

  uint32_t update(uint32_t crc, const uint8_t *data, size_t len) const {
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
      crc = (crc >> 8) ^ table_[(crc ^ data[i]) & 0xFF];
    }
    return ~crc;
  }

private:
  uint32_t table_[256] = {};
};

inline void writeLe16(uint8_t *out, size_t offset, uint16_t value) {
  out[offset + 0] = (uint8_t)(value & 0xFF);
  out[offset + 1] = (uint8_t)((value >> 8) & 0xFF);
}

inline void writeLe32(uint8_t *out, size_t offset, uint32_t value) {
  out[offset + 0] = (uint8_t)(value & 0xFF);
  out[offset + 1] = (uint8_t)((value >> 8) & 0xFF);
  out[offset + 2] = (uint8_t)((value >> 16) & 0xFF);
  out[offset + 3] = (uint8_t)((value >> 24) & 0xFF);
}

}  // namespace micband
