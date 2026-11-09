#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

// Integer subtraction is exact before the F32 rounding used by the DNN API.
// Split the finite check from the arithmetic so compilers can vectorize both.
inline bool j6m_dequantize_s32_row(const int32_t* source, float* target,
                                 size_t count, int32_t zero, float scale) {
  for (size_t i = 0; i < count; ++i)
    target[i] = static_cast<float>(static_cast<int64_t>(source[i]) - zero) * scale;
  bool finite = true;
  for (size_t i = 0; i < count; ++i) finite &= std::isfinite(target[i]);
  return finite;
}
