#include "dequantize_row.h"
#include <algorithm>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>

int main() {
  std::mt19937 generator(20261108);
  std::uniform_int_distribution<int32_t> distribution(
      std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max());
  std::vector<int32_t> source(10003);
  for (auto& value : source) value = distribution(generator);
  source[0] = std::numeric_limits<int32_t>::min();
  source[1] = std::numeric_limits<int32_t>::max(); source[2] = 0;
  std::vector<float> result(source.size());
  for (int32_t zero : {0, -17, std::numeric_limits<int32_t>::min(),
                       std::numeric_limits<int32_t>::max()}) {
    for (float scale : {0.000001f, 0.25f, 1.0f, 17.0f,
                        std::numeric_limits<float>::max()}) {
      const bool finite = j6m_dequantize_s32_row(source.data(), result.data(), source.size(), zero, scale);
      bool reference_finite = true;
      for (size_t i = 0; i < source.size(); ++i) {
        const float reference = static_cast<float>(static_cast<double>(source[i]) - zero) * scale;
        if (result[i] != reference) return 1;
        reference_finite &= std::isfinite(reference);
      }
      if (finite != reference_finite) return 2;
    }
  }
  std::puts("S32 row: 200060 exact scalar comparisons, integer extremes and overflow detection passed");
}
