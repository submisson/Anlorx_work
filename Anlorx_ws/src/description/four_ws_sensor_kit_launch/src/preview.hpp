#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>

namespace mid360 {
// Only for the packed, single-row result of set_output_layout. Copy complete
// records so the preview has identical fields, frame and acquisition time.
template<class Cloud>
void make_preview(const Cloud &src, Cloud &dst, uint32_t limit) {
  if (!limit || src.height != 1 || !src.point_step ||
      uint64_t(src.width)*src.point_step != src.data.size() || src.row_step != src.data.size())
    throw std::invalid_argument("Invalid packed cloud or preview limit");
  dst.header=src.header;
  dst.height=1;
  dst.width=std::min(src.width,limit);
  dst.fields=src.fields;
  dst.is_bigendian=src.is_bigendian;
  dst.is_dense=src.is_dense;
  dst.point_step=src.point_step;
  dst.row_step=dst.width*dst.point_step;
  dst.data.resize(dst.row_step);
  for (uint32_t i=0; i<dst.width; ++i) {
    const auto index=uint64_t(i)*src.width/dst.width;
    std::memcpy(dst.data.data()+size_t(i)*dst.point_step,
                src.data.data()+index*src.point_step,src.point_step);
  }
}
}  // namespace mid360
