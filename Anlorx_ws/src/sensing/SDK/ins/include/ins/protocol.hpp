#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <stdexcept>
namespace ins_protocol {
  constexpr uint8_t FRAME_HEAD_0 = 0xBD;
  constexpr uint8_t FRAME_HEAD_1 = 0xDB;
  constexpr uint8_t FRAME_HEAD_2 = 0x0B;
  constexpr std::size_t BASE_FRAME_LEN = 58; // 0..57, byte 57 is XOR checksum.
  constexpr std::size_t WEEK_FRAME_LEN = 63; // 0..62, byte 62 is XOR checksum including GPS week.
  constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
  constexpr double STANDARD_GRAVITY = 9.80665;
  constexpr double GPS_UNIX_EPOCH_OFFSET = 315964800.0; // 1980-01-06 - 1970-01-01.
  constexpr double SECONDS_PER_GPS_WEEK = 604800.0;

  inline uint8_t u8(const std::string &data, std::size_t offset)
  {
    return static_cast<uint8_t>(data[offset]);
  }

  inline int16_t le_i16(const std::string &data, std::size_t offset)
  {
    const uint16_t raw = static_cast<uint16_t>(u8(data, offset)) |
                         (static_cast<uint16_t>(u8(data, offset + 1)) << 8);
    return static_cast<int16_t>(raw);
  }

  inline uint32_t le_u32(const std::string &data, std::size_t offset)
  {
    return static_cast<uint32_t>(u8(data, offset)) |
           (static_cast<uint32_t>(u8(data, offset + 1)) << 8) |
           (static_cast<uint32_t>(u8(data, offset + 2)) << 16) |
           (static_cast<uint32_t>(u8(data, offset + 3)) << 24);
  }

  inline int32_t le_i32(const std::string &data, std::size_t offset)
  {
    return static_cast<int32_t>(le_u32(data, offset));
  }

  inline bool checkXor(const std::string &data, std::size_t frame_len)
  {
    if (data.size() < frame_len || frame_len < 2)
    {
      return false;
    }

    uint8_t checksum = 0;
    for (std::size_t i = 0; i < frame_len - 1; ++i)
    {
      checksum ^= u8(data, i);
    }
    return checksum == u8(data, frame_len - 1);
  }

  inline bool isHeaderAtFront(const std::string &data)
  {
    return data.size() >= 3 &&
           u8(data, 0) == FRAME_HEAD_0 &&
           u8(data, 1) == FRAME_HEAD_1 &&
           u8(data, 2) == FRAME_HEAD_2;
  }

  inline void eraseUntilNextHeader(std::string &data)
  {
    while (data.size() >= 3 && !isHeaderAtFront(data))
    {
      data.erase(0, 1);
    }
  }

  struct AsensingState
  {
    double gps_week_number = std::numeric_limits<double>::quiet_NaN();
    double sec_of_week = std::numeric_limits<double>::quiet_NaN();

    float latitude_std = std::numeric_limits<float>::quiet_NaN();
    float longitude_std = std::numeric_limits<float>::quiet_NaN();
    float altitude_std = std::numeric_limits<float>::quiet_NaN();

    float north_velocity_std = std::numeric_limits<float>::quiet_NaN();
    float east_velocity_std = std::numeric_limits<float>::quiet_NaN();
    float ground_velocity_std = std::numeric_limits<float>::quiet_NaN();

    float roll_std = std::numeric_limits<float>::quiet_NaN();
    float pitch_std = std::numeric_limits<float>::quiet_NaN();
    float azimuth_std = std::numeric_limits<float>::quiet_NaN();

    float temperature = std::numeric_limits<float>::quiet_NaN();
    uint32_t wheel_speed_status = 0;
    uint32_t position_type = 0;
    uint32_t heading_type = 0;
    uint32_t numsv = 0;
  };

  struct AsensingFrame
  {
    double latitude = 0.0;
    double longitude = 0.0;
    double altitude = 0.0;

    double north_velocity = 0.0;
    double east_velocity = 0.0;
    double down_velocity = 0.0;
    double ground_speed = 0.0;

    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_deg = 0.0;

    double gyro_x_deg_s = 0.0;
    double gyro_y_deg_s = 0.0;
    double gyro_z_deg_s = 0.0;

    double acc_x_g = 0.0;
    double acc_y_g = 0.0;
    double acc_z_g = 0.0;

    uint32_t ins_status = 0;
  };

  inline float decodeExpStd(float raw)
  {
    return std::exp(raw / 100.0f);
  }

  inline bool validStd(float value)
  {
    return std::isfinite(value) && value > 0.0f;
  }

  inline AsensingFrame parseBaseFrame(const std::string &input, AsensingState &state)
  {
    AsensingFrame frame;

    frame.roll_deg = static_cast<double>(le_i16(input, 3)) * 360.0 / 32768.0;
    frame.pitch_deg = static_cast<double>(le_i16(input, 5)) * 360.0 / 32768.0;
    frame.yaw_deg = static_cast<double>(le_i16(input, 7)) * 360.0 / 32768.0;

    frame.gyro_x_deg_s = static_cast<double>(le_i16(input, 9)) * 300.0 / 32768.0;
    frame.gyro_y_deg_s = static_cast<double>(le_i16(input, 11)) * 300.0 / 32768.0;
    frame.gyro_z_deg_s = static_cast<double>(le_i16(input, 13)) * 300.0 / 32768.0;

    frame.acc_x_g = static_cast<double>(le_i16(input, 15)) * 12.0 / 32768.0;
    frame.acc_y_g = static_cast<double>(le_i16(input, 17)) * 12.0 / 32768.0;
    frame.acc_z_g = static_cast<double>(le_i16(input, 19)) * 12.0 / 32768.0;

    frame.latitude = static_cast<double>(le_i32(input, 21)) * 1e-7;
    frame.longitude = static_cast<double>(le_i32(input, 25)) * 1e-7;
    frame.altitude = static_cast<double>(le_i32(input, 29)) * 1e-3;

    frame.north_velocity = static_cast<double>(le_i16(input, 33)) * 100.0 / 32768.0;
    frame.east_velocity = static_cast<double>(le_i16(input, 35)) * 100.0 / 32768.0;
    frame.down_velocity = static_cast<double>(le_i16(input, 37)) * 100.0 / 32768.0;
    frame.ground_speed = std::hypot(frame.north_velocity, frame.east_velocity);

    frame.ins_status = static_cast<uint32_t>(u8(input, 39) & 0x0F);

    const uint8_t pdata_type = u8(input, 56);
    const float data1 = static_cast<float>(le_i16(input, 46));
    const float data2 = static_cast<float>(le_i16(input, 48));
    const float data3 = static_cast<float>(le_i16(input, 50));

    switch (pdata_type)
    {
    case 0:
      state.latitude_std = decodeExpStd(data1);
      state.longitude_std = decodeExpStd(data2);
      state.altitude_std = decodeExpStd(data3);
      break;
    case 1:
      state.north_velocity_std = decodeExpStd(data1);
      state.east_velocity_std = decodeExpStd(data2);
      state.ground_velocity_std = decodeExpStd(data3);
      break;
    case 2:
      state.roll_std = decodeExpStd(data1);
      state.pitch_std = decodeExpStd(data2);
      state.azimuth_std = decodeExpStd(data3);
      break;
    case 22:
      state.temperature = data1 * 200.0f / 32768.0f;
      break;
    case 32:
      state.position_type = static_cast<uint32_t>(std::max(0, static_cast<int>(data1)));
      state.numsv = static_cast<uint32_t>(std::max(0, static_cast<int>(data2)));
      state.heading_type = static_cast<uint32_t>(std::max(0, static_cast<int>(data3)));
      break;
    case 33:
      state.wheel_speed_status = static_cast<uint32_t>(std::max(0, static_cast<int>(data2)));
      break;
    default:
      break;
    }

    // Protocol comment in the original driver: raw value * 0.25 is GPS milliseconds of week.
    // Convert it to seconds because ASENSING.msg names the field sec_of_week and ROS time needs seconds.
    state.sec_of_week = static_cast<double>(le_u32(input, 52)) * 0.25e-3;

    return frame;
  }

  inline void parseGpsWeekIfPresent(const std::string &input, AsensingState &state, bool has_week_extension)
  {
    if (!has_week_extension)
    {
      return;
    }

    state.gps_week_number = static_cast<double>(le_u32(input, 58));
  }


  // Fixed modes avoid ambiguity when the optional 4-byte week and XOR resemble a new frame.
  enum class FrameMode { Auto, Base58, Week63 };
  inline FrameMode frameMode(const std::string &mode) {
    if (mode == "auto") return FrameMode::Auto;
    if (mode == "58") return FrameMode::Base58;
    if (mode == "63") return FrameMode::Week63;
    throw std::invalid_argument("frame_mode must be auto, 58 or 63");
  }
  class Parser {
  public:
    explicit Parser(FrameMode mode = FrameMode::Auto): mode_(mode) {}
    AsensingState state;
    uint64_t frames = 0, checksum_errors = 0, discarded_bytes = 0;
    void reset() { input_.clear(); state = AsensingState{}; }
    void append(const std::string &bytes) { input_ += bytes; }
    bool next(AsensingFrame &frame, bool idle = false) {
      static const std::string head("\xBD\xDB\x0B", 3);
      for (;;) {
        auto p = input_.find(head);
        if (p == std::string::npos) {
          // Preserve a partial header at the end across reads.
          std::size_t keep = 0;
          if (input_.size() >= 2 && input_.compare(input_.size()-2,2,head,0,2)==0) keep=2;
          else if (!input_.empty() && input_.back()==head[0]) keep=1;
          discarded_bytes += input_.size()-keep;
          input_.erase(0,input_.size()-keep);
          return false;
        }
        discarded_bytes += p; input_.erase(0,p);
        if (input_.size() < BASE_FRAME_LEN) return false;
        if (!checkXor(input_,BASE_FRAME_LEN)) {
          ++checksum_errors; ++discarded_bytes; input_.erase(0,1); continue;
        }
        std::size_t len = BASE_FRAME_LEN;
        if (mode_ == FrameMode::Week63) {
          if (input_.size() < WEEK_FRAME_LEN) return false;
          if (!checkXor(input_,WEEK_FRAME_LEN)) {
            ++checksum_errors; ++discarded_bytes; input_.erase(0,1); continue;
          }
          len = WEEK_FRAME_LEN;
        } else if (mode_ == FrameMode::Auto) {
          // A confirmed next base header takes precedence over a coincidental XOR63.
          if (input_.size() >= BASE_FRAME_LEN+3 && input_.compare(BASE_FRAME_LEN,3,head)==0) {
            len = BASE_FRAME_LEN;
          } else if (input_.size() >= WEEK_FRAME_LEN) {
            if (checkXor(input_,WEEK_FRAME_LEN)) len = WEEK_FRAME_LEN;
          } else if (!idle) return false;
        }
        frame = parseBaseFrame(input_,state);
        parseGpsWeekIfPresent(input_,state,len==WEEK_FRAME_LEN);
        input_.erase(0,len); ++frames; return true;
      }
    }
  private:
    FrameMode mode_;
    std::string input_;
  };
} // namespace ins_protocol
