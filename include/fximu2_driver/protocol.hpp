// protocol.hpp - FXIMU2 USB packets and parameter table. Must match the firmware:
// fximu2_firmware/src/packet.h and src/params.h.
#ifndef FXIMU2_DRIVER_PROTOCOL_HPP_
#define FXIMU2_DRIVER_PROTOCOL_HPP_

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

namespace fximu2_driver
{

constexpr size_t PACKET = 64;
constexpr uint8_t DATA_PREFIX = '$';
constexpr uint8_t PARAM_PREFIX = 'P';
constexpr uint8_t REPLY_PREFIX = 'R';
constexpr uint8_t POSTFIX = '\n';

constexpr uint8_t TYPE_SYSCTL = 0x03;
constexpr uint8_t TYPE_PARAM_WRITE = 0x04;
constexpr uint8_t TYPE_PARAM_READ = 0x05;

constexpr uint8_t SYSCTL_RESET = 0x01;
constexpr uint8_t SYSCTL_SOFTRESET = 0x02;
constexpr uint8_t SYSCTL_CALIBRATE = 0x03;
constexpr uint8_t SYSCTL_CAL_DEFAULTS = 0x98;        // calibration to defaults, needs CAL_KEY
constexpr uint32_t SYSCTL_CAL_KEY = 0x214C4143u;     // value bytes, LE: 'C' 'A' 'L' '!'
constexpr uint8_t SYSCTL_FACTORY_DEFAULTS = 0x99;    // settings only, calibration kept

constexpr uint8_t STATUS_CODE = 0x01;
constexpr uint8_t STATUS_EEPROM_WRITE = 0x10;
constexpr uint8_t STATUS_SOFT_RESTART = 0x20;
constexpr uint8_t STATUS_HARD_RESTART = 0x40;
constexpr uint8_t STATUS_EEPROM_INIT = 0x80;

constexpr uint8_t CODE_SENSOR_RESTART = 0x01;
constexpr uint8_t CODE_CAL_MOVING = 0x03;
constexpr uint8_t CODE_PARAM_ERROR = 0x09;
constexpr uint8_t CODE_ID_FAILED = 0x0A;
constexpr uint8_t CODE_I2C_ERROR = 0x0B;
constexpr uint8_t CODE_SAMPLE_MISSED = 0x0D;
constexpr uint8_t CODE_CAL_OK = 0x0E;           // gyro offsets and level saved
constexpr uint8_t CODE_CAL_NOT_LEVEL = 0x0F;    // gyro offsets saved; over 10 deg from level, mount unchanged
constexpr uint8_t CODE_LEVEL_SESSION = 0x10;    // auto_level: level and gyro offsets until power off
constexpr uint8_t CODE_LEVEL_SKIPPED = 0x11;    // auto_level: not steady in 20 s or not level, stored mount

enum class PType : uint8_t { UINT8 = 0, UINT16 = 1, INT16 = 2, FLOAT = 3, BOOL = 4 };

// reply results
constexpr uint8_t RESULT_STORED = 0, RESULT_UNCHANGED = 1, RESULT_REJECTED = 2,
                  RESULT_UNKNOWN = 3, RESULT_EEPROM_ERROR = 4;

inline const char * result_name(uint8_t r)
{
  switch (r) {
    case RESULT_STORED: return "stored";
    case RESULT_UNCHANGED: return "unchanged";
    case RESULT_REJECTED: return "rejected (out of range)";
    case RESULT_UNKNOWN: return "unknown parameter";
    case RESULT_EEPROM_ERROR: return "in effect, EEPROM write failed";
    default: return "?";
  }
}

struct ParamDef
{
  const char * name;
  PType type;
  uint8_t index;
  bool sensor;      // needs a sensor restart
  bool calibration; // owned by the board: never pushed from yaml
};

// clang-format off
constexpr ParamDef PARAMS[] = {
  {"gyro_fsr",           PType::UINT8,   0, true,  false},
  {"accel_fsr",          PType::UINT8,   1, true,  false},
  {"output_div",         PType::UINT8,   2, false, false},
  {"gyro_bw",            PType::UINT8,   3, true,  false},
  {"steady_samples",     PType::UINT8,   4, false, false},
  {"world_frame",        PType::UINT8,   5, false, false},
  {"sensor_rate_hz",     PType::UINT16,  0, true,  false},
  {"accel_rate_hz",      PType::UINT16,  1, true,  false},
  {"gyro_axis_x",        PType::INT16,   0, false, false},
  {"gyro_axis_y",        PType::INT16,   1, false, false},
  {"gyro_axis_z",        PType::INT16,   2, false, false},
  {"accel_axis_x",       PType::INT16,   3, false, false},
  {"accel_axis_y",       PType::INT16,   4, false, false},
  {"accel_axis_z",       PType::INT16,   5, false, false},
  {"mag_axis_x",         PType::INT16,   6, false, false},
  {"mag_axis_y",         PType::INT16,   7, false, false},
  {"mag_axis_z",         PType::INT16,   8, false, false},
  {"gain_acc",           PType::FLOAT,   0, false, false},
  {"gain_mag",           PType::FLOAT,   1, false, false},
  {"gain_alpha",         PType::FLOAT,   2, false, false},
  {"bias_alpha",         PType::FLOAT,   3, false, false},
  {"bias_max",           PType::FLOAT,   4, false, false},
  {"steady_gyro",        PType::FLOAT,   5, false, false},
  {"steady_delta_gyro",  PType::FLOAT,   6, false, false},
  {"steady_delta_accel", PType::FLOAT,   7, false, false},
  {"calibration_time",   PType::FLOAT,   8, false, false},
  {"calibration_max_unsteady", PType::FLOAT, 9, false, false},
  {"gyro_offset_x",      PType::FLOAT,  10, false, true},
  {"gyro_offset_y",      PType::FLOAT,  11, false, true},
  {"gyro_offset_z",      PType::FLOAT,  12, false, true},
  {"accel_offset_x",     PType::FLOAT,  13, false, true},
  {"accel_offset_y",     PType::FLOAT,  14, false, true},
  {"accel_offset_z",     PType::FLOAT,  15, false, true},
  {"mag_bias_x",         PType::FLOAT,  16, false, true},
  {"mag_bias_y",         PType::FLOAT,  17, false, true},
  {"mag_bias_z",         PType::FLOAT,  18, false, true},
  {"mag_soft_xx",        PType::FLOAT,  19, false, true},
  {"mag_soft_xy",        PType::FLOAT,  20, false, true},
  {"mag_soft_xz",        PType::FLOAT,  21, false, true},
  {"mag_soft_yx",        PType::FLOAT,  22, false, true},
  {"mag_soft_yy",        PType::FLOAT,  23, false, true},
  {"mag_soft_yz",        PType::FLOAT,  24, false, true},
  {"mag_soft_zx",        PType::FLOAT,  25, false, true},
  {"mag_soft_zy",        PType::FLOAT,  26, false, true},
  {"mag_soft_zz",        PType::FLOAT,  27, false, true},
  {"accel_scale_x",      PType::FLOAT,  28, false, true},
  {"accel_scale_y",      PType::FLOAT,  29, false, true},
  {"accel_scale_z",      PType::FLOAT,  30, false, true},
  {"gyro_scale_x",       PType::FLOAT,  31, false, true},
  {"gyro_scale_y",       PType::FLOAT,  32, false, true},
  {"gyro_scale_z",       PType::FLOAT,  33, false, true},
  {"mount_roll",         PType::FLOAT,  34, false, true},
  {"mount_pitch",        PType::FLOAT,  35, false, true},
  {"mount_yaw",          PType::FLOAT,  36, false, true},
  {"adaptive_gain",      PType::BOOL,    0, false, false},
  {"bias_adaptive",      PType::BOOL,    1, false, false},
  {"use_mag",            PType::BOOL,    2, false, false},
  {"accel_low_noise",    PType::BOOL,    3, true,  false},
  {"mag_raw",            PType::BOOL,    4, false, false},
  {"accel_raw",          PType::BOOL,    5, false, false},
  {"auto_level",         PType::BOOL,    6, false, false},
  {"enable_mag",         PType::BOOL,    7, true,  false},
};
// clang-format on

static const uint8_t CRC_TABLE[256] = {
  0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15, 0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
  0x70, 0x77, 0x7E, 0x79, 0x6C, 0x6B, 0x62, 0x65, 0x48, 0x4F, 0x46, 0x41, 0x54, 0x53, 0x5A, 0x5D,
  0xE0, 0xE7, 0xEE, 0xE9, 0xFC, 0xFB, 0xF2, 0xF5, 0xD8, 0xDF, 0xD6, 0xD1, 0xC4, 0xC3, 0xCA, 0xCD,
  0x90, 0x97, 0x9E, 0x99, 0x8C, 0x8B, 0x82, 0x85, 0xA8, 0xAF, 0xA6, 0xA1, 0xB4, 0xB3, 0xBA, 0xBD,
  0xC7, 0xC0, 0xC9, 0xCE, 0xDB, 0xDC, 0xD5, 0xD2, 0xFF, 0xF8, 0xF1, 0xF6, 0xE3, 0xE4, 0xED, 0xEA,
  0xB7, 0xB0, 0xB9, 0xBE, 0xAB, 0xAC, 0xA5, 0xA2, 0x8F, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9D, 0x9A,
  0x27, 0x20, 0x29, 0x2E, 0x3B, 0x3C, 0x35, 0x32, 0x1F, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0D, 0x0A,
  0x57, 0x50, 0x59, 0x5E, 0x4B, 0x4C, 0x45, 0x42, 0x6F, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7D, 0x7A,
  0x89, 0x8E, 0x87, 0x80, 0x95, 0x92, 0x9B, 0x9C, 0xB1, 0xB6, 0xBF, 0xB8, 0xAD, 0xAA, 0xA3, 0xA4,
  0xF9, 0xFE, 0xF7, 0xF0, 0xE5, 0xE2, 0xEB, 0xEC, 0xC1, 0xC6, 0xCF, 0xC8, 0xDD, 0xDA, 0xD3, 0xD4,
  0x69, 0x6E, 0x67, 0x60, 0x75, 0x72, 0x7B, 0x7C, 0x51, 0x56, 0x5F, 0x58, 0x4D, 0x4A, 0x43, 0x44,
  0x19, 0x1E, 0x17, 0x10, 0x05, 0x02, 0x0B, 0x0C, 0x21, 0x26, 0x2F, 0x28, 0x3D, 0x3A, 0x33, 0x34,
  0x4E, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5C, 0x5B, 0x76, 0x71, 0x78, 0x7F, 0x6A, 0x6D, 0x64, 0x63,
  0x3E, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2C, 0x2B, 0x06, 0x01, 0x08, 0x0F, 0x1A, 0x1D, 0x14, 0x13,
  0xAE, 0xA9, 0xA0, 0xA7, 0xB2, 0xB5, 0xBC, 0xBB, 0x96, 0x91, 0x98, 0x9F, 0x8A, 0x8D, 0x84, 0x83,
  0xDE, 0xD9, 0xD0, 0xD7, 0xC2, 0xC5, 0xCC, 0xCB, 0xE6, 0xE1, 0xE8, 0xEF, 0xFA, 0xFD, 0xF4, 0xF3,
};

inline uint8_t crc8(const uint8_t * p, size_t n)
{
  uint8_t v = 0;
  for (size_t i = 0; i < n; i++) {
    v = CRC_TABLE[v ^ p[i]];
  }
  return v;
}

inline std::array<uint8_t, PACKET> host_packet(uint8_t type, uint8_t sub, uint8_t index, const uint8_t value[4])
{
  std::array<uint8_t, PACKET> p{};
  p[0] = PARAM_PREFIX;
  p[1] = type;
  p[2] = sub;
  p[3] = index;
  if (value) {
    std::memcpy(&p[5], value, 4);
  }
  p[PACKET - 2] = crc8(p.data(), 10);
  p[PACKET - 1] = POSTFIX;
  return p;
}

inline float f32(const uint8_t * p) { float f; std::memcpy(&f, p, 4); return f; }
inline uint32_t u32(const uint8_t * p) { uint32_t u; std::memcpy(&u, p, 4); return u; }
inline uint16_t u16(const uint8_t * p) { uint16_t u; std::memcpy(&u, p, 2); return u; }

}  // namespace fximu2_driver

#endif
