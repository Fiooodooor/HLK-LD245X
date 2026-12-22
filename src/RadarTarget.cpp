#include "RadarTarget.hpp"
#include "LD245X_Config.h"
#include <math.h>

namespace esphome::ld245x
{

int RadarTarget::setFromRawBytes(const uint8_t* bytes, uint8_t len, uint8_t id)
{
  if (!bytes || len < 8) return -2;

  this->id = id;
  this->x = decodeSignedMag(bytes[0], bytes[1]);
  this->y = decodeSignedMag(bytes[2], bytes[3]);
  this->v = decodeSignedMag(bytes[4], bytes[5]);
  this->snr = 0;
  this->directionByte = 0xFF;
  this->res = word(bytes[7], bytes[6]);

#if LD245X_USE_FAST_MATH
  const float distance = hypotf(x, y);
#else
  const float distance = sqrtf(static_cast<float>(x) * x + static_cast<float>(y) * y);
#endif
  d = distance >= INT16_MAX ? INT16_MAX : static_cast<int16_t>(roundf(distance));

  // Measure from the forward (+y) axis, with negative angles to the left.
  if (x == 0) {
    angle = y < 0 ? 180 : 0;
  } else {
#if LD245X_USE_FAST_MATH && LD245X_USE_INTEGER_MATH
    const int32_t ax = x < 0 ? -x : x;
    const int32_t ay = y < 0 ? -y : y;
    const int16_t acute = ax > ay ? 90 - 45 * ay / ax : 45 * ax / ay;
    angle = y < 0 ? 180 - acute : acute;
    if (x < 0) angle = -angle;
#else
    angle = static_cast<int16_t>(roundf(atan2f(x, y) * (180.0f / static_cast<float>(M_PI))));
#endif
  }

  this->valid = (this->res > 0) ? true : false;

  return 0;
}

int RadarTarget::setFromRaw5Bytes(const uint8_t* bytes, uint8_t len, uint8_t id)
{
  if (!bytes || len < 5) return -2;

  this->id = id;
  this->angle = static_cast<int16_t>(bytes[0] - 0x80);
  this->d = bytes[1];
  this->directionByte = bytes[2];
  this->v = bytes[3] * (directionByte == 0x00 ? 1 : -1);

  // Convert angle from degrees to radians for trig functions
  float angle_rad = this->angle * (static_cast<float>(M_PI) / 180.0f);
  this->x = static_cast<int16_t>(roundf(this->d * cosf(angle_rad)));
  this->y = static_cast<int16_t>(roundf(this->d * sinf(angle_rad)));

  this->res = 0;
  this->snr = bytes[4];
  this->valid = true;
  return 0;
}

int16_t RadarTarget::format(char* buffer, const uint16_t bufferLen, bool ignoreInvalid) const
{
  if (!buffer || !bufferLen) return -1;
  buffer[0] = '\0';
  if (ignoreInvalid && !isValid()) return 0;

  const int written = snprintf(buffer, bufferLen,
            "T:%d:x=%+d:y=%+d:v=%+d:d=%d:l=%d:valid=%d",
            this->id, this->x, this->y, this->v, this->d, this->angle, this->valid);
  if (written < 0 || static_cast<size_t>(written) >= bufferLen) {
    buffer[0] = '\0';
    return -1;
  }
  return static_cast<int16_t>(written);
}

String RadarTarget::format(bool ignoreInvalid) const
{
  char buffer[256] = {'\0'};
  format(buffer, sizeof(buffer), ignoreInvalid);
  return String(buffer);
}

String RadarTarget::toJson(bool ignoreInvalid) const
{
  char buffer[256] = {'\0'};
  int16_t charsCopied = toJson(buffer, sizeof(buffer), ignoreInvalid);
  if(charsCopied > 0) {
    return String(buffer);
  }
  return String("");
}

int16_t RadarTarget::toJson(char* buffer, const uint16_t bufferLen, bool ignoreInvalid) const
{
  if (!buffer || !bufferLen) return -1;
  buffer[0] = '\0';
  if (ignoreInvalid && !isValid()) return 0;

  const int written = snprintf(buffer, bufferLen,
     "{\"id\":%d,\"x\":%d,\"y\":%d,\"velocity\":%d,\"distance\":%d,"
      "\"angle\":%d,\"resolution\":%u,\"snr\":%d,\"valid\":%s}",
      this->id, this->x, this->y, this->v, this->d, this->angle,
      static_cast<unsigned>(this->res), this->snr, this->valid?"true":"false");
  if (written < 0 || static_cast<size_t>(written) >= bufferLen) {
    buffer[0] = '\0';
    return -1;
  }
  return static_cast<int16_t>(written);
}

int16_t RadarTarget::toJsonArray(const RadarTarget* targets, uint8_t targetsCount, char* buffer, const int16_t bufferLen, bool ignoreInvalid)
{
  if (!buffer || bufferLen <= 0) return -1;
  buffer[0] = '\0';
  if (bufferLen < 3 || (!targets && targetsCount)) return -1;

  size_t used = 1;
  const size_t capacity = static_cast<size_t>(bufferLen);
  buffer[0] = '[';
  for (uint8_t i = 0; i < targetsCount; ++i) {
    if (ignoreInvalid && !targets[i].isValid()) continue;
    if (used > 1) buffer[used++] = ',';
    // Reserve one byte for the closing bracket in addition to the terminator.
    const auto remaining = static_cast<uint16_t>(capacity - used - 1);
    const int written = targets[i].toJson(buffer + used, remaining, false);
    if (written <= 0) {
      buffer[0] = '\0';
      return -1;
    }
    used += written;
  }
  buffer[used++] = ']';
  buffer[used++] = '\0';
  return static_cast<int16_t>(used);
}

}
