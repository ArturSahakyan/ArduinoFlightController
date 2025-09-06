#ifndef FLIGHTMATH_H
#define FLIGHTMATH_H

class FlightMath {
  public:
    static float invSqrt(float x) {
      return 1.0f / sqrtf(x);
    }

    static float clamp(float v, float lo, float hi) {
      return (v < lo) ? lo : (v > hi) ? hi : v;
    }
};

#endif // FLIGHTMATH_H