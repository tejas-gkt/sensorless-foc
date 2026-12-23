/* Transforms and fast trigonometry in single precision. Angles in radians. */
#ifndef FOC_MATH_H
#define FOC_MATH_H
#include <math.h>
#include <stdbool.h>

#define PI_F 3.14159265f
#define SQRT3_F 1.73205081f
typedef struct { float a, b; } vec2; /* alpha and beta, or d and q */

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
static inline float signf(float x) { return x < 0.0f ? -1.0f : 1.0f; }
static inline float sq(float x) { return x * x; }
static inline float mag(vec2 v) { return sqrtf(v.a * v.a + v.b * v.b); }
/* To [-pi, pi). The argument may be off by a few turns at most. */
static inline float wrap(float x)
{
    while (x >= PI_F) x -= 2.0f * PI_F;
    while (x < -PI_F) x += 2.0f * PI_F;
    return x;
}
/* Sine for |x| <= pi, error below 5e-7: folded to a quarter turn, then Taylor. */
static inline float fast_sin(float x)
{
    if (x > 0.5f * PI_F) x = PI_F - x;
    else if (x < -0.5f * PI_F) x = -PI_F - x;
    const float y = x * x;
    return x * (1.0f + y * (-1.6666667e-1f + y * (8.3333310e-3f + y * (-1.9840874e-4f + y * 2.7525562e-6f - y * y * 2.3889859e-8f))));
}
static inline vec2 cos_sin(float x) /* .a = cosine, .b = sine; |x| <= pi */
{
    return (vec2){fast_sin(wrap(x + 0.5f * PI_F)), fast_sin(x)};
}
/* Error below 5e-6 rad. */
static inline float fast_atan2(float y, float x)
{
    const float ax = fabsf(x), ay = fabsf(y), big = ax > ay ? ax : ay;
    if (!(big > 0.0f)) return 0.0f;
    const float t = (ax > ay ? ay : ax) / big, s = t * t;
    float r = t * (0.99997726f + s * (-0.33262347f + s * (0.19354346f + s * (-0.11643287f + s * (0.05265332f - s * 0.01172120f)))));
    if (ay > ax) r = 0.5f * PI_F - r;
    if (x < 0.0f) r = PI_F - r;
    return y < 0.0f ? -r : r;
}
/* Three phases to alpha and beta, amplitude kept. A common offset cancels. */
static inline vec2 clarke(float a, float b, float c)
{
    return (vec2){(2.0f * a - b - c) / 3.0f, (b - c) / SQRT3_F};
}
static inline vec2 park(vec2 v, vec2 cs) { return (vec2){v.a * cs.a + v.b * cs.b, v.b * cs.a - v.a * cs.b}; }
static inline vec2 unpark(vec2 v, vec2 cs) { return (vec2){v.a * cs.a - v.b * cs.b, v.a * cs.b + v.b * cs.a}; }
#endif
