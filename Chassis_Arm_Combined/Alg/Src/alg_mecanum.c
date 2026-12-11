#include "alg_mecanum.h"

static float absf(float v)
{
    return (v >= 0.0f) ? v : -v;
}

void Mecanum_Calculate(float vx, float vy, float vw, float max_wheel_speed, Mecanum_Wheel_Speed_t *out)
{
    float lf = vx - vy + vw;
    float lb = vx + vy + vw;
    float rb = vx - vy - vw;
    float rf = vx + vy - vw;

    float max_val = absf(lf);
    if (absf(lb) > max_val) max_val = absf(lb);
    if (absf(rb) > max_val) max_val = absf(rb);
    if (absf(rf) > max_val) max_val = absf(rf);

    if (max_val > max_wheel_speed && max_val > 0.0f)
    {
        float scale = max_wheel_speed / max_val;
        lf *= scale;
        lb *= scale;
        rb *= scale;
        rf *= scale;
    }

    out->lf = lf;
    out->lb = lb;
    out->rb = rb;
    out->rf = rf;
}
