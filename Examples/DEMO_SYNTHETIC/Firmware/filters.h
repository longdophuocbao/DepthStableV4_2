#ifndef FILTERS_H
#define FILTERS_H

#include <Arduino.h>

struct LPF2ndOrder
{
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;

    void init(float fc, float fs)
    {
        computeCoeffs(fc, fs);
        x1 = x2 = y1 = y2 = 0.0f;
    }

    void reinit(float fc, float fs)
    {
        computeCoeffs(fc, fs);
    }

    void computeCoeffs(float fc, float fs)
    {
        float w0 = 2.0f * M_PI * fc / fs;
        float cosw0 = cosf(w0);
        float alpha = sinf(w0) / 1.4142f;
        float a0 = 1.0f + alpha;
        b0 = ((1.0f - cosw0) / 2.0f) / a0;
        b1 = (1.0f - cosw0) / a0;
        b2 = ((1.0f - cosw0) / 2.0f) / a0;
        a1 = (-2.0f * cosw0) / a0;
        a2 = (1.0f - alpha) / a0;
    }

    float update(float x)
    {
        float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
        x2 = x1;
        x1 = x;
        y2 = y1;
        y1 = y;
        return y;
    }
};

struct MedianFilter
{
    static const int N = 7;
    float buf[N];
    int idx;
    float last_out;
    float threshold;

    void init(float _threshold = 2.0f)
    {
        idx = 0;
        last_out = 0.0f;
        threshold = _threshold;
        for (int i = 0; i < N; i++)
            buf[i] = 0.0f;
    }

    float update(float x)
    {
        if (fabsf(x - last_out) > threshold)
            x = last_out + copysignf(threshold * 0.5f, x - last_out);

        buf[idx] = x;
        idx = (idx + 1) % N;

        float tmp[N];
        for (int i = 0; i < N; i++)
            tmp[i] = buf[i];
        for (int i = 1; i < N; i++)
        {
            float key = tmp[i];
            int j = i - 1;
            while (j >= 0 && tmp[j] > key)
            {
                tmp[j + 1] = tmp[j];
                j--;
            }
            tmp[j + 1] = key;
        }

        last_out = tmp[N / 2];
        return last_out;
    }
};

// struct ReferenceFilter
// {
//     float x1, x2;
//     float omega;
//     float zeta;

//     void init(float _omega, float _zeta)
//     {
//         omega = _omega;
//         zeta = _zeta;
//         x1 = x2 = 0.0f;
//     }

//     void reinit(float _omega, float _zeta)
//     {
//         omega = _omega;
//         zeta = _zeta;
//     }

//     struct FilterOutput
//     {
//         float val, dot, ddot;
//     };
    
//     FilterOutput update(float r, float dt)
//     {
//         float error = r - x1;
//         float x_ddot = (omega * omega) * error - (2.0f * zeta * omega) * x2;
//         x2 += x_ddot * dt;
//         x1 += x2 * dt;
//         return {x1, x2, x_ddot};
//     }
// };


struct ReferenceFilter
{
    float x1, x2;
    float omega;
    float zeta;

    float vmax;
    float amax;

    void init(float _omega,
              float _zeta,
              float _vmax = 8.0f,
              float _amax = 20.0f)
    {
        omega = _omega;
        zeta  = _zeta;

        vmax = _vmax;
        amax = _amax;

        x1 = 0.0f;
        x2 = 0.0f;
    }

    void reinit(float _omega,
                float _zeta,
                float _vmax = 8.0f,
                float _amax = 20.0f)
    {
        omega = _omega;
        zeta  = _zeta;

        vmax = _vmax;
        amax = _amax;
    }

    struct FilterOutput
    {
        float val;
        float dot;
        float ddot;
    };

    FilterOutput update(float r, float dt)
    {
        // Position error
        float error = r - x1;

        // Desired acceleration of second-order filter
        float x_ddot =
            omega * omega * error
            - 2.0f * zeta * omega * x2;

        // ==========================================
        // 1. Acceleration limitation
        // ==========================================
        x_ddot = constrain(x_ddot, -amax, amax);

        // ==========================================
        // 2. Velocity integration
        // ==========================================
        float x2_old = x2;

        x2 += x_ddot * dt;

        // ==========================================
        // 3. Velocity limitation
        // ==========================================
        x2 = constrain(x2, -vmax, vmax);

        // Effective acceleration after velocity limit
        float x_ddot_actual = (x2 - x2_old) / dt;

        // ==========================================
        // 4. Position integration
        // ==========================================
        x1 += x2 * dt;

        return {x1, x2, x_ddot_actual};
    }
};

#endif
