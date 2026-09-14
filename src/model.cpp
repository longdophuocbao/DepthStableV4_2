#include "model.h"

void FirstOrderIntegratedModelWithDelay::init(float dt) {
    y = 0.0f;
    v = 0.0f;
    if (L > 0.0f && dt > 0.0f) {
        size_t steps = (size_t)roundf(L / dt);
        if (steps < 1) steps = 1;
        if (steps > MAX_DELAY_STEPS) steps = MAX_DELAY_STEPS; // Chặn an toàn chống tràn mảng
        delay_steps = steps;
    } else {
        delay_steps = 0;
    }
    
    // Xóa trắng mảng tĩnh về 0
    memset(u_history, 0, sizeof(u_history));
    history_index = 0;
}

void FirstOrderIntegratedModelWithDelay::reset() {
    y = 0.0f;
    v = 0.0f;
    memset(u_history, 0, sizeof(u_history));
    history_index = 0;
}

float FirstOrderIntegratedModelWithDelay::step(float u_in, float dt) {
    float u_delayed = u_in;
    if (delay_steps > 0) {
        u_delayed = u_history[history_index];
        u_history[history_index] = u_in;
        history_index = (history_index + 1) % delay_steps;
    }

    if (tau1 > 0.0f) {
        float alpha = expf(-dt / tau1);
        v = alpha * v + (1.0f - alpha) * K * u_delayed;
    } else {
        v = K * u_delayed;
    }
    y += v * dt;
    return y;
}

