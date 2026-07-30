#include "model.h"

void FirstOrderIntegratedModelWithDelay::init(float dt) {
    y = 0.0f;
    v = 0.0f;
    if (L > 0.0f && dt > 0.0f) {
        delay_steps = (size_t)roundf(L / dt);
        if (delay_steps < 1) delay_steps = 1;
        u_history.assign(delay_steps, 0.0f);
    } else {
        delay_steps = 0;
        u_history.clear();
    }
    history_index = 0;
}

void FirstOrderIntegratedModelWithDelay::reset() {
    y = 0.0f;
    v = 0.0f;
    std::fill(u_history.begin(), u_history.end(), 0.0f);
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

