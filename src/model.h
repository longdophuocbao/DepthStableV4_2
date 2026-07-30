#ifndef MODEL_H
#define MODEL_H

#include <Arduino.h>
#include <vector>

class FirstOrderIntegratedModelWithDelay {
public:
    float K = 8.23f;
    float tau1 = 0.49f;
    float L = 0.033f;
    float y = 0.0f;
    float v = 0.0f; // Vận tốc góc nâng (khâu tích phân)


    std::vector<float> u_history;
    size_t delay_steps = 0;
    size_t history_index = 0;

    void init(float dt);
    void reset();
    float step(float u_in, float dt);
};

#endif
