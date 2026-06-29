#ifndef MODEL_H
#define MODEL_H

#include <Arduino.h>
#include <vector>

class FirstOrderModel {
public:
    float K = 35.0f;
    float tau1 = 1.224f;
    float L = 0.0033f;
    float y = 0.0f;

    std::vector<float> u_history;
    size_t delay_steps = 0;
    size_t history_index = 0;

    void init(float dt);
    void reset();
    float step(float u_in, float dt);
};

#endif
