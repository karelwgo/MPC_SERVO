#ifndef __MOTOR_H__
#define __MOTOR_H__

#include <Arduino.h>

class Motor
{

    public:
        Motor();
        ~Motor();
        void setup(uint8_t pin_dir1, uint8_t pin_dir2, uint8_t signal_u_pin, uint8_t measurement_pin, uint8_t reference_pin, float ADC_convertion);
        float readPosition();
        float readReference();
        void applyControl(float u);

    private:
        uint8_t _pin_dir1;
        uint8_t _pin_dir2;
        uint8_t _signal_u_pin;
        uint8_t _measurement_pin;
        uint8_t _reference_pin;
        float _ADC_convertion;
};
#endif // __MOTOR_H__