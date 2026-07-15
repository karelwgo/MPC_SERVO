#ifndef __PLANT_H__
#define __PLANT_H__

#include<Arduino.h>

enum class OutputMode : uint8_t
{
    PWM_UNIPOLAR,   // 0 ... +PWM
    PWM_BIPOLAR,    //-PWM ... 0 .. +PWM (e.g. bridge H)
    DAC             //Analog output
};

class Plant
{
    public:
        Plant();
        ~Plant();
        void setup(
            OutputMode mode, 
            uint8_t output_pin, 
            uint8_t measurement_pin, 
            uint8_t reference_pin, 
            float ADC_convertion,
            uint8_t pin_dir1 = 255,
            uint8_t pin_dir2 = 255);

        float readMeasurement();
        float readReference();
        void applyControl(float u);

    private:

        OutputMode _mode;
        uint8_t _pin_dir1;
        uint8_t _pin_dir2;
        uint8_t _output_pin;
        uint8_t _measurement_pin;
        uint8_t _reference_pin;
        float _ADC_convertion;
};
#endif // __PLANT_H__