#include "Plant.h"
Plant::Plant()
{
    
}

Plant::~Plant()
{
    
}

void Plant::setup(OutputMode mode, 
            uint8_t output_pin, 
            uint8_t measurement_pin, 
            uint8_t reference_pin, 
            float ADC_convertion,
            uint8_t pin_dir1,
            uint8_t pin_dir2)
{
    _mode = mode;
    _pin_dir1 = pin_dir1;
    _pin_dir2 = pin_dir2;
    _output_pin = output_pin;
    _measurement_pin = measurement_pin;
    _reference_pin = reference_pin;
    _ADC_convertion = ADC_convertion;

    switch (_mode)
    {
    case OutputMode::PWM_UNIPOLAR:
        pinMode(_measurement_pin, INPUT);
        pinMode(_reference_pin, INPUT);

        ledcSetup(0, 490, 8);
        ledcAttachPin(_output_pin, 0); 
        break;

    case OutputMode::PWM_BIPOLAR:
        pinMode(_pin_dir1, OUTPUT);
        pinMode(_pin_dir2, OUTPUT);

        pinMode(_measurement_pin, INPUT);
        pinMode(_reference_pin, INPUT);

        ledcSetup(0, 490, 8);
        ledcAttachPin(_output_pin, 0);
        break;

    case OutputMode::DAC:
        pinMode(_output_pin, OUTPUT);
        break;
    }

    
       
}

float Plant::readMeasurement()
{
    return (float)_ADC_convertion * (float)analogRead(_measurement_pin); //(5.0f/4095.0f)
}

float Plant::readReference()
{
    return (float)_ADC_convertion * (float)analogRead(_reference_pin);
}

void Plant::applyControl(float u)
{
    switch (_mode)
    {
    case OutputMode::PWM_UNIPOLAR:
        if(u < 0.0f) u = 0.0f;
        analogWrite(_output_pin, fabs(u));
        break;

    case OutputMode::PWM_BIPOLAR:
        if (u >= 0) {
            digitalWrite(_pin_dir1, LOW);
            digitalWrite(_pin_dir2, HIGH);
            } 
        else {
            digitalWrite(_pin_dir1, HIGH);
            digitalWrite(_pin_dir2, LOW);
            };

        analogWrite(_output_pin, fabs(u));
        break;

    default:
        //dacWrite() //ESP32
        break;
    }
     
}
