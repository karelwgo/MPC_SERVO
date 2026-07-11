#include <Motor.h>

Motor::Motor()
{
    
}

Motor::~Motor()
{
    
}

void Motor::setup(uint8_t pin_dir1, uint8_t pin_dir2, uint8_t signal_u_pin, uint8_t measurement_pin, uint8_t reference_pin, float ADC_convertion)
{
    _pin_dir1 = pin_dir1;
    _pin_dir2 = pin_dir2;
    _signal_u_pin = signal_u_pin;
    _measurement_pin = measurement_pin;
    _reference_pin = reference_pin;
    _ADC_convertion = ADC_convertion;

    pinMode(_pin_dir1, OUTPUT);
    pinMode(_pin_dir2, OUTPUT);
    pinMode(_measurement_pin, INPUT);
    pinMode(_reference_pin, INPUT);

    ledcSetup(0, 490, 8);
    ledcAttachPin(_signal_u_pin, 0);
}

float Motor::readPosition()
{
    return (float)_ADC_convertion * (float)analogRead(_measurement_pin); //(5.0f/4095.0f)
}

float Motor::readReference()
{
    return (float)_ADC_convertion * (float)analogRead(_reference_pin);
     
}

void Motor::applyControl(float u)
{
    if (u >= 0) {
      digitalWrite(_pin_dir1, LOW);
      digitalWrite(_pin_dir2, HIGH);
    } else {
      digitalWrite(_pin_dir1, HIGH);
      digitalWrite(_pin_dir2, LOW);
    };

    analogWrite(_signal_u_pin, fabs(u));
}