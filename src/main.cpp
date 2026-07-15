#include <Arduino.h>
#include "config.h"
#include "controller.h"

MPCcontroller mpcController;
void setup() {
    Serial.begin(115200);
    delay(1000); 
    Serial.println("--- Begining ---");

    mpcController.plant.setup(OutputMode::PWM_BIPOLAR, 27, 35, 34, ADC_configuration, 25, 26); //plant configuration
    mpcController.initializeTemporizator(10); // set temporizator to execute it every 10 ms
}

void loop() {
    mpcController.run();
}