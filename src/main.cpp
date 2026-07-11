#include <Arduino.h>
#include "config.h"
#include "controller.h"

MPCcontroller mpcController;
void setup() {
    Serial.begin(115200);
    delay(1000); 
    Serial.println("--- Iniciando ---");

    mpcController.init();
    mpcController.motor.setup(25, 26, 27, 35, 34, ADC_configuration); //Informacion de pines
    mpcController.initializeTemporizator(10); // Configurar el temporizador para ejecutar el control cada 10 ms
}

void loop() {
    mpcController.run();
    Serial.println(mpcController.akf.getDisturbance());
}