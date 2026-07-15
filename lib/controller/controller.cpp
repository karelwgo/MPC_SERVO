#include "controller.h"

MPCcontroller* globalControllerInstance = nullptr;

void IRAM_ATTR onTimerISR()
{
    if(globalControllerInstance != nullptr)
    {
        globalControllerInstance->triggerControlFlag();
    }
}

MPCcontroller::MPCcontroller()
{
    _timer = nullptr;
    init();
}

MPCcontroller::~MPCcontroller()
{
    if(_timer != nullptr)
    {
        timerAlarmDisable(_timer);
        timerDetachInterrupt(_timer);
        timerEnd(_timer);
    }
    
}

void MPCcontroller::init()
{
    controlFlag = false;

    reference = 0.0f;
    measurement = 0.0f;
    disturbance = 0.0f;
    control_signal_u = 0.0f;
    memset(xh, 0, 4 * sizeof(float));
    memset(xss, 0, 3 * sizeof(float));
    uss = 0.0f;

    
}

void MPCcontroller::run()
{   
    if(!controlFlag){
        return;
    }

    controlFlag = false;
    //1. Read reference and measurement from the plant
    reference = plant.readReference();
    measurement = plant.readMeasurement();

    //2. Update the AKF with the measurement
    akf.predict(control_signal_u);
    akf.correct(measurement);
    disturbance = akf.getDisturbance();
    memcpy(xh, akf.getState(), 4 * sizeof(float));

    //3. Update the SSTO with the reference and disturbance
    ssto.solve(reference, disturbance);
    memcpy(xss, ssto.getState(), 3 * sizeof(float));
    uss = ssto.getInput();

    //4. Compute MPC control signal
    mpc.solve(xh, xss, uss);
    control_signal_u = mpc.getControl();

    //5. Send control signal to the plant
    if(fabs(plant.readReference() - plant.readMeasurement()) <= Tolerance) control_signal_u = 0.0f;
    plant.applyControl(control_signal_u);

}
void MPCcontroller::initializeTemporizator(uint32_t period_ms)
{
    globalControllerInstance = this; // Set the global instance pointer

    _timer = timerBegin(0, 80, true); // Timer 0, prescaler 80 (1 tick = 1us), count up

    timerAttachInterrupt(_timer, &onTimerISR, true); // Attach the ISR

    timerAlarmWrite(_timer, period_ms * 1000, true); // Set alarm to trigger every period_ms milliseconds

    timerAlarmEnable(_timer); // Enable the alarm
}

void IRAM_ATTR MPCcontroller::triggerControlFlag()
{
    controlFlag = true;
}
