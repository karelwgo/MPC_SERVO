#ifndef __CONTROLLER_H__
#define __CONTROLLER_H__

#include <Arduino.h>
#include "AKF.h"
#include "Plant.h"
#include "MPC.h"
#include "SSTO.h"

class MPCcontroller
{
    private:
        SSTO ssto;
        MPC mpc; 

        // Temporization
        volatile bool controlFlag;
        hw_timer_t* _timer = NULL;

        float reference;
        float measurement;
        float disturbance;
        float control_signal_u;
        float xh[4]; // Estimate estate of AKF
        float xss[3]; // Reference estate of SSTO
        float uss; // Input control of SSTO

    public:
        MPCcontroller();
        ~MPCcontroller();

        void init();
        void run();

        //Temporization
        void initializeTemporizator(uint32_t period_ms);
        void IRAM_ATTR triggerControlFlag();

        //motor
        Plant plant;
        //AKF
        AKF akf;
};
#endif // __CONTROLLER_H__