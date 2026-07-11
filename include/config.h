#ifndef __CONFIG_H__
#define __CONFIG_H__

#include <stdint.h>
/*********** Motor ************/
constexpr float ADC_configuration = (5.0f/4095.0f);
constexpr float Tolerance = 0.2f;

constexpr float MIN_ACTUATOR = -255.0f;
constexpr float MAX_ACTUATOR = 255.0f;

/*********** MPC *************/
constexpr uint8_t Horizon = 5;
constexpr int MPC_NC = 80;  // restricciones

/********** NUMBER OF CONSTRAINTS ***********/    
constexpr uint8_t INPUT_CONSTRAINTS = 10;
constexpr uint16_t STATE_CONSTRAINTS = 70;

/************QPSolver **********/
constexpr int MAX_NWSR = 50; //  Working Set Recalculations


/************SSTO  *************/
// SSTO Dimensions
constexpr int SSTO_NV = 4;   // x1,x2,x3,u
constexpr int SSTO_NC = 12;  // restricciones
// T rows and columns
constexpr uint8_t T_ROWS  = 4;
constexpr uint8_t T_COLS  = 4;

//Pu rows 
constexpr uint8_t PU_ROWS = 2;
//Px rows and columns
constexpr uint8_t PX_ROWS = 6;
constexpr uint8_t PX_COLS = 3;
#endif // __CONFIG_H__