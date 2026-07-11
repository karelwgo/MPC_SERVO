#ifndef __SSTO_H__
#define __SSTO_H__

#include <Arduino.h>
#include "QPSolver.h"
#include "MatrixData.h"

class SSTO
{
    public:
        SSTO();
        ~SSTO();

        void init();

        bool solve(float reference, float disturbance);
        const float* getState() const;

        float getInput() const;

    private:
        void buildConstraintMatrix();

        QPSolver _qp;
        real_t _xss[3]; //Desfase
        real_t _uss; //Entrada de control desface
        real_t _solution[4]; //Solución del problema QP
};
#endif // __SSTO_H__