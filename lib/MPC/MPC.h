#ifndef __MPC_H__
#define __MPC_H__

#include <Arduino.h>
#include "QPSolver.h"
#include "MatrixData.h"
#include "config.h"
class MPC
{
    public:
        MPC();
        ~MPC();

        void init();

        bool solve(const float* x, const float* xss, float uss);

        float getControl() const;

    private:
        void updateContraints(const float* xss, float uss);
        void updateGradient(const float* epsilon);

        void updateQC(const float* epsilon);

        QPSolver _qp;
        float _u;  //Control signal
        
        real_t _solution[Horizon];
};
#endif // __MPC_H__