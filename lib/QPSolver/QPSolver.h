#ifndef __QPSOLVER_H__
#define __QPSOLVER_H__


#include <Arduino.h>
#ifdef EPS
#undef EPS
#endif
#include <qpOASES.hpp>


USING_NAMESPACE_QPOASES

class QPSolver
{
    public:
        QPSolver(int nVariables, int nConstraints);
        ~QPSolver();

        bool solve(
            const real_t* H,
            const real_t* g,
            const real_t* A,
            const real_t* lb,
            const real_t* ub,
            const real_t* lbA,
            const real_t* ubA,
            real_t* solution
        );

        void reset();

    private:
        QProblem _solver;

        Options _options;

        bool _initialized;
};
#endif // __QPSOLVER_H__