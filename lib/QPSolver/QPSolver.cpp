#include "QPSolver.h"
#include "config.h"

QPSolver::QPSolver(int nVariables, int nConstraints)
        : _solver(nVariables, nConstraints)
{   
    // Configuración de opciones  para MPC
        _options.setToMPC();
        _options.printLevel = PL_NONE; // Apagar impresiones internas del solver
        _solver.setOptions(_options);

    _initialized = false;
}

QPSolver::~QPSolver()
{
    
}

bool QPSolver::solve(const real_t* H,
            const real_t* g,
            const real_t* A,
            const real_t* lb,
            const real_t* ub,
            const real_t* lbA,
            const real_t* ubA,
            real_t* solution)
{
    int nWSR = MAX_NWSR; // Número máximo de iteraciones permitidas (Working Set Recalculations)
    returnValue status;

    if(!_initialized)
    {
        // Inicializar el problema QP
        status = _solver.init(H, g, A, lb, ub, lbA, ubA, nWSR);
        if(status != SUCCESSFUL_RETURN)
        {
            return false;
        }
        _initialized = true;
    }
    else
    {
        // Re-optimizar el problema QP con nuevos parámetros
        status = _solver.hotstart(g, lb, ub, lbA, ubA, nWSR);
        if(status != SUCCESSFUL_RETURN)
        {
            return false;
        }
    }

    _solver.getPrimalSolution(solution);
    return true;
}

void QPSolver::reset()
{
    _initialized = false;
}