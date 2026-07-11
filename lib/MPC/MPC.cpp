#include "MPC.h"

MPC::MPC()
    : _qp(Horizon, MPC_NC)
{
    init();
}

MPC::~MPC()
{
    
}

void MPC::init()
{
    _u = 0.0f;
    for(uint8_t i = 0; i < Horizon; i++)
    {
        _solution[i] = 0.0f;
        g[i] = 0.0f;
    }

    for(uint8_t i = 0; i < MPC_NC; i++)
    {
        qc[i] = 0.0f;
    }
}

bool MPC::solve(const float* x, const float* xss, float uss)
{
    float epsilon[3];
    for(uint8_t i = 0; i < 3; i++)
    {
        epsilon[i] = x[i] - xss[i];
    }

    //Actualizar gradiente
    updateGradient(epsilon);

    //Actualizar restricciones
    updateContraints(xss, uss);

    //Calcular QC
    updateQC(epsilon);

    //Limites de restricciones
    real_t lbA[MPC_NC];
    real_t ubA[MPC_NC];

    for(uint8_t i = 0; i < MPC_NC; i++)
    {
        lbA[i] = -1e10f;
        ubA[i] = qc[i];
    }

     bool success = _qp.solve(
        &H[0][0],   // Matriz Hessiana 
        g,          // Vector gradiente
        &Pc_ssto[0][0],  // Matriz de restricciones
        nullptr,    // No hay límites directos de variables
        nullptr,    // No hay límites directos de variables
        lbA, 
        ubA, 
        _solution   // Vector dU resultante
    );

    if(!success) return false;

    _u = uss + _solution[0];

    return true;
}

float MPC::getControl() const
{
    return _u;
}

void MPC::updateContraints(const float* xss, float uss)
{
    //----------------------------------------------------
    // 1. Restricciones de entrada
    // qu_tilde = qu_tilde_base - Pu*uss
    //----------------------------------------------------
    for(uint8_t k = 0; k < Horizon; k++)
    {
        qu_tilde[2*k + 0] = qu_tilde_base[2*k + 0] - Pu[0] * uss;
        qu_tilde[2*k + 1] = qu_tilde_base[2*k + 1] - Pu[1] * uss;
    }

    //----------------------------------------------------
    // 2. Restricciones de estado
    // qx_tilde = qx_tilde_base - Px*xss
    //----------------------------------------------------
    
    // Parte 2.1: Restricciones normales sobre el horizonte (30 elementos, 5 bloques de 6)
    for(uint8_t block = 0; block < Horizon; block++)
    {
        for(uint8_t row = 0; row < PX_ROWS; row++)
        {
            float px_dot_xss = Px[row][0] * xss[0] + Px[row][1] * xss[1] + Px[row][2] * xss[2];
            uint16_t idx = block * PX_ROWS + row;
            qx_tilde[idx] = qx_tilde_base[idx] - px_dot_xss;
        }
    }

    // Parte 2.2: Restricciones terminales Dead-Beat (40 elementos, 5 bloques de 8)
    uint16_t offset = Horizon * PX_ROWS; // Empieza en el índice 30
    for(uint8_t block = 0; block < Horizon; block++)
    {
        // El bloque terminal repite [qx - Px*xss; qu - Pu*uss]
        
        // Primero los 6 de estado
        for(uint8_t row = 0; row < PX_ROWS; row++) {
            float px_dot_xss = Px[row][0] * xss[0] + Px[row][1] * xss[1] + Px[row][2] * xss[2];
            qx_tilde[offset + block*8 + row] = qx_tilde_base[offset + block*8 + row] - px_dot_xss;
        }
        
        // Luego los 2 de entrada
        for(uint8_t row = 0; row < PU_ROWS; row++) {
            float pu_dot_uss = Pu[row] * uss;
            qx_tilde[offset + block*8 + PX_ROWS + row] = qx_tilde_base[offset + block*8 + PX_ROWS + row] - pu_dot_uss;
        }
    }   
}

void MPC::updateGradient(const float* epsilon)
{

    for(uint8_t i = 0; i < Horizon; i++)
    {
        g[i] = 0.0f;

        for(uint8_t j = 0; j < 3; j++)
        {
            g[i] += L[i][j] * epsilon[j];
        }
    }
}

void MPC::updateQC(const float* epsilon)
{
    // Ensamblar qc sumando la base (tilde) + Sc_ssto * epsilon
    
    // Primero los INPUT_CONSTRAINTS elementos de entrada (qu_tilde)
    for(uint8_t i = 0; i < INPUT_CONSTRAINTS; i++) {
        qc[i] = qu_tilde[i] + Sc_ssto[i][0]*epsilon[0] + Sc_ssto[i][1]*epsilon[1] + Sc_ssto[i][2]*epsilon[2];
    }

    // Luego los STATE_CONSTRAINTS elementos de estado (qx_tilde)
    for(uint8_t i = 0; i < STATE_CONSTRAINTS; i++) {
        qc[INPUT_CONSTRAINTS + i] = qx_tilde[i] + Sc_ssto[INPUT_CONSTRAINTS + i][0]*epsilon[0] + Sc_ssto[INPUT_CONSTRAINTS + i][1]*epsilon[1] + Sc_ssto[INPUT_CONSTRAINTS + i][2]*epsilon[2];
    }
}