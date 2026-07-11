#include "SSTO.h"
SSTO::SSTO()
    : _qp(SSTO_NV, SSTO_NC)
{
    init();
}

SSTO::~SSTO()
{
    
}

void SSTO::init()
{
    for(uint8_t i = 0; i < SSTO_NV-1; i++)
    {
        _xss[i] = 0.0f;
    }

    _uss = 0.0f;

    for(uint8_t i = 0; i < SSTO_NV; i++)
    {
        _solution[i] = 0.0f;
    }

    buildConstraintMatrix();

    // Px (índices del 4 al 9)
    for(uint8_t i = 0; i < PX_ROWS; i++) {
        SSTO_lbA[4 + i] = -1e10f; // -Infinito
        SSTO_ubA[4 + i] = qx[i];  // Límite superior definido por qx
    }

    // Pu (índices 10 al 11)
    for(uint8_t i = 0; i < PU_ROWS; i++) {
        SSTO_lbA[4 + PX_ROWS + i] = -1e10f; 
        SSTO_ubA[4 + PX_ROWS + i] = qu[i];
    }
}

void SSTO::buildConstraintMatrix()
{
    uint16_t index = 0;


    //Igualdades (T)

    for (uint8_t i = 0; i < T_ROWS; i++)
    {
        for (uint8_t j = 0; j < T_COLS; j++)
        {
            SSTO_A[index++] = T[i][j];
        }
    }

    //Restricciones de estado [Px  0]

    for (uint8_t i = 0; i < PX_ROWS; i++)
    {
        for (uint8_t j = 0; j < PX_COLS; j++)
        {
            SSTO_A[index++] = Px[i][j];
        }

        // columna correspondiente a u
        SSTO_A[index++] = 0.0f;
    }

    // 3. Restricciones de entrada [0  Pu]
  
    for (uint8_t i = 0; i < PU_ROWS; i++)
    {
        SSTO_A[index++] = 0.0f;
        SSTO_A[index++] = 0.0f;
        SSTO_A[index++] = 0.0f;
        SSTO_A[index++] = Pu[i];
    }
}

bool SSTO::solve(float reference, float disturbance)
{
    //Actualización de restricciones de igualdad

    SSTO_lbA[0] = SSTO_Bd[0] * disturbance;
    SSTO_lbA[1] = SSTO_Bd[1] * disturbance;
    SSTO_lbA[2] = SSTO_Bd[2] * disturbance;

    SSTO_lbA[3] = reference;

    // SSTO_ubA[0] = SSTO_lbA[0];
    // SSTO_ubA[1] = SSTO_lbA[1];
    // SSTO_ubA[2] = SSTO_lbA[2];
    // SSTO_ubA[3] = SSTO_lbA[3];
    for(uint8_t i = 0; i < T_ROWS; i++)
    {
        SSTO_ubA[i] = SSTO_lbA[i];
    }
    

    // Resolver problema QP modificado
    bool success = _qp.solve(
        &SSTO_H[0],
        SSTO_g,
        &SSTO_A[0],
        nullptr, // No hay restricciones de desigualdad
        nullptr, // No hay límites directos de variables
        SSTO_lbA,
        SSTO_ubA,
        _solution
    );


    if(!success)
    {
        return false;
    }

    //Copiar la solución a los estados y entrada de control
    _xss[0] = _solution[0];
    _xss[1] = _solution[1];
    _xss[2] = _solution[2];

    _uss = _solution[3];


    return true;
}

const float* SSTO::getState() const
{
    return _xss;
}

float SSTO::getInput() const
{
    return _uss;
}

