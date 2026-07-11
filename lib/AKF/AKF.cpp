#include "AKF.h"

AKF::AKF()
{
    init();
}

AKF::~AKF()
{
    
}

void AKF::init()
{
    // Estado estimado inicial
    for (uint8_t i = 0; i < 4; i++)
    {
        _xh[i] = 0.0f;
        _xp[i] = 0.0f;
    }
}

void AKF::predict(float u)
{
    //Necesario usar un MatrixData.h para definir las matrices A, B, C y L
    _xp[0] = (A_aug[0][0]*_xh[0] + A_aug[0][1]*_xh[1] + A_aug[0][2]*_xh[2] + A_aug[0][3]*_xh[3]) + B_aug[0]*u;
    _xp[1] = (A_aug[1][0]*_xh[0] + A_aug[1][1]*_xh[1] + A_aug[1][2]*_xh[2] + A_aug[1][3]*_xh[3]) + B_aug[1]*u;
    _xp[2] = (A_aug[2][0]*_xh[0] + A_aug[2][1]*_xh[1] + A_aug[2][2]*_xh[2] + A_aug[2][3]*_xh[3]) + B_aug[2]*u;
    _xp[3] = (A_aug[3][0]*_xh[0] + A_aug[3][1]*_xh[1] + A_aug[3][2]*_xh[2] + A_aug[3][3]*_xh[3]) + B_aug[3]*u;
}

void AKF::correct(float y)
{
    float innovation = y - (C_aug[0] * _xp[0] + C_aug[1] * _xp[1] + C_aug[2] * _xp[2] + C_aug[3] * _xp[3]);
    _xh[0] = _xp[0] + L_aug[0] * (innovation);
    _xh[1] = _xp[1] + L_aug[1] * (innovation);
    _xh[2] = _xp[2] + L_aug[2] * (innovation);
    _xh[3] = _xp[3] + L_aug[3] * (innovation);
}

const float* AKF::getState() const
{
    return _xh;
}


float AKF::getDisturbance() const
{
    return _xh[3];
}