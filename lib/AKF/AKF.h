#ifndef __AKF_H__
#define __AKF_H__

#include <Arduino.h>
#include "MatrixData.h"

class AKF
{
    public:
        AKF();
        ~AKF();

        void init();
        void predict(float u);
        void correct(float y);
        const float* getState() const;
        float getDisturbance() const;

    private:
        float _xh[4];//Estimate estate
        float _xp[4];//Predicted estate 

};
#endif // __AKF_H__