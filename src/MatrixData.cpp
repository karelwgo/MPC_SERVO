#include "MatrixData.h"
#include "config.h"

real_t qu_tilde[INPUT_CONSTRAINTS] = {0};
real_t qx_tilde[STATE_CONSTRAINTS] = {0};
real_t qc[MPC_NC] = {0};
real_t g[5] = {0};

real_t SSTO_A[SSTO_NC * SSTO_NV] = {0};
real_t SSTO_lbA[SSTO_NC] = {0};
real_t SSTO_ubA[SSTO_NC] = {0};