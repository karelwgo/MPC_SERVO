# EmbeddedMPC

ESP32_MPC is a lightweight C++ library for implementing constrained Linear Model Predictive Control (MPC) on resource-constrained microcontrollers such as the ESP32.

The library implements a complete offset-free MPC architecture consisting of:

- Augmented Kalman Filter (AKF)
- Steady-State Target Optimizer (SSTO)
- Linear MPC
- qpOASES-based Quadratic Programming (QP) solver

The objective of this project is to provide a simple, reusable framework that allows users to deploy linear MPC controllers on embedded hardware without having to implement every component from scratch.

---

## Features

- Linear constrained MPC
- Offset-free tracking using SSTO
- Augmented Kalman Filter state estimation
- qpOASES integration
- Designed for real-time execution on ESP32
- Modular C++ implementation

---

## Current Status

The library is currently functional and intended as a first public prototype.

At the moment, several assumptions are hardcoded:

- Prediction horizon: **N = 5**
- System order: **3 states**
- Single input
- Single output

These limitations are not algorithmic. They only affect a few hardcoded dimensions inside the source code and will be generalized in future versions.

---

## Current Workflow

The current implementation assumes that all MPC matrices are generated offline (e.g. using MATLAB).

The user must export and provide:

- Prediction matrices
- Cost matrices
- Constraint matrices
- Kalman filter matrices
- System matrices

These matrices are stored inside `MatrixData.h`.

The execution flow is:
``` text 
Reference
     │
     ▼
 Augmented Kalman Filter
     │
     ▼
 Steady-State Target Optimizer
     │
     ▼
    MPC
     │
     ▼
 Control signal
```
---

## Typical Usage

```cpp
#include "controller.h"

MPCcontroller mpcController;

void setup()
{
    mpcController.plant.setup(OutputMode::PWM_BIPOLAR, 27, 35, 34, ADC_configuration, 25, 26); //plant configuration
    mpcController.initializeTemporizator(10); // set temporizator to execute it every 10 ms
}

void loop()
{
    mpcController.run();
}
```

The controller internally performs:

1. Read reference
2. Read plant measurement
3. Update AKF
4. Compute steady-state target (SSTO)
5. Solve MPC optimization problem
6. Apply control signal

---

## Performance

The optimization problem is solved using qpOASES.

Measured execution time on an ESP32:

| Operation | Typical execution time |
|----------|-----------------------:|
| First QP solve | ~4.5 ms |
| Subsequent QP solves (hotstart) | ~1.5 ms |

The first optimization requires initialization of the active-set solver. Subsequent optimizations reuse the previous active set, resulting in significantly lower execution times.

---

## Dependencies

Current implementation uses:

- ESP32
- Arduino Framework
- qpOASES

---

## Project Status

This project is currently under active development.

Future versions will include:

- Generic system dimensions
- Automatic matrix generation
- Generic plant interface
- Improved hardware abstraction
- Support for additional embedded platforms

---

## License

License information will be added in a future release.
