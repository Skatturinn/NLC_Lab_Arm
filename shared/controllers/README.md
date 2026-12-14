# shared/controllers/

Control algorithms that work with any number of channels (e.g. 6 joints).

`Controllers.hpp` contains:

| Class | What it is |
|-------|------------|
| `controller` | Base class: `init_system(...)`, `update_system(measurements)`, `update_setpoints(setpoints)`, `getOutputs()`, output clamping. Subclasses implement `compute()`. |
| `pid_controller` | Discrete PID with derivative filter, setpoint weighting and anti-windup tracking. Constructor: `pid_controller(K, Ti, Td, N, b, Tt, dt)`. |
| `secant` | Secant / Broyden-style controller with damping (`lambda`). |

```cpp
#include "Controllers.hpp"

pid_controller pid{0.5, 0.0, 0.075, 10.0, 1.0, 0.5, 0.1}; // K, Ti, Td, N, b, Tt, dt
```

Add new controllers as subclasses of `controller` in this folder, and list
them in the table above.
