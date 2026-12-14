# shared/

Lab-wide, header-only code. Every user's build adds every folder in here to
the include path automatically, so `#include "RobotInterface.hpp"` just works
with no paths.

| Folder | Contents |
|--------|----------|
| [`arm/`](arm/README.md) | Hardware: arm serial driver, IMU reader, port discovery, `RobotInterface` (UKF + forward kinematics) |
| [`controllers/`](controllers/README.md) | Control algorithms (PID, secant) |

## Rules

- **Everyone depends on this folder.** A change here changes every lab
  member's programs the next time they build. Tell the lab before you push one.
- Keep it header-only (`.hpp`, with free functions marked `inline`) so no
  extra build steps are needed.
- Experiment in your own `users/<name>/src/` first, and move code here once
  it's stable and useful to others.
- New subfolders are picked up automatically; give each one a `README.md`.
