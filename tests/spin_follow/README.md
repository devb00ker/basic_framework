# Spin following regression

Run from the repository root with host GCC:

```powershell
gcc -std=c11 -Wall -Wextra -Werror -Iapplication/chassis -Iapplication/gimbal tests/spin_follow/test_spin_follow.c -lm -o "$env:TEMP/spin_follow_test.exe"
& "$env:TEMP/spin_follow_test.exe"
gcc -std=c11 -Wall -Wextra -Werror -Itests/spin_follow/stubs -Imodules/algorithm -Iapplication/gimbal tests/spin_follow/test_big_yaw_speed.c modules/algorithm/controller.c -lm -o "$env:TEMP/big_yaw_speed_test.exe"
& "$env:TEMP/big_yaw_speed_test.exe"
```

Exercises production math for holding a nominal spin target, brief and sustained
overload, immediate severe-load reduction, delayed recovery, invalid feedback,
two-axis velocity compensation and endpoint tapering. Sample magnitudes come
from the 2026-12-05 observation; pulse duration is a synthetic regression case,
not reconstructed from the 1 Hz telemetry. Motor response and stable pointing
still require operator-controlled chassis testing.

The second capture adds a 62% spin-command / 94% load recovery regression,
positive/negative startup ramp checks, and a paired-axis model with a delayed
big-axis speed response. The model checks direction and combined velocity;
it does not predict actual motor settling time or guarantee successful recovery
at the nominal speed under a real load.

The v4 regression links the production PID with a 1 ms time stub. It checks
integration limits in both directions, output saturation, reset at spin exit
and disabled integration despite repeated stopped-motor PID calculations.
A synthetic loaded plant demonstrates the steady speed error removed by PI;
it does not establish real stability, available torque or attainable speed.
