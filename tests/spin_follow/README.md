# Spin following regression

2026-12-26: remote spin uses 63000×70% legacy units (about 5.99937 rad/s), with a 22000/s startup slew; navigation keeps its prior limit. Shared running yaw budget is 500 deg/s with a 40 deg/s correction reserve, and startup/homing remains 300 deg/s. The production GimbalTask integration in tests/gimbal_scan also covers remote ground hold/manual yaw at ±343.739 deg/s base rotation. These are software budgets and ideal-model checks, not measured loaded motor capabilities.

Run from the repository root with host GCC:

```powershell
gcc -std=c11 -Wall -Wextra -Werror -Iapplication/chassis -Iapplication/gimbal tests/spin_follow/test_spin_follow.c -lm -o "$env:TEMP/spin_follow_test.exe"
& "$env:TEMP/spin_follow_test.exe"
gcc -std=c11 -Wall -Wextra -Werror -Itests/spin_follow/stubs -Imodules/algorithm -Iapplication/gimbal tests/spin_follow/test_big_yaw_speed.c modules/algorithm/controller.c -lm -o "$env:TEMP/big_yaw_speed_test.exe"
& "$env:TEMP/big_yaw_speed_test.exe"
```

Current RC spin derives its target from the retained 9000rpm wheel bound and
vehicle geometry. Finite high yaw load no longer derates the chassis; invalid
feedback still vetoes spin and the existing acceleration ramp remains. Tests
cover these behaviors, RC 1000dps versus navigation 500dps yaw speed budgets,
paired-axis residual compensation, endpoint tapering and delayed big-axis
response. The separate GimbalTask ideal-response regression tracks +/-751.506dps
base rotation plus +/-90dps manual aim, without changing navigation/home limits.
These models do not prove real motor settling, available torque or attainable speed.

The v4 regression links the production PID with a 1 ms time stub. It checks
integration limits in both directions, output saturation, reset at spin exit
and disabled integration despite repeated stopped-motor PID calculations.
A synthetic loaded plant demonstrates the steady speed error removed by PI;
it does not establish real stability, available torque or attainable speed.
