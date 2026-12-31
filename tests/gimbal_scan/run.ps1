$ErrorActionPreference = 'Stop'
$scanRepo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
Push-Location $scanRepo
try {
    $scanCases = @(
        @{Name='navigation_recovery'; Args=@('-Iapplication/navigation','tests/gimbal_scan/test_navigation_recovery.c','application/navigation/navigation_recovery.c')},
        @{Name='power_bypass'; Args=@('-DCHASSIS_POWER_LIMIT_ENABLE=0','-Itests/friction_brake/stubs','-Itests/gimbal_scan/stubs','-Itests/spin_follow/stubs','-Iapplication/chassis','-Imodules','-Imodules/algorithm','-Imodules/motor','-Imodules/motor/DJImotor','-Imodules/daemon','tests/friction_brake/test_power_control.c','modules/algorithm/controller.c')},
        @{Name='power_limit_95w'; Args=@('-Itests/friction_brake/stubs','-Itests/gimbal_scan/stubs','-Itests/spin_follow/stubs','-Iapplication/chassis','-Imodules','-Imodules/algorithm','-Imodules/motor','-Imodules/motor/DJImotor','-Imodules/daemon','tests/friction_brake/test_power_control.c','modules/algorithm/controller.c')},
        @{Name='navigation_power_compat'; Args=@('-Itests/friction_brake/stubs','-Itests/gimbal_scan/stubs','-Itests/spin_follow/stubs','-Iapplication/chassis','-Imodules','-Imodules/algorithm','-Imodules/motor','-Imodules/motor/DJImotor','-Imodules/daemon','tests/friction_brake/test_navigation_power_compat.c','modules/algorithm/controller.c')},
        @{Name='friction_brake'; Args=@('-DCBOARD_USB_NAVIGATION','-Itests/friction_brake/stubs','-Itests/gimbal_scan/stubs','-Itests/spin_follow/stubs','-Iapplication','-Iapplication/shoot','-Imodules','-Imodules/algorithm','-Imodules/motor','-Imodules/motor/DJImotor','-Imodules/daemon','-Imodules/message_center','-Imodules/master_machine','-Imodules/remote','tests/friction_brake/test_friction_brake.c','modules/algorithm/controller.c')},
        @{Name='remote_snapshot'; Args=@('-Itests/friction_brake/stubs','-Itests/gimbal_scan/stubs','-Itests/spin_follow/stubs','-Imodules/remote','-Imodules/daemon','tests/friction_brake/test_remote_snapshot.c')},
        @{Name='command_refresh'; Args=@('-DCBOARD_USB_NAVIGATION','-Itests/gimbal_scan/stubs','-Itests/spin_follow/stubs','-Iapplication','-Iapplication/cmd','-Iapplication/gimbal','-Iapplication/chassis','-Iapplication/navigation','-Imodules/algorithm','-Imodules/motor','-Imodules/motor/DJImotor','-Imodules/daemon','-Imodules/message_center','-Imodules/master_machine','-Imodules/remote','tests/gimbal_scan/test_command_refresh.c')},
        @{Name='chassis_navigation'; Args=@('-DCBOARD_USB_NAVIGATION','-Itests/gimbal_scan/stubs','-Itests/spin_follow/stubs','-Iapplication','-Iapplication/chassis','-Imodules','-Imodules/algorithm','-Imodules/motor','-Imodules/motor/DJImotor','-Imodules/daemon','-Imodules/message_center','-Imodules/master_machine','-Imodules/referee','-Imodules/super_cap','tests/gimbal_scan/test_chassis_navigation.c')},
        @{Name='gimbal_scan'; Args=@('-Iapplication/gimbal','tests/gimbal_scan/test_gimbal_scan.c','application/gimbal/gimbal_scan.c')},
        @{Name='usb_scan'; Args=@('-Itests/gimbal_scan/stubs','-Iapplication/gimbal','-Iapplication/chassis','-Iapplication/navigation','tests/gimbal_scan/test_usb_scan.c','application/navigation/navigation_adapter.c','application/navigation/navigation_recovery.c','application/gimbal/gimbal_scan.c')},
        @{Name='gimbal_outputs'; Args=@('-Itests/gimbal_scan/stubs','-Itests/spin_follow/stubs','-Iapplication','-Iapplication/gimbal','-Iapplication/chassis','-Imodules/algorithm','-Imodules/motor','-Imodules/motor/DJImotor','-Imodules/daemon','-Imodules/message_center','-Imodules/master_machine','tests/gimbal_scan/test_gimbal_outputs.c','application/gimbal/gimbal_scan.c')},
        @{Name='spin_follow'; Args=@('-Iapplication/chassis','-Iapplication/gimbal','tests/spin_follow/test_spin_follow.c')},
        @{Name='remote_yaw_continuity'; Args=@('-Iapplication/gimbal','tests/spin_follow/test_remote_yaw_continuity.c')},
        @{Name='big_yaw_speed'; Args=@('-Itests/spin_follow/stubs','-Imodules/algorithm','-Iapplication/gimbal','tests/spin_follow/test_big_yaw_speed.c','modules/algorithm/controller.c')},
        @{Name='chassis_omni'; Args=@('-DCBOARD_USB_NAVIGATION','-Iapplication/chassis','tests/chassis_omni/test_chassis_omni.c')}
    )
    foreach ($scanCase in $scanCases) {
        $scanExe = Join-Path $env:TEMP ('sentry_' + $scanCase.Name + '_20261216.exe')
        $scanArgs = @('-std=c11','-Wall','-Wextra','-Werror') + $scanCase.Args + @('-lm','-o',$scanExe)
        & gcc @scanArgs
        if ($LASTEXITCODE -ne 0) { throw "Compile failed: $($scanCase.Name)" }
        & $scanExe
        if ($LASTEXITCODE -ne 0) { throw "Test failed: $($scanCase.Name)" }
    }
} finally { Pop-Location }
