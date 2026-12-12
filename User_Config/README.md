# 复用 STM32 烧录配置

## 在本工程烧录

```sh
cmake --preset Debug
cmake --build --preset Debug --target flash
```

`flash` 会先构建当前配置的 ELF，再用 OpenOCD 写入、校验并复位运行。默认使用 ATK-HSWLDBG、SWD 和 STM32H723 配置。普通构建时只编译固件。

若本机已安装 ATK 专用的 `~/.local/lib/emberprobe-atk-openocd/bin/openocd`，默认配置会优先使用它，否则从 `PATH` 查找 `openocd`。可在 CMake 配置时用 `-DSTM32_OPENOCD_EXECUTABLE=/path/to/openocd` 指定可执行文件。若普通 OpenOCD 提示不支持 `cmsis-dap backend hid`，请选用启用了 CMSIS-DAP HID 的版本，或沿用已经能连接该探头的 ATK 启动器。

## 迁移到其他工程

1. 复制整个 `User_Config` 目录到目标工程根目录。
2. 在目标工程的 `CMakeLists.txt` 中，将下面两行加在固件的 `add_executable()` 之后。把 `my_firmware` 换成实际的 CMake 目标名。

   ```cmake
   include(User_Config/STM32Flash.cmake)
   stm32_add_flash_target(my_firmware
       "${CMAKE_CURRENT_LIST_DIR}/User_Config/atk-hswldbg-stm32h723.cfg")
   ```

3. 按目标工程原来的方式配置 CMake，再用 `cmake --build <构建目录> --target flash` 烧录。

如果使用 ST-LINK 或 DAPLink 烧录 STM32H723，可将上面的板卡配置换成 `stlink.cfg` 或 `daplink.cfg`。也可以在配置 CMake 时通过 `-DSTM32_OPENOCD_CONFIG=/path/to/board.cfg` 切换。目标芯片变化时，请选用对应的 OpenOCD target 脚本。例如，使用同一个 ATK 探头烧录 STM32F4，可在 `User_Config` 里新增配置文件：

```tcl
source [file join [file dirname [info script]] atk-hswldbg.cfg]
source [find target/stm32f4x.cfg]
adapter speed 1800
```

为自定义板卡配置使用 ATK 专用启动器时，通过 `STM32_OPENOCD_EXECUTABLE` 指定它。

## 在 CLion 中复用

复制 `User_Config` 后，在目标工程创建「OpenOCD 下载并运行」配置，选择该工程的固件目标，将 Board config file 指向 `$PROJECT_DIR$/User_Config/atk-hswldbg-stm32h723.cfg` 或对应的板卡配置。OpenOCD 可执行文件仍可使用当前能连接探头的版本。
