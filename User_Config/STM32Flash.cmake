function(stm32_add_flash_target firmware_target default_config)
    set(STM32_OPENOCD_CONFIG "${default_config}" CACHE FILEPATH
        "OpenOCD configuration for the flash target")
    set(STM32_OPENOCD_EXECUTABLE "" CACHE STRING
        "OpenOCD executable for the flash target (empty for automatic selection)")

    get_filename_component(openocd_config "${STM32_OPENOCD_CONFIG}"
        ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
    get_filename_component(config_name "${openocd_config}" NAME)
    set(atk_openocd "$ENV{HOME}/.local/lib/emberprobe-atk-openocd/bin/openocd")

    if(STM32_OPENOCD_EXECUTABLE)
        set(openocd "${STM32_OPENOCD_EXECUTABLE}")
    elseif(config_name STREQUAL "atk-hswldbg-stm32h723.cfg" AND EXISTS "${atk_openocd}")
        set(openocd "${atk_openocd}")
    else()
        set(openocd openocd)
    endif()

    # Pass the firmware through the environment so Tcl handles the path as one argument.
    add_custom_target(flash
        COMMAND "${CMAKE_COMMAND}" -E env "STM32_FIRMWARE=$<TARGET_FILE:${firmware_target}>"
            "${openocd}" -f "${openocd_config}"
            -c "gdb_port disabled" -c "tcl_port disabled" -c "telnet_port disabled"
            -c "program $::env(STM32_FIRMWARE) verify reset exit"
        DEPENDS "${firmware_target}"
        COMMENT "Flashing ${firmware_target} with OpenOCD"
        USES_TERMINAL
        VERBATIM
    )
endfunction()
