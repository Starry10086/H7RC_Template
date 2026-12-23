-- requires xmake v2.8.5+
---@diagnostic disable: undefined-global
add_rules("plugin.compile_commands.autoupdate", { lsp = "clangd", outputdir = "." })
set_policy("build.warning", true)
set_policy("check.auto_ignore_flags", false)
set_languages("c11", "c++20")

set_config("plat", "cross")           -- 交叉编译
set_config("cross", "arm-none-eabi-") -- 设置交叉编译平台
set_toolchains("gnu-rm")              -- 使用 gnu-arm 工具链

target("application", function()
    set_kind("binary")
    add_rules("c++", "asm")
    set_extension(".elf")

    if is_mode("debug") then
        set_optimize("none")
    elseif is_mode("release") then
        set_optimize("fastest")
        add_cxflags("-DNDEBUG")
    end

    -- 从 CubeMX 生成的 Makefile 中读取 HAL / FreeRTOS / USB 源文件与头文件
    on_load("script.read_hal_makefile")

    local hal_root = "bsp/HAL/rccs_slave"
    add_includedirs(
        path.join(hal_root, "Core/Inc"),
        path.join(hal_root, "Drivers/CMSIS/Include"),
        path.join(hal_root, "Middlewares/Third_Party/FreeRTOS/Source/include"),
        path.join(hal_root, "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2"),
        path.join(hal_root, "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F")
    )

    -- SEGGER RTT backend（配置文件 SEGGER_RTT_Conf.h 位于 bsp/）
    add_files("third_party/segger_rtt/RTT/SEGGER_RTT.c")
    add_includedirs("bsp", "third_party/segger_rtt/RTT")

    -- 工程四层源码：bsp（不含 bsp/HAL，后者由 read_hal_makefile 加载）、components、devices、app
    add_files(
        "bsp/*.cpp",
        "components/**.c",
        "devices/**.cpp",
        "app/**.cpp"
    )
    add_includedirs(".")

    -- 调试信息与 Cortex-M7 硬浮点目标参数
    add_cxflags("-g", "-gdwarf-2")
    add_cxflags("-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard")
    add_asflags("-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard")
    add_ldflags("-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard")

    -- 严格编译警告策略
    add_cxflags("-Wall", "-Wextra", "-Werror")
    add_cxflags("-Wno-error=unused", "-Wno-error=unused-variable")
    add_cxflags("-Wno-error=unused-but-set-variable", "-Wno-error=unused-function", "-Wno-unused-parameter")
    add_cxxflags("-Wno-error=unused-local-typedefs")
    add_cxflags("-pedantic-errors")

    add_defines("USE_HAL_DRIVER", "STM32H723xx")

    add_cxflags("-fdata-sections", "-ffunction-sections")
    add_cxxflags("-fno-exceptions", "-fno-rtti", "-fno-threadsafe-statics")

    add_ldflags("-T bsp/HAL/rccs_slave/STM32H723XG_FLASH.ld")
    add_ldflags("-lc", "-lm", "-lstdc++")
    add_ldflags("-Wl,--print-memory-usage")
    add_ldflags("-Wl,-u,_printf_float")
    add_ldflags("-Wl,--gc-sections")
end)

-- 一键编译并通过 DAPLink (OpenOCD) 烧录：xmake flash
task("flash", function()
    set_category("plugin")
    set_menu({
        usage = "xmake flash [options]",
        description = "Build and flash application.elf to STM32H723 via DAPLink (OpenOCD)",
        options = {
            {"o", "openocd", "kv", nil, "Path to openocd executable"},
            {"n", "nobuild", "k",  nil, "Flash existing elf without rebuilding first"},
        },
    })

    on_run(function()
        import("core.base.option")
        import("core.project.config")
        import("core.project.project")
        import("core.project.task")
        import("lib.detect.find_program")

        if not option.get("nobuild") then
            task.run("build")
        end

        config.load()
        local target = project.target("application")
        local elf = target:targetfile()
        assert(os.isfile(elf), "Firmware not found: " .. elf)
        local elf_unix = elf:gsub("\\", "/")

        local openocd = option.get("openocd")
            or find_program("openocd")
            or find_program("D:/openocd-v0.12.0-i686-w64-mingw32/bin/openocd.exe")
            or find_program("D:/openocd-56d67da-i686-w64-mingw32/bin/openocd.exe")
        assert(openocd, "OpenOCD not found! Pass --openocd=<path> or add openocd to PATH.")

        print("Flashing %s via DAPLink (%s)...", elf_unix, openocd)
        os.execv(openocd, {
            "-f", "openocd_daplink.cfg",
            "-c", string.format("program %s verify reset exit", elf_unix),
        })
    end)
end)
