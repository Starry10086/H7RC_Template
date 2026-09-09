-- 宿主机原生测试。协议层零 HAL 依赖，所以可以直接在开发机上编译运行。
--
--   cd tests
--   xmake && xmake run protocol_tests
--
-- 注意这是独立于固件的工程（固件用 gnu-rm 交叉工具链），不要在仓库根目录
-- 跑这个，也不要把它加进根 xmake.lua 的 target。
---@diagnostic disable: undefined-global

set_languages("c11", "c++20")

target("protocol_tests", function()
    set_kind("binary")
    set_default(true)

    add_files("protocol/test_main.cpp")

    -- COBS（纯 C，可移植）
    add_files("../third_party/nanocobs/cobs.c")
    add_includedirs("../third_party/nanocobs")

    -- 仓库根目录，让 #include "components/..." / "robot/..." 能用
    add_includedirs("..")

    add_cxflags("-Wall", "-Wextra", "-Werror")
    add_cxflags("-Wno-unused-parameter")
    -- packed 结构体的两个关键警告，必须保持零告警
    add_cxxflags("-Waddress-of-packed-member", "-Wcast-align")
end)
