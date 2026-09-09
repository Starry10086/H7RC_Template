# 上位机链路交互式联调台（macOS / Linux）。
#
#   make
#   ./host_link_console /dev/cu.usbmodem1234        # macOS
#   ./host_link_console /dev/serial/by-id/usb-...   # Linux
#
# include 路径指回仓库根目录：这个工具用的就是固件那份协议代码，
# 不存在第二份手抄的定义。
#
# 重要：nanocobs 的 cobs.c 必须用 C 编译器编译，不能当 C++ 编。它里面用了
# C99 复合字面量（&(type){...}），那是合法 C 但不是合法 C++。ROS2 包的
# CMakeLists 里也要注意这点。

REPO_ROOT := ../..

CC       ?= cc
CXX      ?= c++

INCLUDES := -I$(REPO_ROOT) -I$(REPO_ROOT)/third_party/nanocobs
WARNINGS := -Wall -Wextra -Wno-unused-parameter

CFLAGS   := -std=c11 -O2 $(WARNINGS) $(INCLUDES)
CXXFLAGS := -std=c++20 -O2 $(WARNINGS) $(INCLUDES) \
            -Waddress-of-packed-member -Wcast-align

TARGET  := host_link_console
OBJECTS := host_link_console.o cobs.o

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJECTS)
	$(CXX) $(OBJECTS) -o $@

host_link_console.o: host_link_console.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

# cobs.c 用 C 编译器
cobs.o: $(REPO_ROOT)/third_party/nanocobs/cobs.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TARGET) $(OBJECTS)
