# USB CDC 上下行链路测试工具（macOS / Linux）。
#
#   make
#   ./usb_link_test /dev/cu.usbmodemXXXX

REPO_ROOT := ../..
CC       ?= cc
CXX      ?= c++

INCLUDES := -I$(REPO_ROOT) -I$(REPO_ROOT)/third_party/nanocobs
WARNINGS := -Wall -Wextra -Wno-unused-parameter
CFLAGS   := -std=c11 -O2 $(WARNINGS) $(INCLUDES)
CXXFLAGS := -std=c++20 -O2 $(WARNINGS) -Werror $(INCLUDES) \
            -Waddress-of-packed-member -Wcast-align

TARGET  := usb_link_test
OBJECTS := usb_link_test.o cobs.o

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJECTS)
	$(CXX) $(OBJECTS) -o $@

usb_link_test.o: usb_link_test.cpp control_commands.hpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

cobs.o: $(REPO_ROOT)/third_party/nanocobs/cobs.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TARGET) $(OBJECTS)
