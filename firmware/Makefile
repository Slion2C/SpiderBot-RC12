# Host build of the C99 firmware reference. The board image is not produced here.
CC ?= gcc
CFLAGS := -std=c99 -O2 -Wall -Wextra -Werror
BUILD := build

ifeq ($(OS),Windows_NT)
MKDIR := if not exist $(BUILD) mkdir $(BUILD)
else
MKDIR := mkdir -p $(BUILD)
endif

.PHONY: all test template clean

all: $(BUILD)/test_c_interop.exe

$(BUILD)/test_c_interop.exe: spider_protocol.c spider_watchdog.c spider_kinematics.c test_c_interop.c spider_protocol.h spider_watchdog.h spider_kinematics.h
	$(MKDIR)
	$(CC) $(CFLAGS) spider_protocol.c spider_watchdog.c spider_kinematics.c test_c_interop.c -lm -o $@

$(BUILD)/freertos_tasks_template.o: freertos_tasks_template.c spider_protocol.h spider_watchdog.h spider_kinematics.h
	$(MKDIR)
	$(CC) $(CFLAGS) -c freertos_tasks_template.c -o $@

template: $(BUILD)/freertos_tasks_template.o

test: all template
	$(BUILD)/test_c_interop.exe --self-test

clean:
	$(RM) $(BUILD)/test_c_interop.exe $(BUILD)/freertos_tasks_template.o
