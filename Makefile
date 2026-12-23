# amigaos4-powermanagement Makefile
#
# Cross-compiling (adtools / amiga-ppc GCC):
#   make CC=/opt/amiga-ppc-16.2/bin/ppc-amigaos-gcc
# Package AmigaOS 4 LHA archive:
#   make amigaos4-lha CC=ppc-amigaos-gcc
# Host unit tests (macOS / Linux):
#   make test

CC      ?= ppc-amigaos-gcc
HOST_CC ?= cc
LHA     ?= lha
CROSS   := $(patsubst %gcc,%,$(CC))
STRIP   := $(CROSS)strip

CFLAGS  := -O2 -Wall -Wextra -Werror -std=gnu99 -mcpu=7450
LDFLAGS :=

TARGET      := build/PowerMgr
SRCS        := src/main.c src/pm_cpu.c src/pm_i2c.c src/pm_policy.c src/pm_machine.c src/pm_uni2c.c
OBJS        := $(patsubst src/%.c,build/%.o,$(SRCS))
PACKAGE_DIR := build/pkg/PowerMgr
PACKAGE_LHA := build/powermgr.lha

.PHONY: all clean test amigaos4-lha

all: $(TARGET)

build:
	mkdir -p build

build/%.o: src/%.c | build
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJS)
	$(CC) $(LDFLAGS) $(OBJS) -o $@
	$(STRIP) --strip-unneeded $@

amigaos4-lha: $(TARGET)
	@rm -rf "$(PACKAGE_DIR)" "$(PACKAGE_LHA)"
	@mkdir -p "$(PACKAGE_DIR)/C"
	@cp "$(TARGET)" "$(PACKAGE_DIR)/C/PowerMgr"
	@cp docs/PowerMgr_OS4.readme "$(PACKAGE_DIR)/README.txt"
	@cp README.md "$(PACKAGE_DIR)/README.md"
	@cp LICENSE "$(PACKAGE_DIR)/LICENSE"
	@(cd build/pkg && $(LHA) -aq "$(CURDIR)/$(PACKAGE_LHA)" PowerMgr)
	@echo "LHA archive ready: $(PACKAGE_LHA)"

test: | build
	$(HOST_CC) -O2 -Wall -Wextra -Werror -std=gnu99 \
		tests/test_policy.c src/pm_policy.c src/pm_machine.c -o build/test_policy
	./build/test_policy

clean:
	rm -rf build
