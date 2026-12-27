# Native X5 build. Run deploy and the offline firmware replay on the development machine.
SHELL := /bin/bash
.SHELLFLAGS := -e -o pipefail -c
BOARD ?= root@192.168.1.12
REMOTE ?= /opt/cv_pipeline/ros2
JOBS ?= 2
X5 ?= ON
export ROS_LOCALHOST_ONLY := 1
export ROS_DOMAIN_ID ?= 73
ros := source /opt/ros/humble/setup.bash
runtime := $(ros) && source install/share/pathsentry/local_setup.bash

.PHONY: build test check-x5 run deploy stereo stereo-c10b check-stereo check-feedback
build:
	$(ros) && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
	    -DCMAKE_INSTALL_PREFIX="$(CURDIR)/install" -DBUILD_TESTING=ON -DPATHSENTRY_X5=$(X5) && \
	    cmake --build build -j$(JOBS) && cmake --install build

# Copy only the native entry point. It resolves the ROS installation next to it.
.PHONY: auto test-auto
auto: build
	install -m 755 build/run_auto_driving ./run_auto_driving

test-auto: auto
	$(runtime) && source /opt/c10b_control/setup.bash && \
	    cmake --build build --target bench_pty -j1 && ./build/bench_pty --auto

test: build
	$(runtime) && ctest --test-dir build --output-on-failure

# Optional offline check. Uses a local readback and Unicorn 2, never a serial port.
.PHONY: check-firmware
UNICORN_FLAGS ?= -lunicorn
CRYPTO_LIBS := $(if $(filter Darwin,$(shell uname -s)),,-lcrypto)
check-firmware:
	@test -f "$(READBACK)" || { echo 'Set READBACK to the local C10B image'; exit 2; }
	mkdir -p build/c10b
	$(CC) -std=c11 -Wall -Wextra -c 08_control/firmware/serial_guard.c -o build/c10b/guard.o
	$(CXX) -std=c++17 -Wall -Wextra -I08_control/include -I08_control/firmware \
	    08_control/tests/c10b_firmware.cpp 08_control/src/protocol.cpp build/c10b/guard.o \
	    $(UNICORN_FLAGS) $(CRYPTO_LIBS) -o build/c10b/c10b_firmware
	build/c10b/c10b_firmware "$(READBACK)"

# Offline only. No serial access. The intermediate ELF contains fragments.
.PHONY: check-c10b-image
ARM_PREFIX ?= arm-none-eabi-
check-c10b-image: check-firmware
	@set -e; d=$$(mktemp -d build/c10b/replay-XXXXXX); echo "Work directory $$d"; \
	    $(ARM_PREFIX)gcc -mcpu=cortex-m3 -mthumb -mfloat-abi=soft -Os -std=c11 -ffreestanding \
	    -fno-builtin -nostdlib -Wall -Wextra -Werror -Wl,--build-id=none,-Map=$$d/guard.map \
	    -T08_control/firmware/c10b_736fa0.ld 08_control/firmware/c10b_736fa0.c \
	    08_control/firmware/serial_guard.c -o $$d/fragments.elf; \
	    $(ARM_PREFIX)objdump -d $$d/fragments.elf >$$d/guard.dis; \
	    $(ARM_PREFIX)objcopy --dump-section .init_site=$$d/init --dump-section .rx_site=$$d/rx \
	    --dump-section .tick_site=$$d/tick --dump-section .guard=$$d/guard $$d/fragments.elf $$d/check.elf; \
	    build/c10b/c10b_firmware "$(READBACK)" --assemble "$$d" "$$d/candidate.bin"; \
	    build/c10b/c10b_firmware "$(READBACK)" "$$d/candidate.bin"

check-x5: test
	$(runtime) && ./build/test_pipeline x5

run:
	$(runtime) && exec ros2 launch pathsentry pipeline.launch.xml $(ARGS)

check-stereo: test
	$(runtime) && ./build/test_stereo x5

check-feedback: test
	$(runtime) && ROS_DOMAIN_ID=0 ./build/test_stereo c10b

# One closed-loop course, using a private virtual chassis. No serial port flag.
.PHONY: test-course
test-course: build
	$(runtime) && cmake --build build --target trial_ros -j1 && \
	    out=$$(mktemp -d build/course-XXXXXX) && echo "Course log $$out" && \
	    ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 ./build/trial_ros "$$out" \
	    10_planning/reports/course4_cells_20261226.csv 2>&1 | tee "$$out/run.log"

stereo:
	$(runtime) && exec ros2 launch pathsentry stereo.launch.xml $(ARGS)

stereo-c10b:
	$(runtime) && ROS_DOMAIN_ID=0 exec ros2 launch pathsentry stereo.launch.xml velocity:=/c10b/velocity

deploy:
	COPYFILE_DISABLE=1 tar --format=ustar --exclude=.DS_Store -czf - \
	    Makefile CMakeLists.txt package.xml README.md \
	    06_deploy/README.md 06_deploy/include 06_deploy/src 06_deploy/ros2 06_deploy/tests \
	    06_deploy/models/h2_raw_head.bin 07_location 08_control 09_communacation 10_planning 11_visualization | \
	    ssh $(BOARD) 'mkdir -p "$(REMOTE)" && cd "$(REMOTE)" && tar --no-same-owner -xzf -'
