CXX ?= g++
CPPFLAGS := -Imotor_board_controller_2
CXXFLAGS := -std=c++11 -O1 -g -Wall -Wextra -Wpedantic -Werror -fsanitize=address,undefined -fno-omit-frame-pointer
CORE := motor_board_controller_2/Controller.cpp motor_board_controller_2/Protocol.cpp motor_board_controller_2/UsbConsole.cpp
ARDUINO_CLI ?= .tools/bin/arduino-cli
ARDUINO_CONFIG ?= .tools/arduino-cli.yaml

.PHONY: test stress compile
test: build/controller_tests build/firmware_tests test-wand
	python3 tools/export_firmware.py --check
	cmp motor_board_controller_2/ScaleProtocol.h dispenser_slave_scale_feedback/ScaleProtocol.h
	./build/controller_tests
	./build/firmware_tests
	python3 -m unittest discover -s tests -p 'test_usb*.py' -v

stress: build/controller_tests
	./build/controller_tests --stress

build/controller_tests: tests/controller_tests.cpp $(CORE) $(wildcard motor_board_controller_2/*.h)
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(CORE) $< -o $@

build/firmware_tests: tests/firmware_tests.cpp $(CORE) $(wildcard motor_board_controller_2/*.h motor_board_controller_2/*.ino dispenser_slave_scale_feedback/*.ino dispenser_slave_scale_feedback/*.h tests/arduino/*.h tests/arduino/avr/*.h)
	mkdir -p build
	$(CXX) $(CPPFLAGS) -Itests/arduino $(CXXFLAGS) $(CORE) $< -o $@

.PHONY: test-wand
test-wand: build/wand_tests
	./build/wand_tests

build/wand_tests: tests/wand_tests.cpp tests/arduino/Arduino.h $(wildcard steam_wand_modbusRTU_slave/*.ino steam_wand_modbusRTU_slave/*.h)
	mkdir -p build
	$(CXX) -Itests/arduino $(CXXFLAGS) -no-pie $< -o $@

compile:
	$(ARDUINO_CLI) --config-file $(ARDUINO_CONFIG) compile --fqbn arduino:avr:mega:cpu=atmega2560 --warnings all --output-dir build/mega motor_board_controller_2

# Nano Every uses the normal Arduino CLI library/core directories.
GATEWAY := CAN_Modbus_Gateway
GATEWAY_SRC := tests/gateway_tests.cpp $(wildcard $(GATEWAY)/*.cpp) $(filter-out %UsbConsole.cpp,$(CORE))
GATEWAY_DEPS := $(GATEWAY_SRC) steam_wand_modbusRTU_slave/TemperatureReading.h $(wildcard $(GATEWAY)/*.h tests/gateway/*.h motor_board_controller_2/*.h)
GATEWAY_TESTS := build/gateway-default build/gateway-uart build/gateway-write build/gateway-retry build/gateway-loopback build/gateway-bench

.PHONY: test-gateway compile-gateway compile-wand
test-gateway: $(GATEWAY_TESTS)
	@for t in $^; do echo "$$t"; ./$$t || exit 1; done

build/gateway-uart: FLAGS = -DRS485_TX_ON_D0=0
build/gateway-write: FLAGS = -DENABLE_MODBUS_WRITES=1
build/gateway-retry: FLAGS = -DREAD_RETRIES=1 -DENABLE_MODBUS_WRITES=1
build/gateway-loopback: FLAGS = -DCAN_LOOPBACK=1
build/gateway-bench: FLAGS = -DBENCH_MODE=1
$(GATEWAY_TESTS): $(GATEWAY_DEPS)
	mkdir -p build
	$(CXX) -Itests/gateway $(CXXFLAGS) -no-pie $(FLAGS) $(GATEWAY_SRC) -o $@

compile-gateway:
	$(ARDUINO_CLI) compile --fqbn arduino:megaavr:nona4809 --warnings all --output-dir build/gateway $(GATEWAY)

compile-wand:
	$(ARDUINO_CLI) compile --fqbn arduino:megaavr:nona4809 --warnings all --output-dir build/wand steam_wand_modbusRTU_slave
