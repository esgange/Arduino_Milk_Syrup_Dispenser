CXX ?= g++
CPPFLAGS := -Imotor_board_controller_2
CXXFLAGS := -std=c++11 -O1 -g -Wall -Wextra -Wpedantic -Werror -fsanitize=address,undefined -fno-omit-frame-pointer
CORE := motor_board_controller_2/Controller.cpp motor_board_controller_2/Protocol.cpp motor_board_controller_2/UsbConsole.cpp
ARDUINO_CLI ?= .tools/bin/arduino-cli
ARDUINO_CONFIG ?= .tools/arduino-cli.yaml

.PHONY: test compile
test: build/controller_tests
	./build/controller_tests
	python3 -m unittest discover -s tests -p 'test_usb*.py' -v

build/controller_tests: tests/controller_tests.cpp $(CORE) $(wildcard motor_board_controller_2/*.h)
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(CORE) $< -o $@

compile:
	$(ARDUINO_CLI) --config-file $(ARDUINO_CONFIG) compile --fqbn arduino:avr:mega:cpu=atmega2560 --warnings all --output-dir build/mega motor_board_controller_2
