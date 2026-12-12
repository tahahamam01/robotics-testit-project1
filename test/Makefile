CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -Werror -Imock

test: test_delivery_gripper
	./test_delivery_gripper

test_delivery_gripper: test_delivery_gripper.cpp ../firmware/delivery_gripper/delivery_gripper.ino mock/Arduino.h mock/Servo.h
	$(CXX) $(CXXFLAGS) -x c++ test_delivery_gripper.cpp -o $@

clean:
	rm -f test_delivery_gripper

.PHONY: test clean
