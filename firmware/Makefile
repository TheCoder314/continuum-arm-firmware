# Host tests for the portable firmware (no board needed):  make test
CC ?= gcc
CFLAGS = -O2 -Wall -Wextra -std=c99 -D_DEFAULT_SOURCE -ICore/Inc
PORTABLE = Core/Src/arm_task.c Core/Src/arm_sensors.c Core/Src/arm_protocol.c Core/Src/servo_loop.c

test: test/test_servo_loop test/test_arm_task
	./test/test_servo_loop && ./test/test_arm_task

test/test_servo_loop: test/test_servo_loop.c Core/Src/servo_loop.c
	$(CC) $(CFLAGS) -o $@ $^ -lm
test/test_arm_task: test/test_arm_task.c $(PORTABLE)
	$(CC) $(CFLAGS) -o $@ $^ -lm
clean:
	rm -f test/test_servo_loop test/test_arm_task
.PHONY: test clean
