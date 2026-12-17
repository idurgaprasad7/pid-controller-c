CC      ?= gcc
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -O2 -Isrc
SRC      = src/pid.c src/plant.c

.PHONY: all test analyze b2b clean
all: sim test_pid

sim: $(SRC) src/sim.c src/config.h
	$(CC) $(CFLAGS) $(SRC) src/sim.c -o $@

test_pid: $(SRC) tests/test_pid.c src/config.h
	$(CC) $(CFLAGS) $(SRC) tests/test_pid.c -lm -o $@

test: test_pid b2b
	./test_pid

analyze:
	$(CC) $(CFLAGS) -fanalyzer -c $(SRC) src/sim.c
	rm -f *.o

b2b: sim
	./sim > out.csv
	python3 model/reference_model.py out.csv

clean:
	rm -f sim test_pid out.csv *.o
