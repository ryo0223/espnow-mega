# SPDX-License-Identifier: Apache-2.0
CC        ?= cc
CFLAGS    ?= -O2 -Wall -Wextra -std=c11 -I../../components/espnow_mega_core/include
SAN_FLAGS ?= -O1 -g -Wall -Wextra -std=c11 -fno-omit-frame-pointer -fsanitize=address,undefined -I../../components/espnow_mega_core/include

CORE_SRCS  = pi_rx_core.c ../../components/espnow_mega_core/src/fec_rs2.c ../../components/espnow_mega_core/src/mega_vec_c.c
ELECT_SRCS = pi_rx_elect.c

.PHONY: all test test-san clean

all: pi_rx

pi_rx: pi_rx_main.c $(CORE_SRCS) $(ELECT_SRCS) pi_rx_core.h pi_rx_elect.h
	$(CC) $(CFLAGS) pi_rx_main.c $(CORE_SRCS) $(ELECT_SRCS) -o $@

test: test_pi_rx_core.c test_pi_rx_elect.c $(CORE_SRCS) $(ELECT_SRCS) pi_rx_core.h pi_rx_elect.h
	$(CC) $(CFLAGS) test_pi_rx_core.c $(CORE_SRCS) -o test_pi_rx_core
	./test_pi_rx_core
	$(CC) $(CFLAGS) test_pi_rx_elect.c $(CORE_SRCS) $(ELECT_SRCS) -o test_pi_rx_elect
	./test_pi_rx_elect
	python3 -B rx_udp_forwarder.py --selftest

test-san: test_pi_rx_core.c test_pi_rx_elect.c $(CORE_SRCS) $(ELECT_SRCS) pi_rx_core.h pi_rx_elect.h
	$(CC) $(SAN_FLAGS) test_pi_rx_core.c $(CORE_SRCS) -o test_pi_rx_core_san
	./test_pi_rx_core_san
	$(CC) $(SAN_FLAGS) test_pi_rx_elect.c $(CORE_SRCS) $(ELECT_SRCS) -o test_pi_rx_elect_san
	./test_pi_rx_elect_san
	python3 -B rx_udp_forwarder.py --selftest

clean:
	rm -f pi_rx test_pi_rx_core test_pi_rx_core_san test_pi_rx_elect test_pi_rx_elect_san
