CC      ?= gcc
AR      ?= ar
CFLAGS  ?= -Wall -Wextra -O2 -Ilegacy/include
SAN_FLAGS ?= -Wall -Wextra -O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -Ilegacy/include

LIB_SRC  = legacy/src/espnow.c
LIB_OBJ  = $(LIB_SRC:.c=.o)
LIB_OUT  = libespnow.a

CLI_SRC  = legacy/examples/cli.c
CLI_OUT  = espnow-cli

TEST_OUT     = test_core
TEST_SAN_OUT = test_core_san
TEST_SRCS    = tests/test_core.c \
               components/espnow_mega_core/fec_rs2.c \
               components/espnow_mega_core/vid_pacing.c \
               components/espnow_mega_core/rate_ctrl.c \
               components/espnow_mega_core/chan_select.c \
               components/espnow_mega_core/bench_fec.c \
               components/espnow_mega_core/tx_tpc.c \
               components/espnow_mega_core/link_obs.c \
               components/espnow_mega_core/rt_cfg.c \
               components/espnow_mega_core/remote_cfg.c \
               components/espnow_mega_core/idle_sleep.c \
               components/espnow_mega_core/ota_proto.c \
               components/espnow_mega_core/ota_service.c \
               components/espnow_mega_core/mega_auth.c \
               components/espnow_mega_core/async_log.c \
               components/espnow_mega_core/rx_fb_trig.c \
               espnow-live-video/main/vid_adapt.c \
               espnow-live-video/main/vid_flash_rec.c \
               esp32-p2p-bench/main/latency_stats.c \
               esp32-p2p-bench/main/tx_probe_acct.c \
               examples/still-photo-test/main/still_session.c

.PHONY: all test test-san clean

all: $(LIB_OUT) $(CLI_OUT)

$(LIB_OUT): $(LIB_OBJ)
	$(AR) rcs $@ $^

$(CLI_OUT): $(CLI_SRC) $(LIB_OUT)
	$(CC) $(CFLAGS) $< $(LIB_OUT) -o $@

%.o: %.c legacy/include/espnow.h
	$(CC) $(CFLAGS) -c $< -o $@

test: $(TEST_SRCS)
	$(CC) $(CFLAGS) -Icomponents/espnow_mega_core -Iespnow-live-video/main -Iesp32-p2p-bench/main -Iexamples/still-photo-test/main $(TEST_SRCS) -o $(TEST_OUT)
	./$(TEST_OUT)

test-san: $(TEST_SRCS)
	$(CC) $(SAN_FLAGS) -Icomponents/espnow_mega_core -Iespnow-live-video/main -Iesp32-p2p-bench/main -Iexamples/still-photo-test/main $(TEST_SRCS) -o $(TEST_SAN_OUT)
	./$(TEST_SAN_OUT)

clean:
	rm -f $(LIB_OBJ) $(LIB_OUT) $(CLI_OUT) $(TEST_OUT) $(TEST_SAN_OUT)
