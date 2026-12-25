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
TEST_CODEC_OUT = test_codec_vec
TEST_CODEC_SRCS = tests/test_codec_vec.c components/codec_vec/src/codec_vec.c
TEST_SRCS    = tests/test_core.c \
               components/espnow_mega_core/src/mega_vec_c.c \
               components/espnow_mega_core/src/fec_rs2.c \
               components/espnow_mega_core/src/vid_pacing.c \
               components/espnow_mega_core/src/rate_ctrl.c \
               components/espnow_mega_core/src/chan_select.c \
               components/espnow_mega_core/src/bench_fec.c \
               components/espnow_mega_core/src/tx_tpc.c \
               components/espnow_mega_core/src/link_obs.c \
               components/espnow_mega_core/src/rt_cfg.c \
               components/espnow_mega_core/src/remote_cfg.c \
               components/espnow_mega_core/src/idle_sleep.c \
               components/espnow_mega_core/src/ota_proto.c \
               components/espnow_mega_core/src/ota_service.c \
               components/espnow_mega_core/src/mega_auth.c \
               components/espnow_mega_core/src/bcast_beacon.c \
	components/espnow_mega_core/src/bcast_adapt.c \
               components/espnow_mega_core/src/async_log.c \
               components/espnow_mega_core/src/rx_fb_trig.c \
               components/espnow_mega_core/src/simd_ab_metrics.c \
               components/espnow_mega_core/src/moq_now.c \
               tests/test_moq_now.c \
               espnow-live-video/main/vid_adapt.c \
               espnow-live-video/main/vid_flash_rec.c \
               esp32-p2p-bench/main/latency_stats.c \
               esp32-p2p-bench/main/tx_probe_acct.c \
               examples/still-photo-test/main/still_session.c

.PHONY: all test test-san test-codec test-codec-san clean

all: $(LIB_OUT) $(CLI_OUT)

$(LIB_OUT): $(LIB_OBJ)
	$(AR) rcs $@ $^

$(CLI_OUT): $(CLI_SRC) $(LIB_OUT)
	$(CC) $(CFLAGS) $< $(LIB_OUT) -o $@

%.o: %.c legacy/include/espnow.h
	$(CC) $(CFLAGS) -c $< -o $@

test: test-codec $(TEST_SRCS)
	$(CC) $(CFLAGS) -Icomponents/espnow_mega_core/include -Iespnow-live-video/main -Iesp32-p2p-bench/main -Iexamples/still-photo-test/main $(TEST_SRCS) -o $(TEST_OUT)
	./$(TEST_OUT)

test-san: test-codec-san $(TEST_SRCS)
	$(CC) $(SAN_FLAGS) -Icomponents/espnow_mega_core/include -Iespnow-live-video/main -Iesp32-p2p-bench/main -Iexamples/still-photo-test/main $(TEST_SRCS) -o $(TEST_SAN_OUT)
	./$(TEST_SAN_OUT)

test-codec: $(TEST_CODEC_SRCS)
	$(CC) $(CFLAGS) -Icomponents/codec_vec/include $(TEST_CODEC_SRCS) -o $(TEST_CODEC_OUT)
	./$(TEST_CODEC_OUT)

test-codec-san: $(TEST_CODEC_SRCS)
	$(CC) $(SAN_FLAGS) -Icomponents/codec_vec/include $(TEST_CODEC_SRCS) -o $(TEST_CODEC_OUT)_san
	./$(TEST_CODEC_OUT)_san

clean:
	rm -f $(LIB_OBJ) $(LIB_OUT) $(CLI_OUT) $(TEST_OUT) $(TEST_SAN_OUT) $(TEST_CODEC_OUT) $(TEST_CODEC_OUT)_san
