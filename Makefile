CC      ?= gcc
AR      ?= ar
CFLAGS  ?= -Wall -Wextra -O2 -Iinclude

LIB_SRC  = src/espnow.c
LIB_OBJ  = $(LIB_SRC:.c=.o)
LIB_OUT  = libespnow.a

CLI_SRC  = examples/cli.c
CLI_OUT  = espnow-cli

.PHONY: all clean

all: $(LIB_OUT) $(CLI_OUT)

$(LIB_OUT): $(LIB_OBJ)
	$(AR) rcs $@ $^

$(CLI_OUT): $(CLI_SRC) $(LIB_OUT)
	$(CC) $(CFLAGS) $< $(LIB_OUT) -o $@

%.o: %.c include/espnow.h
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(LIB_OBJ) $(LIB_OUT) $(CLI_OUT)
