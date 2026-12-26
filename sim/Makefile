# DangyDrv firmware simulation on a PC: make && ./dangydrv_sim
FW  = ../firmware
SRC = test_main.c hal_sim.c $(FW)/src/main.c $(wildcard $(FW)/src/core/*.c) $(wildcard $(FW)/src/comm/*.c)
CFLAGS = -O2 -g -std=gnu11 -Wall -Wextra -Wno-unused-parameter -DDANGYDRV_SIM -I. -I$(FW)/inc

dangydrv_sim: $(SRC) $(wildcard $(FW)/inc/*.h) sim.h
	$(CC) $(CFLAGS) $(SRC) -lm -o $@

clean:
	rm -f dangydrv_sim dangydrv_server

SRV_SRC = sim_server.c hal_sim.c $(FW)/src/main.c $(wildcard $(FW)/src/core/*.c) $(wildcard $(FW)/src/comm/*.c)
dangydrv_server: $(SRV_SRC) $(wildcard $(FW)/inc/*.h) sim.h
	$(CC) $(CFLAGS) $(SRV_SRC) -lm -o $@

all: dangydrv_sim dangydrv_server
