CC_ARM = arm-linux-gnueabihf-gcc
CC_SIM = gcc
CFLAGS = -Wall -Wextra -O2 -pthread

SRCS = main.c materiel.c accel.c labyrinthe.c physique.c affichage.c entrees.c

all: maze_accel

maze_accel: $(SRCS)
	$(CC_ARM) $(CFLAGS) $(SRCS) -o maze_accel

sim: $(SRCS)
	$(CC_SIM) -DSIM $(CFLAGS) $(SRCS) -o maze_sim

clean:
	rm -f maze_accel maze_sim
