/*
key_launcher.c - le programme permettant de lancer et redemarrer le jeu en utilisant le bouton KEY1 de DE1-SoC
*/

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/wait.h>

#define LW_BRIDGE_BASE   0xFF200000u
#define LW_BRIDGE_SPAN   0x00020000u
#define KEY_DATA_OFFSET  0x100C0u
#define KEY_EDGE_OFFSET  0x100CCu

int main(void)
{
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem"); return 1; }

    volatile uint8_t *lw = mmap(NULL, LW_BRIDGE_SPAN, PROT_READ | PROT_WRITE,
                                MAP_SHARED, fd, LW_BRIDGE_BASE);
    close(fd);
    if (lw == MAP_FAILED) { perror("mmap"); return 1; }

    volatile uint32_t *key_data = (volatile uint32_t *)(lw + KEY_DATA_OFFSET);
    volatile uint32_t *key_edge = (volatile uint32_t *)(lw + KEY_EDGE_OFFSET);

    /* Effacer les fronts precedents et memoriser l'etat au repos */
    *key_edge = 0xFu;
    uint32_t prev = *key_data & 0xFu;

    while (1) {
        uint32_t cur  = *key_data & 0xFu;
        uint32_t edge = *key_edge & 0xFu;
        uint32_t fall = prev & ~cur;
        prev = cur;

        /* Appui sur KEY1 (bit 0x2) */
        if ((edge & 0x2u) || (fall & 0x2u)) {
            *key_edge = 0x2u; /* acquitter l'edgecapture */

            pid_t pid = fork();
            if (pid == 0) {
                /* Processus fils : lance le jeu */
                execl("/root/maze", "maze", (char *)NULL);
                _exit(1);
            } else if (pid > 0) {
                /* Attend la fin de la partie avant de re-ecouter KEY1 */
                waitpid(pid, NULL, 0);
                *key_edge = 0xFu;
                prev = *key_data & 0xFu;
            }
        }
        usleep(50000); /* scrutation toutes les 50 ms (CPU quasi nul) */
    }
    return 0;
}
