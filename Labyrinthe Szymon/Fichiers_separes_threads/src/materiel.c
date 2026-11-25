#include "materiel.h"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>

#define LW_BRIDGE_BASE   0xFF200000u
#define LW_BRIDGE_SPAN   0x00001000u
#define LEDR_OFFSET      0x00
#define HEX3_0_OFFSET    0x20
#define HEX5_4_OFFSET    0x30
#define KEY_EDGE_OFFSET  0x5C

#define PIXEL_BASE       0xC8000000u
#define PIXEL_SPAN       0x00040000u

static volatile uint8_t *lw_bridge = NULL;
static volatile uint8_t *pixel_buf = NULL;

#define REG32(off) (*(volatile uint32_t *)(lw_bridge + (off)))

static const uint8_t SEG[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F };

int materiel_init(void)
{
#ifdef SIM
    lw_bridge = calloc(1, LW_BRIDGE_SPAN);
    pixel_buf = calloc(1, PIXEL_SPAN);
    return (lw_bridge && pixel_buf) ? 0 : -1;
#else
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open /dev/mem (executer en root ?)");
        return -1;
    }
    void *lw = mmap(NULL, LW_BRIDGE_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, LW_BRIDGE_BASE);
    void *px = mmap(NULL, PIXEL_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, PIXEL_BASE);
    close(fd);
    if (lw == MAP_FAILED || px == MAP_FAILED) {
        perror("mmap");
        return -1;
    }
    lw_bridge = lw;
    pixel_buf = px;
    return 0;
#endif
}

void materiel_fin(void)
{
#ifndef SIM
    if (lw_bridge) munmap((void *)lw_bridge, LW_BRIDGE_SPAN);
    if (pixel_buf) munmap((void *)pixel_buf, PIXEL_SPAN);
#else
    free((void *)lw_bridge);
    free((void *)pixel_buf);
#endif
}

void ecrire_pixel(int x, int y, uint16_t couleur)
{
    *(volatile uint16_t *)(pixel_buf + ((unsigned)y << 10) + ((unsigned)x << 1)) = couleur;
}

void rect_plein(int x0, int y0, int x1, int y1, uint16_t c)
{
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++)
            ecrire_pixel(x, y, c);
}

void rect_contour(int x0, int y0, int x1, int y1, uint16_t c)
{
    for (int x = x0; x <= x1; x++) { ecrire_pixel(x, y0, c); ecrire_pixel(x, y1, c); }
    for (int y = y0; y <= y1; y++) { ecrire_pixel(x0, y, c); ecrire_pixel(x1, y, c); }
}

uint32_t lire_edge(void)
{
    return REG32(KEY_EDGE_OFFSET) & 0xFu;
}

void effacer_edge(uint32_t bits)
{
#ifdef SIM
    REG32(KEY_EDGE_OFFSET) &= ~bits;
#else
    REG32(KEY_EDGE_OFFSET) = bits;
#endif
}

void maj_leds(unsigned int masque)
{
    REG32(LEDR_OFFSET) = masque & 0x3FFu;
}

void maj_afficheurs(int coups, int secondes)
{
    coups %= 10000;
    secondes %= 100;

    REG32(HEX3_0_OFFSET) = ((uint32_t)SEG[(coups / 1000) % 10] << 24) |
                           ((uint32_t)SEG[(coups / 100) % 10]  << 16) |
                           ((uint32_t)SEG[(coups / 10) % 10]   << 8)  |
                            (uint32_t)SEG[coups % 10];
    REG32(HEX5_4_OFFSET) = ((uint32_t)SEG[secondes / 10] << 8) | (uint32_t)SEG[secondes % 10];
}

void eteindre_afficheurs(void)
{
    REG32(HEX3_0_OFFSET) = 0;
    REG32(HEX5_4_OFFSET) = 0;
}

#ifdef SIM
void sim_afficher_regs(void)
{
    printf("[SIM] LEDR=0x%03X HEX3_0=0x%08X HEX5_4=0x%04X\n",
           (unsigned)REG32(LEDR_OFFSET), (unsigned)REG32(HEX3_0_OFFSET),
           (unsigned)REG32(HEX5_4_OFFSET));
}

void sim_dump_vga(void)
{
    const char *chemin = getenv("MAZE_VGA_DUMP");
    if (!chemin)
        return;
    FILE *f = fopen(chemin, "wb");
    if (!f)
        return;
    fprintf(f, "P6\n%d %d\n255\n", ECRAN_W, ECRAN_H);
    for (int y = 0; y < ECRAN_H; y++)
        for (int x = 0; x < ECRAN_W; x++) {
            uint16_t v = *(volatile uint16_t *)(pixel_buf + ((unsigned)y << 10) + ((unsigned)x << 1));
            fputc(((v >> 11) & 31) * 255 / 31, f);
            fputc(((v >> 5) & 63) * 255 / 63, f);
            fputc((v & 31) * 255 / 31, f);
        }
    fclose(f);
}
#endif
