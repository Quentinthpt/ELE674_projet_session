#ifndef MATERIEL_H
#define MATERIEL_H

#include <stdint.h>

#define ECRAN_W     320
#define ECRAN_H     240

#define COUL_NOIR   0x0000
#define COUL_MUR    0x001F
#define COUL_JOUEUR 0xFFE0
#define COUL_SORTIE 0x07E0
#define COUL_BLANC  0xFFFF
#define COUL_GRIS   0x7BEF
#define COUL_GRIS_F 0x2104
#define COUL_VERT   0x07E0
#define COUL_JAUNE  0xFFE0
#define COUL_ROUGE  0xF800

int materiel_init(void);
void materiel_fin(void);

void ecrire_pixel(int x, int y, uint16_t couleur);
void rect_plein(int x0, int y0, int x1, int y1, uint16_t c);
void rect_contour(int x0, int y0, int x1, int y1, uint16_t c);

uint32_t lire_edge(void);
void effacer_edge(uint32_t bits);
void maj_leds(unsigned int masque);
void maj_afficheurs(int coups, int secondes);
void eteindre_afficheurs(void);

#ifdef SIM
void sim_afficher_regs(void);
void sim_dump_vga(void);
#endif

#endif
