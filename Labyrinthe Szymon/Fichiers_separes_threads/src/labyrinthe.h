#ifndef LABYRINTHE_H
#define LABYRINTHE_H

#define W 31
#define H 15

#define MUR  '#'
#define VIDE ' '

#define SORTIE_X (W - 2)
#define SORTIE_Y (H - 2)

extern char maze[H][W + 1];
extern char trou[H][W];
extern int nb_trous;

int est_mur(int cx, int cy);
void generer(void);

#endif
