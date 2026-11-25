#ifndef PHYSIQUE_H
#define PHYSIQUE_H

typedef struct {
    float x, y;
    float vx, vy;
} Bille;

typedef enum { PAS_OK, PAS_TROU, PAS_SORTIE } ResultatPas;

extern Bille bille;

float limiter(float v, float m);
void bille_depart(void);
ResultatPas physique(float dt, float gx, float gy);

#endif
