#include "physique.h"
#include "labyrinthe.h"
#include "accel.h"

#define RAYON_BILLE   0.30f
#define RAYON_TROU    0.38f
#define ACCEL_CASES   20.0f
#define VITESSE_MAX    8.0f
#define FROTTEMENT     0.0f
#define REBOND         0.0f
#define PAS_MAX_S      0.01f

Bille bille;

static float absf(float v) { return v < 0 ? -v : v; }

void bille_depart(void)
{
    bille.x = 1.5f;
    bille.y = 1.5f;
    bille.vx = bille.vy = 0.0f;
}

static float apres_zone_morte(float g)
{
    float a = absf(g);
    if (a <= seuil_g)
        return 0.0f;
    return (g > 0 ? 1.0f : -1.0f) * (a - seuil_g);
}

float limiter(float v, float m)
{
    return v > m ? m : (v < -m ? -m : v);
}

static ResultatPas physique_sous_pas(float h, float gx, float gy)
{
    bille.vx += ACCEL_CASES * apres_zone_morte(gx) * h;
    bille.vy += ACCEL_CASES * apres_zone_morte(gy) * h;
    bille.vx -= bille.vx * FROTTEMENT * h;
    bille.vy -= bille.vy * FROTTEMENT * h;
    bille.vx = limiter(bille.vx, VITESSE_MAX);
    bille.vy = limiter(bille.vy, VITESSE_MAX);

    float nx = bille.x + bille.vx * h;
    if (bille.vx != 0.0f) {
        float sonde = nx + (bille.vx > 0 ? RAYON_BILLE : -RAYON_BILLE);
        int cx = (int)sonde, cy = (int)bille.y;
        if (est_mur(cx, cy)) {
            nx = bille.vx > 0 ? cx - RAYON_BILLE - 0.001f : cx + 1 + RAYON_BILLE + 0.001f;
            bille.vx = -bille.vx * REBOND;
        }
    }
    bille.x = nx;

    float ny = bille.y + bille.vy * h;
    if (bille.vy != 0.0f) {
        float sonde = ny + (bille.vy > 0 ? RAYON_BILLE : -RAYON_BILLE);
        int cx = (int)bille.x, cy = (int)sonde;
        if (est_mur(cx, cy)) {
            ny = bille.vy > 0 ? cy - RAYON_BILLE - 0.001f : cy + 1 + RAYON_BILLE + 0.001f;
            bille.vy = -bille.vy * REBOND;
        }
    }
    bille.y = ny;

    int cx = (int)bille.x, cy = (int)bille.y;
    if (cx == SORTIE_X && cy == SORTIE_Y)
        return PAS_SORTIE;
    if (trou[cy][cx]) {
        float dx = bille.x - (cx + 0.5f), dy = bille.y - (cy + 0.5f);
        if (dx * dx + dy * dy < RAYON_TROU * RAYON_TROU)
            return PAS_TROU;
    }
    return PAS_OK;
}

ResultatPas physique(float dt, float gx, float gy)
{
    int n = (int)(dt / PAS_MAX_S) + 1;
    float h = dt / n;

    for (int i = 0; i < n; i++) {
        ResultatPas r = physique_sous_pas(h, gx, gy);
        if (r != PAS_OK)
            return r;
    }
    return PAS_OK;
}
