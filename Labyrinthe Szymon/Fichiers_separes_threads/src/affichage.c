#include "affichage.h"
#include "materiel.h"
#include "labyrinthe.h"
#include "physique.h"
#include "accel.h"
#include <stdio.h>

#define CELLULE      10
#define MAZE_X0      ((ECRAN_W - W * CELLULE) / 2)
#define MAZE_Y0      ((ECRAN_H - H * CELLULE) / 2)

#define IND_DEMI     20
#define IND_CX       (ECRAN_W / 2)
#define IND_CY       (IND_DEMI + 2)
#define IND_ECHELLE  17.0f

#define BILLE_PX     3

static int ind_dernier_bx = -1000, ind_dernier_by = -1000;
static uint16_t ind_derniere_coul = 0;
static int bille_ox = -1000, bille_oy = -1000;

static float absf(float v) { return v < 0 ? -v : v; }

void maj_indicateur(int force)
{
    const int lim = IND_DEMI - 3;
    float fx, fy;
    accel_lire_filtre(&fx, &fy);

    int dx = (int)(fx * IND_ECHELLE + (fx >= 0 ? 0.5f : -0.5f));
    int dy = (int)(fy * IND_ECHELLE + (fy >= 0 ? 0.5f : -0.5f));

    if (dx > lim) dx = lim;
    if (dx < -lim) dx = -lim;
    if (dy > lim) dy = lim;
    if (dy < -lim) dy = -lim;

    float ax = absf(fx), ay = absf(fy);
    float mag = ax > ay ? ax : ay;
    uint16_t coul = mag < seuil_g ? COUL_VERT : (mag > seuil_g * 2.2f ? COUL_ROUGE : COUL_JAUNE);

    int bx = IND_CX + dx, by = IND_CY + dy;
    if (!force && bx == ind_dernier_bx && by == ind_dernier_by && coul == ind_derniere_coul)
        return;
    ind_dernier_bx = bx;
    ind_dernier_by = by;
    ind_derniere_coul = coul;

    const int x0 = IND_CX - IND_DEMI, x1 = IND_CX + IND_DEMI;
    const int y0 = IND_CY - IND_DEMI, y1 = IND_CY + IND_DEMI;
    rect_plein(x0, y0, x1, y1, COUL_NOIR);
    rect_contour(x0, y0, x1, y1, COUL_BLANC);
    for (int x = x0 + 1; x < x1; x++) ecrire_pixel(x, IND_CY, COUL_GRIS);
    for (int y = y0 + 1; y < y1; y++) ecrire_pixel(IND_CX, y, COUL_GRIS);
    int d = (int)(seuil_g * IND_ECHELLE + 0.5f);
    rect_contour(IND_CX - d, IND_CY - d, IND_CX + d, IND_CY + d, COUL_GRIS);
    rect_plein(bx - 2, by - 2, bx + 2, by + 2, coul);
}

static void dessiner_trou(int cx, int cy)
{
    const int x0 = MAZE_X0 + cx * CELLULE, y0 = MAZE_Y0 + cy * CELLULE;

    for (int y = 0; y < CELLULE; y++)
        for (int x = 0; x < CELLULE; x++) {
            float dx = x - 4.5f, dy = y - 4.5f;
            float r2 = dx * dx + dy * dy;
            uint16_t c = COUL_NOIR;
            if (r2 <= 20.25f)
                c = (r2 > 12.0f) ? COUL_GRIS : COUL_GRIS_F;
            ecrire_pixel(x0 + x, y0 + y, c);
        }
}

static void dessiner_cellule(int cx, int cy)
{
    const int x0 = MAZE_X0 + cx * CELLULE, y0 = MAZE_Y0 + cy * CELLULE;

    if (maze[cy][cx] == MUR)
        rect_plein(x0, y0, x0 + CELLULE - 1, y0 + CELLULE - 1, COUL_MUR);
    else if (cx == SORTIE_X && cy == SORTIE_Y)
        rect_plein(x0, y0, x0 + CELLULE - 1, y0 + CELLULE - 1, COUL_SORTIE);
    else if (trou[cy][cx])
        dessiner_trou(cx, cy);
    else
        rect_plein(x0, y0, x0 + CELLULE - 1, y0 + CELLULE - 1, COUL_NOIR);
}

void maj_bille_vga(void)
{
    Bille b;
    jeu_lire_bille(&b);
    int ox = (int)(b.x * CELLULE), oy = (int)(b.y * CELLULE);

    if (ox == bille_ox && oy == bille_oy)
        return;

    if (bille_ox > -1000) {
        int minx = bille_ox - BILLE_PX - 1, maxx = bille_ox + BILLE_PX + 1;
        int miny = bille_oy - BILLE_PX - 1, maxy = bille_oy + BILLE_PX + 1;
        int cx0 = (minx < 0 ? 0 : minx) / CELLULE, cx1 = maxx / CELLULE;
        int cy0 = (miny < 0 ? 0 : miny) / CELLULE, cy1 = maxy / CELLULE;
        if (cx1 > W - 1) cx1 = W - 1;
        if (cy1 > H - 1) cy1 = H - 1;
        for (int cy = cy0; cy <= cy1; cy++)
            for (int cx = cx0; cx <= cx1; cx++)
                dessiner_cellule(cx, cy);
    }

    for (int dy = -BILLE_PX; dy <= BILLE_PX; dy++)
        for (int dx = -BILLE_PX; dx <= BILLE_PX; dx++)
            if (dx * dx + dy * dy <= BILLE_PX * BILLE_PX + 1)
                ecrire_pixel(MAZE_X0 + ox + dx, MAZE_Y0 + oy + dy, COUL_JOUEUR);

    bille_ox = ox;
    bille_oy = oy;
}

static void dessiner_vies(void)
{
    for (int i = 0; i < vies_init; i++)
        rect_plein(8 + i * 12, 8, 8 + i * 12 + 8, 16, i < vies ? COUL_ROUGE : COUL_GRIS_F);
}

void dessiner_scene(void)
{
    for (int y = 0; y < ECRAN_H; y++)
        for (int x = 0; x < ECRAN_W; x++) {
            if (x >= IND_CX - IND_DEMI && x <= IND_CX + IND_DEMI &&
                y >= IND_CY - IND_DEMI && y <= IND_CY + IND_DEMI)
                continue;
            ecrire_pixel(x, y, COUL_NOIR);
        }

    for (int cy = 0; cy < H; cy++)
        for (int cx = 0; cx < W; cx++)
            dessiner_cellule(cx, cy);

    dessiner_vies();
    maj_indicateur(1);
    bille_ox = bille_oy = -1000;
    maj_bille_vga();
}

void afficher_console(long maintenant)
{
    Bille b;
    jeu_lire_bille(&b);

    printf("\033[H\033[J");
    printf("=== LABYRINTHE A BILLE DE1-SoC [MULTITHREAD] ===  (c = recalibrer ; q = quitter)\n");
    if (opt_sim_tilt) {
        float tx, ty;
        accel_lire_tilt(&tx, &ty);
        printf("Carte simulee : X=%+.2f g  Y=%+.2f g   (w/a/s/d incline, x = a plat)\n", tx, ty);
    } else {
        float fx, fy;
        accel_lire_filtre(&fx, &fy);
        printf("Accelerometre : X=%+.2f g  Y=%+.2f g\n", fx, fy);
    }
    printf("Vies : %d/%d   Cases : %d   Temps : %d s   Vitesse : %+.1f / %+.1f\n\n",
           vies, vies_init, coups, secondes, b.vx, b.vy);

    int bx = (int)b.x, by = (int)b.y;
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            char c = maze[y][x];
            if (c != MUR && trou[y][x])
                c = 'O';
            if (x == SORTIE_X && y == SORTIE_Y)
                c = 'E';
            if (x == bx && y == by)
                c = '@';
            putchar(c);
        }
        putchar('\n');
    }

    char msg[80];
    jeu_lire_message(msg, sizeof(msg), maintenant);
    if (msg[0] != '\0')
        printf("\n%s\n", msg);

#ifdef SIM
    sim_afficher_regs();
#endif
    fflush(stdout);
}
