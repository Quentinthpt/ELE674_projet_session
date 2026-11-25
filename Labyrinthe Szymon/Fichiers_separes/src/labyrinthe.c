#include "labyrinthe.h"
#include <stdlib.h>
#include <string.h>

char maze[H][W + 1];
char trou[H][W];
int nb_trous = 10;

int est_mur(int cx, int cy)
{
    return cx < 0 || cy < 0 || cx >= W || cy >= H || maze[cy][cx] == MUR;
}

static int plus_court_chemin(int *chx, int *chy)
{
    static int prev[H][W];
    static int file[W * H];
    static const int dx[4] = { 0, 1, 0, -1 };
    static const int dy[4] = { -1, 0, 1, 0 };
    int tete = 0, queue = 0;

    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
            prev[y][x] = -2;

    prev[1][1] = -1;
    file[queue++] = 1 * W + 1;
    while (tete < queue) {
        int cur = file[tete++];
        int cx = cur % W, cy = cur / W;
        if (cx == SORTIE_X && cy == SORTIE_Y)
            break;
        for (int d = 0; d < 4; d++) {
            int nx = cx + dx[d], ny = cy + dy[d];
            if (!est_mur(nx, ny) && !trou[ny][nx] && prev[ny][nx] == -2) {
                prev[ny][nx] = cur;
                file[queue++] = ny * W + nx;
            }
        }
    }
    if (prev[SORTIE_Y][SORTIE_X] == -2)
        return -1;

    int n = 0;
    for (int c = SORTIE_Y * W + SORTIE_X; c != -1; c = prev[c / W][c % W])
        n++;
    if (chx && chy) {
        int i = n - 1;
        for (int c = SORTIE_Y * W + SORTIE_X; c != -1; c = prev[c / W][c % W], i--) {
            chx[i] = c % W;
            chy[i] = c / W;
        }
    }
    return n;
}

static int libre(int cx, int cy)
{
    return !est_mur(cx, cy) && !trou[cy][cx];
}

static int interieur(int cx, int cy)
{
    return cx >= 1 && cx <= W - 2 && cy >= 1 && cy <= H - 2;
}

static int poche_possible(const int px[3], const int py[3])
{
    for (int i = 0; i < 3; i++)
        if (!interieur(px[i], py[i]) || trou[py[i]][px[i]])
            return 0;
    return 1;
}

static int dist_locale(int ax, int ay, int bx, int by, int maxd)
{
    static int d[H][W];
    static int file[W * H];
    static const int dx[4] = { 0, 1, 0, -1 };
    static const int dy[4] = { -1, 0, 1, 0 };
    int tete = 0, queue = 0;

    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
            d[y][x] = -1;
    d[ay][ax] = 0;
    file[queue++] = ay * W + ax;
    while (tete < queue) {
        int c = file[tete++], cx = c % W, cy = c / W;
        if (cx == bx && cy == by)
            return d[cy][cx];
        if (d[cy][cx] >= maxd)
            continue;
        for (int k = 0; k < 4; k++) {
            int nx = cx + dx[k], ny = cy + dy[k];
            if (libre(nx, ny) && d[ny][nx] < 0) {
                d[ny][nx] = d[cy][cx] + 1;
                file[queue++] = ny * W + nx;
            }
        }
    }
    return -1;
}

static int trou_contournable(int x, int y)
{
    static const int dx[4] = { 0, 1, 0, -1 };
    static const int dy[4] = { -1, 0, 1, 0 };
    int ax[4], ay[4], n = 0;

    for (int k = 0; k < 4; k++)
        if (libre(x + dx[k], y + dy[k])) {
            ax[n] = x + dx[k];
            ay[n] = y + dy[k];
            n++;
        }
    for (int i = 1; i < n; i++)
        if (dist_locale(ax[0], ay[0], ax[i], ay[i], 8) < 0)
            return 0;
    return 1;
}

static void elargir_autour(int x, int y)
{
    static const int dx[4] = { 0, 1, 0, -1 };
    static const int dy[4] = { -1, 0, 1, 0 };
    int bras[4];
    int nb = 0;

    for (int d = 0; d < 4; d++) {
        bras[d] = libre(x + dx[d], y + dy[d]);
        nb += bras[d];
    }
    if (nb < 2)
        return;

    int perpendiculaire = 0;
    for (int d = 0; d < 4; d++)
        if (bras[d] && bras[(d + 1) % 4])
            perpendiculaire = 1;

    if (perpendiculaire) {
        for (int d = 0; d < 4; d++) {
            if (bras[d] && bras[(d + 1) % 4]) {
                int cx = x + dx[d] + dx[(d + 1) % 4];
                int cy = y + dy[d] + dy[(d + 1) % 4];
                if (interieur(cx, cy) && !trou[cy][cx])
                    maze[cy][cx] = VIDE;
            }
        }
        return;
    }

    int horizontal = bras[1] && bras[3];
    int cote0 = (rand() & 1) ? 1 : -1;
    for (int essai = 0; essai < 2; essai++) {
        int cote = essai == 0 ? cote0 : -cote0;
        int px[3], py[3];
        for (int k = 0; k < 3; k++) {
            px[k] = horizontal ? x - 1 + k : x + cote;
            py[k] = horizontal ? y + cote : y - 1 + k;
        }
        if (poche_possible(px, py)) {
            for (int k = 0; k < 3; k++)
                maze[py[k]][px[k]] = VIDE;
            return;
        }
    }
}

static void placer_trous(void)
{
    static int chx[W * H], chy[W * H];
    int poses = 0, essais = 0;

    memset(trou, 0, sizeof(trou));
    int len = plus_court_chemin(chx, chy);

    while (poses < nb_trous && essais < 4000) {
        int x, y;
        essais++;

        if (poses < (nb_trous * 2) / 3 && len > 8) {
            int k = 3 + rand() % (len - 6);
            x = chx[k];
            y = chy[k];
        } else {
            x = 1 + rand() % (W - 2);
            y = 1 + rand() % (H - 2);
        }

        if (maze[y][x] != VIDE || trou[y][x])
            continue;
        if (abs(x - 1) + abs(y - 1) <= 2)
            continue;
        if (abs(x - SORTIE_X) + abs(y - SORTIE_Y) <= 1)
            continue;
        int voisin_trou = 0;
        for (int j = -1; j <= 1; j++)
            for (int i = -1; i <= 1; i++)
                if (trou[y + j][x + i])
                    voisin_trou = 1;
        if (voisin_trou)
            continue;

        trou[y][x] = 1;
        int n = plus_court_chemin(chx, chy);
        if (n < 0) {
            trou[y][x] = 0;
            plus_court_chemin(chx, chy);
            continue;
        }
        len = n;
        poses++;
    }

    for (int passe = 0; passe < 4; passe++) {
        int change = 0;
        for (int y = 1; y < H - 1; y++)
            for (int x = 1; x < W - 1; x++)
                if (trou[y][x] && !trou_contournable(x, y)) {
                    elargir_autour(x, y);
                    change = 1;
                }
        if (!change)
            break;
    }
}

void generer(void)
{
    static const int dx[4] = { 0, 1, 0, -1 };
    static const int dy[4] = { -1, 0, 1, 0 };
    static int pile[W * H][2];
    int sommet = 0;

    for (int y = 0; y < H; y++) {
        memset(maze[y], MUR, W);
        maze[y][W] = '\0';
    }

    int x = 1, y = 1;
    maze[y][x] = VIDE;
    pile[sommet][0] = x;
    pile[sommet][1] = y;
    sommet++;

    while (sommet > 0) {
        x = pile[sommet - 1][0];
        y = pile[sommet - 1][1];

        int dirs[4] = { 0, 1, 2, 3 };
        for (int i = 3; i > 0; i--) {
            int j = rand() % (i + 1);
            int tmp = dirs[i]; dirs[i] = dirs[j]; dirs[j] = tmp;
        }

        int avance = 0;
        for (int i = 0; i < 4 && !avance; i++) {
            int nx = x + dx[dirs[i]] * 2;
            int ny = y + dy[dirs[i]] * 2;

            if (nx > 0 && nx < W - 1 && ny > 0 && ny < H - 1 && maze[ny][nx] == MUR) {
                maze[y + dy[dirs[i]]][x + dx[dirs[i]]] = VIDE;
                maze[ny][nx] = VIDE;
                pile[sommet][0] = nx;
                pile[sommet][1] = ny;
                sommet++;
                avance = 1;
            }
        }
        if (!avance)
            sommet--;
    }

    for (y = 1; y < H - 1; y++)
        for (x = 1; x < W - 1; x++)
            if (maze[y][x] == MUR && ((x % 2 == 0 && y % 2 == 1) || (x % 2 == 1 && y % 2 == 0)) &&
                rand() % 100 < 20)
                maze[y][x] = VIDE;

    placer_trous();
}
