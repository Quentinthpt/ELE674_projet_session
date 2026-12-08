/*
 * maze_de1soc_accel.c - Labyrinthe a billes pour la DE1-SoC (accelerometre integre).
 *
 * Physique : incliner la carte ACCELERE la bille (comme une vraie bille sur un
 * plateau). Si on remet la carte a plat, la bille continue a rouler a vitesse
 * constante jusqu'a ce qu'elle heurte un mur ; pour la FREINER il faut incliner
 * la carte dans le sens oppose.
 *
 * Pieges : des TROUS sont disperses dans le labyrinthe (O a la console, cercles
 * gris au VGA). Une bille qui roule dessus tombe : une vie est perdue et la bille
 * repart du depart. Il y a toujours un chemin jusqu'a la sortie sans trou.
 * Partie perdue quand il n'y a plus de vie. Sortie atteinte = gagne.
 *
 *   Accelerometre ADXL345 (I2C, 0x53)  = seul moyen de controle de la bille
 *   KEY0            = recalibrer le zero (carte a plat)
 *   LEDR[9:0]       = progression vers la sortie
 *   HEX3..HEX0      = cases parcourues     HEX5..HEX4 = secondes
 *   VGA             = labyrinthe + vies (en haut a gauche) + niveau a bulle
 *                     (en haut au centre : vert = a plat, jaune = incline,
 *                      rouge = tres incline ; la bulle va dans le sens d'acceleration)
 *   Console         = c = recalibrer, q = quitter
 *   Les interrupteurs SW ne sont pas utilises.
 *
 * Options :
 *   -i /dev/i2c-N   bus I2C de l'ADXL345 (defaut : /dev/i2c-0)
 *   -s              echange les axes X et Y
 *   -X / -Y         inverse l'axe X / Y
 *   -t mg           zone morte d'inclinaison en milli-g (defaut 200)
 *   -H n            nombre de trous (0 a 40, defaut 10)
 *   -L n            nombre de vies (1 a 9, defaut 3)
 *   -n              pas d'accelerometre : w/a/s/d inclinent une carte virtuelle
 *   -S              idem -n (inclinaison simulee au clavier : w/a/s/d, espace ou x = a plat)
 *   -T              mode test : affiche les mesures de l'accelerometre
 *   ./maze_de1soc_accel [options] [graine]
 *
 * Adresses FPGA : systeme "DE1-SoC Computer" (Intel FPGA University Program);
 * a adapter si votre design FPGA est different (section "Materiel").
 *
 * Compilation (cible) : arm-linux-gnueabihf-gcc -Wall -Wextra -O2 maze_de1soc_accel.c -o maze_accel
 * Compilation (test)  : gcc -DSIM -Wall -Wextra -O2 maze_de1soc_accel.c -o maze_sim
 *   En mode SIM l'accelerometre est lu dans /tmp/accel_sim.txt ("x y z" en LSB) et,
 *   si MAZE_VGA_DUMP=fichier.ppm est defini, l'image VGA est ecrite a la sortie.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <poll.h>
#include <getopt.h>
#include <termios.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>

#define W 31   /* largeur de la grille (doit etre impaire) */
#define H 15   /* hauteur de la grille (doit etre impaire) */

#define MUR  '#'
#define VIDE ' '

#define SORTIE_X (W - 2)
#define SORTIE_Y (H - 2)

/* ===================== Parametres de la physique ===================== */

#define RAYON_BILLE   0.30f   /* en cases */
#define RAYON_TROU    0.38f   /* la bille tombe si son centre est a moins de ce rayon */
#define ACCEL_CASES   20.0f   /* acceleration (cases par seconde^2) pour 1 g au-dessus de la zone morte */
#define VITESSE_MAX    8.0f   /* vitesse en cases par seconde */
#define FROTTEMENT     0.0f   /* 1/s : 0 = la bille ne ralentit jamais toute seule */
#define REBOND         0.0f   /* 0 = la bille s'arrete net contre un mur */
#define PAS_MAX_S      0.01f  /* pas de simulation maximal (s) */

/* ===================== Materiel (soc_system DE1-SoC) ===================== */

#define RST_MGR_BASE     0xFFD05000u
#define BRG_MOD_RST_OFF  0x1Cu

#define LW_BRIDGE_BASE   0xFF200000u
#define LW_BRIDGE_SPAN   0x00020000u
#define LEDR_OFFSET      0x10040u      /* led_pio.s1 */
#define KEY_DATA_OFFSET  0x100C0u      /* button_pio.s1 */
#define KEY_EDGE_OFFSET  0x100CCu      /* edgecapture de button_pio */
#define VIP_VFR_OFFSET   0x100u        /* alt_vip_vfr_vga : 0xFF200100 */
#define HEX3_0_OFFSET    0x10020u      /* HEX3_HEX0.s1 */
#define HEX5_4_OFFSET    0x10030u      /* HEX5_HEX4.s1 */
#define HEX_SHIFT        7             /* 7 bits apr chiffre (PIO 28 et 14 bits) */
#define HEX_ACTIF_BAS    1             /* 0 = Segment allume */


#define PIXEL_BASE       0x3F000000u   /* zone haute reservee par mem=1008M */
#define FB_W             1024
#define FB_H             768
#define PIXEL_SPAN       (FB_W * FB_H * 4u)

/* Grille logique 320x240 mise a l'echelle x3 (960x720) centree dans 1024x768 */
#define SCALE            3
#define ECRAN_W          320
#define ECRAN_H          240
#define OFF_X            ((FB_W - ECRAN_W * SCALE) / 2)   /* 32 px */
#define OFF_Y            ((FB_H - ECRAN_H * SCALE) / 2)   /* 24 px */
#define CELLULE          10
#define MAZE_X0          ((ECRAN_W - W * CELLULE) / 2)
#define MAZE_Y0          ((ECRAN_H - H * CELLULE) / 2)

/* Couleurs 32 bits (0x00RRGGBB) pour 4 plans de couleur */
#define COUL_NOIR        0x00000000u
#define COUL_MUR         0x001E50DCu
#define COUL_JOUEUR      0x00FFD700u
#define COUL_SORTIE      0x0000E640u
#define COUL_BLANC       0x00FFFFFFu
#define COUL_GRIS        0x00909090u
#define COUL_GRIS_F      0x00282828u
#define COUL_VERT        0x0000E640u
#define COUL_JAUNE       0x00FFD700u
#define COUL_ROUGE       0x00FF2020u

static volatile uint8_t  *lw_bridge = NULL;
static volatile uint32_t *pixel_buf = NULL;

static uint32_t key_etat = 0x3u;   /* dernier etat lu de button_pio */
static int      nb_appuis = 0;     /* nombre d'appuis detectes sur KEY0 */
static const uint8_t seg7[10] = { 0x3F, 0x06, 0x5B, 0x4F, 0x66,
                                  0x6D, 0x7D, 0x07, 0x7F, 0x6F };   /* a = bit 0 ... g = bit 6 */

#define REG32(off)      (*(volatile uint32_t *)(lw_bridge + (off)))
#define VFR_REG(off)    (*(volatile uint32_t *)(lw_bridge + VIP_VFR_OFFSET + (off)))

static void vip_vfr_init(void)
{
    VFR_REG(0x00) = 0;                 /* Stop Frame Reader */
    VFR_REG(0x0C) = 0;                 /* Frame 0 */
    VFR_REG(0x10) = PIXEL_BASE;        /* Adresse physique du framebuffer */
    VFR_REG(0x14) = 196608;            /* (1024 * 768 * 32) / 128 */
    VFR_REG(0x18) = 786432;            /* 1024 * 768 pixels */
    VFR_REG(0x1C) = 0;                 /* Progressif */
    VFR_REG(0x20) = FB_W;              /* Largeur = 1024 */
    VFR_REG(0x24) = FB_H;              /* Hauteur = 768 */
    VFR_REG(0x28) = 4;                 /* 4 plans de couleur (alt_vip_itc_0) */
    VFR_REG(0x00) = 1;                 /* Go = 1 */
}

static int materiel_init(void)
{
#ifdef SIM
    lw_bridge = calloc(1, LW_BRIDGE_SPAN);
    pixel_buf = calloc(FB_W * FB_H, sizeof(uint32_t));
    return (lw_bridge && pixel_buf) ? 0 : -1;
#else
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open /dev/mem (executer en root ?)");
        return -1;
    }

    /* Debloquer les ponts HPS <-> FPGA (BRGMODRST = 0) */
    void *rst = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, RST_MGR_BASE);
    if (rst != MAP_FAILED) {
        *(volatile uint32_t *)((uint8_t *)rst + BRG_MOD_RST_OFF) = 0x0;
        munmap(rst, 0x1000);
    }

    void *lw = mmap(NULL, LW_BRIDGE_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, LW_BRIDGE_BASE);
    void *px = mmap(NULL, PIXEL_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, PIXEL_BASE);
    close(fd);
    if (lw == MAP_FAILED || px == MAP_FAILED) {
        perror("mmap");
        return -1;
    }
    lw_bridge = lw;
    pixel_buf = (volatile uint32_t *)px;

    memset((void *)pixel_buf, 0, PIXEL_SPAN);
    vip_vfr_init();
    return 0;
#endif
}

static void materiel_fin(void)
{
#ifndef SIM
    if (lw_bridge) munmap((void *)lw_bridge, LW_BRIDGE_SPAN);
    if (pixel_buf) munmap((void *)pixel_buf, PIXEL_SPAN);
#else
    free((void *)lw_bridge);
    free((void *)pixel_buf);
#endif
}

static void ecrire_pixel(int x, int y, uint32_t couleur)
{
    if ((unsigned)x >= ECRAN_W || (unsigned)y >= ECRAN_H)
        return;
    int px0 = OFF_X + x * SCALE;
    int py0 = OFF_Y + y * SCALE;
    for (int dy = 0; dy < SCALE; dy++) {
        volatile uint32_t *ligne = pixel_buf + (py0 + dy) * FB_W + px0;
        for (int dx = 0; dx < SCALE; dx++)
            ligne[dx] = couleur;
    }
}

static void rect_plein(int x0, int y0, int x1, int y1, uint32_t c)
{
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++)
            ecrire_pixel(x, y, c);
}

static void rect_contour(int x0, int y0, int x1, int y1, uint32_t c)
{
    for (int x = x0; x <= x1; x++) { ecrire_pixel(x, y0, c); ecrire_pixel(x, y1, c); }
    for (int y = y0; y <= y1; y++) { ecrire_pixel(x0, y, c); ecrire_pixel(x1, y, c); }
}

static void effacer_edge(uint32_t bits)
{
#ifdef SIM
    REG32(KEY_EDGE_OFFSET) &= ~bits;
#else
    REG32(KEY_EDGE_OFFSET) = bits;     /* ecrire 1 efface le bit */
#endif
}

static void maj_leds(unsigned int masque)
{
    REG32(LEDR_OFFSET) = masque & 0x3FFu;
}

static uint32_t hex_code(int chiffre)
{
    uint32_t c = seg7[chiffre % 10];
    return HEX_ACTIF_BAS ? (~c & 0x7Fu) : c;
}

static void maj_afficheurs(int coups, int secondes)
{
    coups %= 10000;
    secondes %= 100;

    uint32_t h30 = 0;
    for (int i = 0, v = coups; i < 4; i++, v /= 10)
        h30 |= hex_code(v % 10) << (i * HEX_SHIFT);

    uint32_t h54 = hex_code(secondes % 10)
                 | (hex_code(secondes / 10) << HEX_SHIFT);

    REG32(HEX3_0_OFFSET) = h30;     /* HEX3..HEX0 : cases parcourues */
    REG32(HEX5_4_OFFSET) = h54;     /* HEX5..HEX4 : secondes */
}

/* ===================== Accelerometre ADXL345 (I2C) ===================== */

#define ADXL345_ADDR         0x53
#define ADXL345_REG_DEVID    0x00
#define ADXL345_REG_BW_RATE  0x2C
#define ADXL345_REG_POWER    0x2D
#define ADXL345_REG_FORMAT   0x31
#define ADXL345_REG_DATAX0   0x32
#define ADXL345_DEVID        0xE5
#define LSB_PAR_G            256.0f      /* pleine resolution, plage +/-2 g */

static int   accel_ok = 0;
#ifndef SIM
static int   i2c_fd = -1;
#endif
static const char *i2c_dev = "/dev/i2c-0";
static int   opt_swap = 0, opt_inv_x = 0, opt_inv_y = 1;
static float seuil_g = 0.20f;                /* zone morte (g) */
static float off_x = 0.0f, off_y = 0.0f;     /* zero (carte a plat), en LSB */
static float filt_x = 0.0f, filt_y = 0.0f;   /* inclinaison filtree, en g (repere du jeu) */
static int   opt_sim_tilt = 0;               /* inclinaison simulee au clavier */
static float tilt_x = 0.0f, tilt_y = 0.0f;   /* inclinaison virtuelle, en g */

#ifndef SIM
static int adxl_lire_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    struct i2c_msg msgs[2] = {
        { .addr = ADXL345_ADDR, .flags = 0,        .len = 1,   .buf = &reg },
        { .addr = ADXL345_ADDR, .flags = I2C_M_RD, .len = len, .buf = buf  },
    };
    struct i2c_rdwr_ioctl_data d = { .msgs = msgs, .nmsgs = 2 };
    return ioctl(i2c_fd, I2C_RDWR, &d) < 0 ? -1 : 0;
}

static int adxl_ecrire_reg(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    struct i2c_msg m = { .addr = ADXL345_ADDR, .flags = 0, .len = 2, .buf = b };
    struct i2c_rdwr_ioctl_data d = { .msgs = &m, .nmsgs = 1 };
    return ioctl(i2c_fd, I2C_RDWR, &d) < 0 ? -1 : 0;
}
#endif

/* Mesure brute (LSB) sur les 3 axes. Retourne 0 si OK. */
static int accel_lire_brut(int16_t *x, int16_t *y, int16_t *z)
{
#ifdef SIM
    int ix = 0, iy = 0, iz = 256;
    FILE *f = fopen("/tmp/accel_sim.txt", "r");
    if (f) {
        if (fscanf(f, "%d %d %d", &ix, &iy, &iz) < 2) { ix = 0; iy = 0; }
        fclose(f);
    }
    *x = (int16_t)ix; *y = (int16_t)iy; *z = (int16_t)iz;
    return 0;
#else
    uint8_t d[6];
    if (adxl_lire_regs(ADXL345_REG_DATAX0, d, 6) != 0)
        return -1;
    *x = (int16_t)((d[1] << 8) | d[0]);
    *y = (int16_t)((d[3] << 8) | d[2]);
    *z = (int16_t)((d[5] << 8) | d[4]);
    return 0;
#endif
}

static int accel_init(void)
{
#ifdef SIM
    accel_ok = 1;
    return 0;
#else
    i2c_fd = open(i2c_dev, O_RDWR);
    if (i2c_fd < 0) {
        fprintf(stderr, "Accelerometre : impossible d'ouvrir %s : %s\n", i2c_dev, strerror(errno));
        return -1;
    }
    uint8_t id = 0;
    if (adxl_lire_regs(ADXL345_REG_DEVID, &id, 1) != 0 || id != ADXL345_DEVID) {
        fprintf(stderr, "Accelerometre : pas d'ADXL345 (0x53) sur %s (DEVID lu : 0x%02X, attendu 0xE5).\n"
                        "  Cherchez le bon bus avec : i2cdetect -l  puis  i2cdetect -y N\n"
                        "  et relancez avec -i /dev/i2c-N\n", i2c_dev, id);
        close(i2c_fd);
        i2c_fd = -1;
        return -1;
    }
    if (adxl_ecrire_reg(ADXL345_REG_BW_RATE, 0x0A) != 0 ||   /* 100 Hz */
        adxl_ecrire_reg(ADXL345_REG_FORMAT, 0x08) != 0 ||    /* pleine resolution, +/-2 g */
        adxl_ecrire_reg(ADXL345_REG_POWER, 0x08) != 0) {     /* mode mesure */
        fprintf(stderr, "Accelerometre : echec de la configuration : %s\n", strerror(errno));
        close(i2c_fd);
        i2c_fd = -1;
        return -1;
    }
    accel_ok = 1;
    return 0;
#endif
}

static void accel_fin(void)
{
#ifndef SIM
    if (i2c_fd >= 0) {
        adxl_ecrire_reg(ADXL345_REG_POWER, 0x00);   /* retour en veille */
        close(i2c_fd);
    }
#endif
}

/* Zero : moyenne de 32 mesures, carte posee a plat et immobile. */
static void accel_calibrer(void)
{
    float sx = 0, sy = 0;
    int n = 0;

    for (int i = 0; i < 32; i++) {
        int16_t x, y, z;
        if (accel_lire_brut(&x, &y, &z) == 0) {
            sx += x;
            sy += y;
            n++;
        }
        usleep(10000);
    }
    if (n > 0) {
        off_x = sx / n;
        off_y = sy / n;
    }
    filt_x = filt_y = 0.0f;
}

static float absf(float v) { return v < 0 ? -v : v; }

/* Lit l'accelerometre (ou la carte virtuelle) et met a jour filt_x / filt_y (en g). */
static void accel_maj(void)
{
    float gx, gy;

    if (opt_sim_tilt) {
        gx = tilt_x;                  /* carte virtuelle : deja dans le repere du jeu */
        gy = tilt_y;
    } else {
        int16_t x, y, z;
        if (accel_lire_brut(&x, &y, &z) != 0)
            return;

        gx = ((float)x - off_x) / LSB_PAR_G;
        gy = ((float)y - off_y) / LSB_PAR_G;

        if (opt_swap) { float t = gx; gx = gy; gy = t; }
        if (opt_inv_x) gx = -gx;
        if (opt_inv_y) gy = -gy;
    }

    /* filtre passe-bas pour absorber le bruit et les secousses */
    filt_x += 0.4f * (gx - filt_x);
    filt_y += 0.4f * (gy - filt_y);
}

static long ms_monotone(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}

/* Mode test : montre ce que mesure l'accelerometre (Ctrl-C pour quitter). */
static int mode_test(void)
{
    printf("Test accelerometre : gardez la carte a plat pendant la calibration...\n");
    accel_calibrer();
    printf("Inclinez la carte : la bille accelererait dans le sens indique.\n"
           "Si ce n'est pas le bon sens, ajoutez -s, -X ou -Y.\n");
    while (1) {
        int16_t x, y, z;
        if (accel_lire_brut(&x, &y, &z) != 0) {
            fprintf(stderr, "Erreur de lecture I2C\n");
            return EXIT_FAILURE;
        }
        accel_maj();
        float ax = absf(filt_x), ay = absf(filt_y);
        const char *fl = "-";
        if (ax >= seuil_g || ay >= seuil_g)
            fl = (ax >= ay) ? (filt_x > 0 ? "droite" : "gauche") : (filt_y > 0 ? "bas" : "haut");
        printf("\rX=%+5.2f g  Y=%+5.2f g  Z=%+5.2f g   acceleration : %-7s   ",
               x / LSB_PAR_G, y / LSB_PAR_G, z / LSB_PAR_G, fl);
        fflush(stdout);
        usleep(50000);
    }
}

/* ===================== Terminal ===================== */

static struct termios ancien_term;
static int terminal_modifie = 0;

static void restaurer_terminal(void)
{
    if (terminal_modifie)
        tcsetattr(STDIN_FILENO, TCSANOW, &ancien_term);
}

static void terminal_brut(void)
{
    struct termios t;

    if (!isatty(STDIN_FILENO))
        return;
    tcgetattr(STDIN_FILENO, &ancien_term);
    t = ancien_term;
    t.c_lflag &= ~(ICANON | ECHO);
    t.c_cc[VMIN] = 1;
    t.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &t);
    terminal_modifie = 1;
    atexit(restaurer_terminal);
}

/* ===================== Labyrinthe, trous ===================== */

static char maze[H][W + 1];
static char trou[H][W];          /* 1 = trou */
static int  nb_trous = 10;

/* est_mur : Retourne 1 si la case (cx, cy) est hors limites ou contient un mur ('#'), 0 sinon. */
static int est_mur(int cx, int cy)
{
    return cx < 0 || cy < 0 || cx >= W || cy >= H || maze[cy][cx] == MUR;
}

/*
 * Plus court chemin (en cases) du depart (1,1) a la sortie, sans mur ni trou.
 * Remplit chx/chy (si non NULL) et retourne le nombre de cases, ou -1 si aucun chemin.
 */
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

/* Pose des trous, en gardant toujours un chemin libre jusqu'a la sortie. */
static void placer_trous(void)
{
    static int chx[W * H], chy[W * H];
    int poses = 0, essais = 0;

    memset(trou, 0, sizeof(trou));
    int len = plus_court_chemin(chx, chy);

    while (poses < nb_trous && essais < 4000) {
        int x, y;
        essais++;

        /* les 2/3 premiers trous sont poses sur le chemin le plus court : il faut les contourner */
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
        if (abs(x - 1) + abs(y - 1) <= 2)                        /* pas pres du depart */
            continue;
        if (abs(x - SORTIE_X) + abs(y - SORTIE_Y) <= 1)          /* ni pres de la sortie */
            continue;

        trou[y][x] = 1;
        int n = plus_court_chemin(chx, chy);
        if (n < 0) {                                              /* bloquerait la sortie */
            trou[y][x] = 0;
            plus_court_chemin(chx, chy);
            continue;
        }
        len = n;
        poses++;
    }
}
/*
 * generer : Construit le labyrinthe par exploration en profondeur iterative (DFS)
 * a l'aide d'une pile, supprime ensuite ~20 % de murs interieurs pour creer des boucles
 * alternatives, puis appelle placer_trous() pour disposer les pieges.
 */
static void generer(void)
{
    /* Vecteurs de deplacement pour les 4 directions : 0=Haut, 1=Droite, 2=Bas, 3=Gauche */
    static const int dx[4] = { 0, 1, 0, -1 };
    static const int dy[4] = { -1, 0, 1, 0 };
  
    /* Pile memorisant les coordonnees (x, y) des cases visitees pour le retour en arriere */
    static int pile[W * H][2];
  
    /* Indice du sommet de la pile (0 = pile vide) */
    int sommet = 0;

    /* Parcourt toutes les lignes de la grille */
    for (int y = 0; y < H; y++) {
        /* Remplit toute la ligne 'y' avec des murs ('#') */
        memset(maze[y], MUR, W);
        /* Place le caractere de fin de chaine '\0' pour pouvoir afficher la ligne avec printf */
        maze[y][W] = '\0';
    }

    /* Definit la case de depart en haut a gauche (1, 1) */
    int x = 1, y = 1;
    /* Creuse un couloir (' ') sur la case de depart */
    maze[y][x] = VIDE;
    /* Empile la coordonnee X du depart */
    pile[sommet][0] = x;
    /* Empile la coordonnee Y du depart */
    pile[sommet][1] = y;
    /* Incremente la taille de la pile */
    sommet++;

    /* Tant qu'il reste des cases a explorer dans la pile */
    while (sommet > 0) {
        /* Recupere la coordonnee X de la case actuelle (en haut de la pile, sans depiler) */
        x = pile[sommet - 1][0];
        /* Recupere la coordonnee Y de la case actuelle */
        y = pile[sommet - 1][1];

        /* Tableau contenant les 4 indices de directions possibles */
        int dirs[4] = { 0, 1, 2, 3 };
        /* Melange aleatoirement l'ordre des 4 directions */
        for (int i = 3; i > 0; i--) {
            int j = rand() % (i + 1);
            int tmp = dirs[i]; dirs[i] = dirs[j]; dirs[j] = tmp;
        }

        int avance = 0;
        /* Teste les 4 directions melangees tant qu'on n'a pas trouve de chemin valide */
        for (int i = 0; i < 4 && !avance; i++) {
            int nx = x + dx[dirs[i]] * 2;
            int ny = y + dy[dirs[i]] * 2;

            /* Verifie que la case cible est bien a l'interieur des bordures et encore non visitee (MUR) */
            if (nx > 0 && nx < W - 1 && ny > 0 && ny < H - 1 && maze[ny][nx] == MUR) {
                /* Casse le mur intermediaire situe entre la case actuelle et la case cible */
                maze[y + dy[dirs[i]]][x + dx[dirs[i]]] = VIDE;
                /* Creuse la case cible pour en faire un couloir */
                maze[ny][nx] = VIDE;
                pile[sommet][0] = nx;
                pile[sommet][1] = ny;
                /* Incremente le sommet de la pile */
                sommet++;
                /* Marque que l'avancement a reussi pour sortir de la boucle des directions */
                avance = 1;
            }
        }
        /* Si aucune des 4 directions n'etait libre (cul-de-sac), on recule en depilant la case */
        if (!avance)
            sommet--;
    }

    /* Quelques murs en moins : des boucles, donc des chemins pour contourner les trous */
    /* Parcourt toutes les lignes et les colonnes interieures du labyrinthe */
    for (y = 1; y < H - 1; y++)
        for (x = 1; x < W - 1; x++)
            /* Si la case est un mur separant deux couloirs (une coordonnee paire, l'autre impaire)
               et avec une probabilite de 20 % (rand() % 100 < 20) */
            if (maze[y][x] == MUR && ((x % 2 == 0 && y % 2 == 1) || (x % 2 == 1 && y % 2 == 0)) &&
                rand() % 100 < 20)
                /* Supprime ce mur pour creer des boucles et offrir plusieurs chemins autour des trous */
                maze[y][x] = VIDE;

    /* Appelle la fonction de placement aleatoire des trous dans les couloirs */
    placer_trous();
}

/* ===================== Bille : physique ===================== */

typedef struct {
    float x, y;      /* position en cases (centre de la case (i,j) = i+0.5, j+0.5) */
    float vx, vy;    /* vitesse en cases/s */
} Bille;

static Bille bille;

typedef enum { PAS_OK, PAS_TROU, PAS_SORTIE } ResultatPas;

/* Place la bille au point de depart */
static void bille_depart(void)
{
    bille.x = 1.5f;
    bille.y = 1.5f;
    bille.vx = bille.vy = 0.0f;
}

/* Inclinaison -> acceleration : rien dans la zone morte, proportionnelle au-dela. */
static float apres_zone_morte(float g)
{
    float a = absf(g);
    if (a <= seuil_g)
        return 0.0f;
    return (g > 0 ? 1.0f : -1.0f) * (a - seuil_g);
}

/* L'imposition du limite de vitesse */
static float limiter(float v, float m)
{
    return v > m ? m : (v < -m ? -m : v);
}

static ResultatPas physique_sous_pas(float h, float gx, float gy)
{
    /* La vitesse change avec l'inclinaison ; sans inclinaison elle se conserve. */
    bille.vx += ACCEL_CASES * apres_zone_morte(gx) * h;
    bille.vy += ACCEL_CASES * apres_zone_morte(gy) * h;
    bille.vx -= bille.vx * FROTTEMENT * h;
    bille.vy -= bille.vy * FROTTEMENT * h;
    bille.vx = limiter(bille.vx, VITESSE_MAX);
    bille.vy = limiter(bille.vy, VITESSE_MAX);

    /* Axe X : collision avec le bord de la bille dans le sens du mouvement */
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

    /* Axe Y */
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

/* Avance la simulation de dt secondes (en sous-pas de 10 ms maximum). */
static ResultatPas physique(float dt, float gx, float gy)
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

/* ===================== Affichage VGA ===================== */

/* --- Indicateur d'inclinaison (niveau a bulle) en haut de l'ecran --- */

#define IND_DEMI     20                 /* demi-cote du cadre (41 x 41 pixels) */
#define IND_CX       (ECRAN_W / 2)
#define IND_CY       (IND_DEMI + 2)
#define IND_ECHELLE  17.0f              /* pixels par g */

static int ind_dernier_bx = -1000, ind_dernier_by = -1000;
static uint32_t ind_derniere_coul = 0;

/* La mise a jour de l'indicateur d'inclinaison */
static void maj_indicateur(int force)
{
    const int lim = IND_DEMI - 3;
    float fx = filt_x, fy = filt_y;
    int dx = (int)(fx * IND_ECHELLE + (fx >= 0 ? 0.5f : -0.5f));
    int dy = (int)(fy * IND_ECHELLE + (fy >= 0 ? 0.5f : -0.5f));

    if (dx > lim) dx = lim;
    if (dx < -lim) dx = -lim;
    if (dy > lim) dy = lim;
    if (dy < -lim) dy = -lim;

    float ax = absf(fx), ay = absf(fy);
    float mag = ax > ay ? ax : ay;
    uint32_t coul = mag < seuil_g ? COUL_VERT : (mag > seuil_g * 2.2f ? COUL_ROUGE : COUL_JAUNE);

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
    for (int x = x0 + 1; x < x1; x++) ecrire_pixel(x, IND_CY, COUL_GRIS);   /* croix centrale */
    for (int y = y0 + 1; y < y1; y++) ecrire_pixel(IND_CX, y, COUL_GRIS);
    int d = (int)(seuil_g * IND_ECHELLE + 0.5f);                            /* zone morte */
    rect_contour(IND_CX - d, IND_CY - d, IND_CX + d, IND_CY + d, COUL_GRIS);
    rect_plein(bx - 2, by - 2, bx + 2, by + 2, coul);                       /* bulle */
}

/* --- Creation du dessin des cases du labyrinthe --- */

static void dessiner_trou(int cx, int cy)
{
    const int x0 = MAZE_X0 + cx * CELLULE, y0 = MAZE_Y0 + cy * CELLULE;

    for (int y = 0; y < CELLULE; y++)
        for (int x = 0; x < CELLULE; x++) {
            float dx = x - 4.5f, dy = y - 4.5f;
            float r2 = dx * dx + dy * dy;
            uint32_t c = COUL_NOIR;
            if (r2 <= 20.25f)
                c = (r2 > 12.0f) ? COUL_GRIS : COUL_GRIS_F;   /* bord clair, fond sombre */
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

/* --- Bille (mise a jour partielle : pas de redessin de tout l'ecran) --- */

#define BILLE_PX 3                       /* rayon de la bille en pixels */

static int bille_ox = -1000, bille_oy = -1000;   /* dernier centre dessine (pixels, repere du labyrinthe) */

static void maj_bille_vga(void)
{
    int ox = (int)(bille.x * CELLULE), oy = (int)(bille.y * CELLULE);

    if (ox == bille_ox && oy == bille_oy)
        return;

    if (bille_ox > -1000) {              /* restaure les cases recouvertes par l'ancienne bille */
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

static int vies = 3, vies_init = 3;

static void dessiner_vies(void)
{
    for (int i = 0; i < vies_init; i++)
        rect_plein(8 + i * 12, 8, 8 + i * 12 + 8, 16, i < vies ? COUL_ROUGE : COUL_GRIS_F);
}

/* Redessine tout l'ecran (debut de partie, apres une chute). */
static void dessiner_scene(void)
{
    for (int y = 0; y < ECRAN_H; y++)
        for (int x = 0; x < ECRAN_W; x++) {
            if (x >= IND_CX - IND_DEMI && x <= IND_CX + IND_DEMI &&
                y >= IND_CY - IND_DEMI && y <= IND_CY + IND_DEMI)
                continue;                      /* l'indicateur est redessine a part */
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

/* ===================== Affichage console ===================== */

static char message[80] = "";
static long message_jusqua = 0;

static void afficher_console(int coups, int secondes, long maintenant)
{
    printf("\033[H\033[J");
    printf("=== LABYRINTHE A BILLE DE1-SoC ===  (inclinez la carte ; c = recalibrer ; q = quitter)\n");
    if (opt_sim_tilt)
        printf("Carte simulee : X=%+.2f g  Y=%+.2f g   (w/a/s/d incline, x = a plat)\n", tilt_x, tilt_y);
    else
        printf("Accelerometre : X=%+.2f g  Y=%+.2f g\n", filt_x, filt_y);
    printf("Vies : %d/%d   Cases : %d   Temps : %d s   Vitesse : %+.1f / %+.1f\n\n",
           vies, vies_init, coups, secondes, bille.vx, bille.vy);
    printf("KEY=0x%X   appuis KEY0 : %d\n", key_etat, nb_appuis);       

    int bx = (int)bille.x, by = (int)bille.y;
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
    if (maintenant < message_jusqua)
        printf("\n%s\n", message);
#ifdef SIM
    printf("[SIM] LEDR=0x%03X\n", (unsigned)REG32(LEDR_OFFSET));
#endif
    fflush(stdout);
}

#ifdef SIM
/* Ecrit l'image VGA simulee dans un fichier PPM si MAZE_VGA_DUMP est defini */
static void sim_dump_vga(void)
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
            uint32_t v = pixel_buf[(OFF_Y + y * SCALE) * FB_W + (OFF_X + x * SCALE)];
            fputc((v >> 16) & 0xFF, f);
            fputc((v >> 8) & 0xFF, f);
            fputc(v & 0xFF, f);
        }
    fclose(f);
}
#endif

/* ===================== Entrees (KEY0 + clavier) ===================== */

/* Retourne 'c' (recalibrer), 'q' (quitter) ou 0. Attend au plus ~10 ms (cadence de la boucle). */
static int lire_commande(int *stdin_actif)
{
    /* KEY0 : actif-bas sur DE1-SoC (1 = relache, 0 = appuye) -> front descendant */
    static uint32_t key_prec = 0x3u;
    uint32_t key_cur = REG32(KEY_DATA_OFFSET) & 0x3u;
    uint32_t front_desc = key_prec & ~key_cur;
    key_prec = key_cur;
    key_etat = key_cur;
    if (front_desc & 0x1u)
        nb_appuis++;
    if (front_desc & 0x1u)
        return 'c';

    if (*stdin_actif) {
        struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN };
        if (poll(&pfd, 1, 10) > 0 && (pfd.revents & POLLIN)) {
            unsigned char c;
            ssize_t n = read(STDIN_FILENO, &c, 1);
            if (n == 0) {
                *stdin_actif = 0;
                return 0;
            }
            if (n > 0) {
                if (opt_sim_tilt) {
                    /* Carte virtuelle : chaque appui incline de 0,25 g (max +/-1 g) */
                    switch (c) {
                    case 'w': case 'W': tilt_y -= 0.25f; break;
                    case 's': case 'S': tilt_y += 0.25f; break;
                    case 'a': case 'A': tilt_x -= 0.25f; break;
                    case 'd': case 'D': tilt_x += 0.25f; break;
                    case ' ': case 'x': case 'X': case 'c': case 'C': tilt_x = tilt_y = 0.0f; break;
                    default: break;
                    }
                    tilt_x = limiter(tilt_x, 1.0f);
                    tilt_y = limiter(tilt_y, 1.0f);
                }
                if (c == 'q' || c == 'Q')
                    return 'q';
                if (!opt_sim_tilt && (c == 'c' || c == 'C'))
                    return 'c';
            }
        }
    } else {
        usleep(10000);
    }
    return 0;
}

/* ===================== Programme principal ===================== */

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage : %s [-i /dev/i2c-N] [-s] [-X] [-Y] [-t mg] [-H trous] [-L vies] [-n|-S] [-T] [graine]\n"
            "  -i  bus I2C de l'ADXL345 (defaut /dev/i2c-0)\n"
            "  -s  echange les axes X et Y     -X / -Y  inverse l'axe X / Y\n"
            "  -t  zone morte en milli-g (defaut 200)\n"
            "  -H  nombre de trous (0-40, defaut 10)    -L  nombre de vies (1-9, defaut 3)\n"
            "  -n / -S  sans accelerometre : w/a/s/d inclinent une carte virtuelle, x la remet a plat\n"
            "  -T  mode test de l'accelerometre\n", prog);
}

int main(int argc, char *argv[])
{
    int opt, test = 0;

    while ((opt = getopt(argc, argv, "i:sXYt:H:L:nSTh")) != -1) {
        switch (opt) {
        case 'i': i2c_dev = optarg; break;
        case 's': opt_swap = 1; break;
        case 'X': opt_inv_x = 1; break;
        case 'Y': opt_inv_y = 0; break;
        case 't': {
            int mg = atoi(optarg);
            if (mg < 50 || mg > 900) {
                fprintf(stderr, "Zone morte invalide (50 a 900 mg)\n");
                return EXIT_FAILURE;
            }
            seuil_g = mg / 1000.0f;
            break;
        }
        case 'H': {
            int n = atoi(optarg);
            if (n < 0 || n > 40) {
                fprintf(stderr, "Nombre de trous invalide (0 a 40)\n");
                return EXIT_FAILURE;
            }
            nb_trous = n;
            break;
        }
        case 'L': {
            int n = atoi(optarg);
            if (n < 1 || n > 9) {
                fprintf(stderr, "Nombre de vies invalide (1 a 9)\n");
                return EXIT_FAILURE;
            }
            vies_init = n;
            break;
        }
        case 'n':
        case 'S': opt_sim_tilt = 1; break;
        case 'T': test = 1; break;
        default:  usage(argv[0]); return EXIT_FAILURE;
        }
    }

    if (test) {
        if (accel_init() != 0)
            return EXIT_FAILURE;
        int rc = mode_test();
        accel_fin();
        return rc;
    }

    if (materiel_init() != 0)
        return EXIT_FAILURE;

    if (opt_sim_tilt) {
        accel_ok = 1;                 /* carte virtuelle : pas d'I2C */
    } else if (accel_init() == 0) {
        printf("Calibration : posez la carte a plat et ne la touchez pas...\n");
        fflush(stdout);
        accel_calibrer();
    } else {
        fprintf(stderr, "Pas d'accelerometre : carte virtuelle au clavier (w/a/s/d, x = a plat).\n");
        opt_sim_tilt = 1;
    }

    unsigned int graine = (optind < argc) ? (unsigned int)strtoul(argv[optind], NULL, 10)
                                          : (unsigned int)time(NULL);
    srand(graine);
    generer();
    vies = vies_init;
    bille_depart();

    int coups = 0, stdin_actif = 1;
    int cell_x = (int)bille.x, cell_y = (int)bille.y;
    int total = (SORTIE_X - 1) + (SORTIE_Y - 1);
    int dern_leds = -1, dern_coups = -1, dern_sec = -1;
    long debut = ms_monotone(), t_prec = debut, dern_console = 0;

    effacer_edge(0x3u);
    terminal_brut();
    dessiner_scene();

    int gagne = 0, perdu = 0;
    while (1) {
        int cmd = lire_commande(&stdin_actif);
        if (cmd == 'q') {
            printf("\nAu revoir !\n");
            break;
        }
        if (cmd == 'c' && !opt_sim_tilt)
            accel_calibrer();

        accel_maj();
        maj_indicateur(0);

        long maintenant = ms_monotone();
        float dt = (maintenant - t_prec) / 1000.0f;
        t_prec = maintenant;
        if (dt > 0.05f) dt = 0.05f;

        ResultatPas res = physique(dt, filt_x, filt_y);

        int cx = (int)bille.x, cy = (int)bille.y;
        if (cx != cell_x || cy != cell_y) {
            coups++;
            cell_x = cx;
            cell_y = cy;
        }
        maj_bille_vga();

        int secondes = (int)((maintenant - debut) / 1000);
        int nb_leds = total > 0 ? (((cx - 1) + (cy - 1)) * 10) / total : 0;
        if (nb_leds < 0) nb_leds = 0;
        if (nb_leds != dern_leds) {
            maj_leds((1u << nb_leds) - 1u);
            dern_leds = nb_leds;
        }
        if (coups != dern_coups || secondes != dern_sec) {
            maj_afficheurs(coups, secondes);
            dern_coups = coups;
            dern_sec = secondes;
        }

        if (res == PAS_SORTIE) {
            gagne = 1;
            break;
        }
        if (res == PAS_TROU) {
            vies--;
            snprintf(message, sizeof(message), "La bille est tombee dans un trou ! Vies restantes : %d", vies);
            message_jusqua = maintenant + 2500;
            if (vies <= 0) {
                perdu = 1;
                break;
            }
            maj_leds(0x3FFu);
            bille_depart();
            cell_x = (int)bille.x;
            cell_y = (int)bille.y;
            dessiner_scene();
            afficher_console(coups, secondes, maintenant);
            usleep(600000);
            maj_leds(0);
            dern_leds = -1;
            t_prec = ms_monotone();
            continue;
        }

        if (maintenant - dern_console >= 250) {
            afficher_console(coups, secondes, maintenant);
            dern_console = maintenant;
        }
    }

    if (gagne) {
        printf("\nBravo ! Sortie atteinte (%d cases, %d vie(s) restante(s), graine %u).\n", coups, vies, graine);
        for (int i = 0; i < 3; i++) {
            maj_leds(0x3FFu);
            usleep(200000);
            maj_leds(0);
            usleep(200000);
        }
        maj_leds(0x3FFu);
    } else if (perdu) {
        printf("\nPerdu : plus de vie (graine %u).\n", graine);
        for (int i = 0; i < 3; i++) {
            maj_leds(0x2AAu);
            usleep(200000);
            maj_leds(0x155u);
            usleep(200000);
        }
        maj_leds(0);
    } else {
        maj_leds(0);

    }

#ifdef SIM
    sim_dump_vga();
#endif
    accel_fin();
    materiel_fin();
    return EXIT_SUCCESS;
}
