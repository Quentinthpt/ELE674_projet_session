#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
#include <getopt.h>

#include "materiel.h"
#include "accel.h"
#include "labyrinthe.h"
#include "physique.h"
#include "affichage.h"
#include "entrees.h"

static long ms_monotone(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}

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
        case 'Y': opt_inv_y = 1; break;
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
        accel_ok = 1;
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

    effacer_edge(0xFu);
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
        eteindre_afficheurs();
    }

#ifdef SIM
    sim_dump_vga();
#endif
    accel_fin();
    materiel_fin();
    return EXIT_SUCCESS;
}
