#include "entrees.h"
#include "materiel.h"
#include "accel.h"
#include <stdlib.h>
#include <unistd.h>
#include <poll.h>
#include <termios.h>

static struct termios ancien_term;
static int terminal_modifie = 0;

void restaurer_terminal(void)
{
    if (terminal_modifie) {
        tcsetattr(STDIN_FILENO, TCSANOW, &ancien_term);
        terminal_modifie = 0;
    }
}

void terminal_brut(void)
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

int lire_commande(int *stdin_actif)
{
    uint32_t edge = lire_edge();
    if (edge) {
        effacer_edge(edge);
        if (edge & 0x1u)
            return 'c';
    }

    if (*stdin_actif) {
        struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN };
        if (poll(&pfd, 1, 5) > 0 && (pfd.revents & POLLIN)) {
            unsigned char c;
            ssize_t n = read(STDIN_FILENO, &c, 1);
            if (n == 0) {
                *stdin_actif = 0;
                return 0;
            }
            if (n > 0) {
                if (opt_sim_tilt) {
                    switch (c) {
                    case 'w': case 'W': accel_modif_tilt(0.0f, -0.25f, 0); break;
                    case 's': case 'S': accel_modif_tilt(0.0f,  0.25f, 0); break;
                    case 'a': case 'A': accel_modif_tilt(-0.25f, 0.0f, 0); break;
                    case 'd': case 'D': accel_modif_tilt( 0.25f, 0.0f, 0); break;
                    case ' ': case 'x': case 'X': case 'c': case 'C':
                        accel_modif_tilt(0.0f, 0.0f, 1);
                        break;
                    default: break;
                    }
                }
                if (c == 'q' || c == 'Q')
                    return 'q';
                if (!opt_sim_tilt && (c == 'c' || c == 'C'))
                    return 'c';
            }
        }
    }
    return 0;
}
