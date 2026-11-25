#include "entrees.h"
#include "materiel.h"
#include "accel.h"
#include "physique.h"
#include <stdlib.h>
#include <unistd.h>
#include <poll.h>
#include <termios.h>

static struct termios ancien_term;
static int terminal_modifie = 0;

static void restaurer_terminal(void)
{
    if (terminal_modifie)
        tcsetattr(STDIN_FILENO, TCSANOW, &ancien_term);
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
        if (poll(&pfd, 1, 10) > 0 && (pfd.revents & POLLIN)) {
            unsigned char c;
            ssize_t n = read(STDIN_FILENO, &c, 1);
            if (n == 0) {
                *stdin_actif = 0;
                return 0;
            }
            if (n > 0) {
                if (opt_sim_tilt) {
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
