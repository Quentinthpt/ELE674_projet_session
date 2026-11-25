#ifndef AFFICHAGE_H
#define AFFICHAGE_H

extern int vies;
extern int vies_init;
extern char message[80];
extern long message_jusqua;

void maj_indicateur(int force);
void maj_bille_vga(void);
void dessiner_scene(void);
void afficher_console(int coups, int secondes, long maintenant);

#endif
