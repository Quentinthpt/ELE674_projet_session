#ifndef PHYSIQUE_H
#define PHYSIQUE_H

#include <stdatomic.h>

typedef struct {
    float x, y;
    float vx, vy;
} Bille;

typedef enum { PAS_OK, PAS_TROU, PAS_SORTIE } ResultatPas;

/* État global partagé et synchronisé */
extern atomic_int jeu_actif;
extern atomic_int demander_recalibrage;
extern atomic_int scene_a_redessiner;

extern int vies;
extern int vies_init;
extern int coups;
extern int secondes;
extern int gagne;
extern int perdu;

void jeu_init_etat(int nb_vies);
void bille_depart(void);
ResultatPas physique_pas(float dt, float gx, float gy);

/* Accès thread-safe */
void jeu_lire_bille(Bille *copie);
void jeu_definir_message(const char *txt, long duree_ms);
void jeu_lire_message(char *buf, size_t max_len, long maintenant);

#endif
