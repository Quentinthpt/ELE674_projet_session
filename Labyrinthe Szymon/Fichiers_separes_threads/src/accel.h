#ifndef ACCEL_H
#define ACCEL_H

extern int accel_ok;
extern const char *i2c_dev;
extern int opt_swap;
extern int opt_inv_x;
extern int opt_inv_y;
extern float seuil_g;
extern int opt_sim_tilt;

int accel_init(void);
void accel_fin(void);
void accel_calibrer(void);
void accel_maj(void);
int mode_test(void);

/* Fonctions thread-safe pour lire et modifier l'inclinaison */
void accel_lire_filtre(float *gx, float *gy);
void accel_modif_tilt(float dx, float dy, int reset);
void accel_lire_tilt(float *tx, float *ty);

#endif
