#ifndef ACCEL_H
#define ACCEL_H

extern int accel_ok;
extern const char *i2c_dev;
extern int opt_swap;
extern int opt_inv_x;
extern int opt_inv_y;
extern float seuil_g;
extern float filt_x;
extern float filt_y;
extern int opt_sim_tilt;
extern float tilt_x;
extern float tilt_y;

int accel_init(void);
void accel_fin(void);
void accel_calibrer(void);
void accel_maj(void);
int mode_test(void);

#endif
