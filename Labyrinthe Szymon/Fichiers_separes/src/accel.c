#include "accel.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>

#define ADXL345_ADDR         0x53
#define ADXL345_REG_DEVID    0x00
#define ADXL345_REG_BW_RATE  0x2C
#define ADXL345_REG_POWER    0x2D
#define ADXL345_REG_FORMAT   0x31
#define ADXL345_REG_DATAX0   0x32
#define ADXL345_DEVID        0xE5
#define LSB_PAR_G            256.0f

int accel_ok = 0;
#ifndef SIM
static int i2c_fd = -1;
#endif
const char *i2c_dev = "/dev/i2c-0";
int opt_swap = 0, opt_inv_x = 0, opt_inv_y = 0;
float seuil_g = 0.20f;
static float off_x = 0.0f, off_y = 0.0f;
float filt_x = 0.0f, filt_y = 0.0f;
int opt_sim_tilt = 0;
float tilt_x = 0.0f, tilt_y = 0.0f;

static float absf(float v) { return v < 0 ? -v : v; }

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

int accel_init(void)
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
    if (adxl_ecrire_reg(ADXL345_REG_BW_RATE, 0x0A) != 0 ||
        adxl_ecrire_reg(ADXL345_REG_FORMAT, 0x08) != 0 ||
        adxl_ecrire_reg(ADXL345_REG_POWER, 0x08) != 0) {
        fprintf(stderr, "Accelerometre : echec de la configuration : %s\n", strerror(errno));
        close(i2c_fd);
        i2c_fd = -1;
        return -1;
    }
    accel_ok = 1;
    return 0;
#endif
}

void accel_fin(void)
{
#ifndef SIM
    if (i2c_fd >= 0) {
        adxl_ecrire_reg(ADXL345_REG_POWER, 0x00);
        close(i2c_fd);
    }
#endif
}

void accel_calibrer(void)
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

void accel_maj(void)
{
    float gx, gy;

    if (opt_sim_tilt) {
        gx = tilt_x;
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

    filt_x += 0.4f * (gx - filt_x);
    filt_y += 0.4f * (gy - filt_y);
}

int mode_test(void)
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
