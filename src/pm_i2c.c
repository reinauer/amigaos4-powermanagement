/*
 * amigaos4-powermanagement — Apple VIA PMU99 I2C & MAX6642 thermal sensor
 *
 * Polled VIA shift-register PMU99 protocol follows Linux drivers/macintosh/via-pmu.c,
 * arch/powerpc/platforms/powermac/low_i2c.c, and amigaos4-pmu/pmuio.h.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "pm_i2c.h"
#include "pm_cpu.h"
#include "pm_machine.h"
#include "pm_uni2c.h"

#include <exec/exec.h>
#include <expansion/pci.h>
#include <interfaces/expansion.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <string.h>

#define MACIO_PHYS              0x80000000u
#define VIA_OFF                 0x16000u
#define RS                      0x200u
#define VIA_B                   (0u  * RS)
#define VIA_DIRB                (2u  * RS)
#define VIA_SR                  (10u * RS)
#define VIA_ACR                 (11u * RS)
#define VIA_IFR                 (13u * RS)
#define VIA_IER                 (14u * RS)

#define TACK                    0x08u
#define TREQ                    0x10u
#define SR_CTRL                 0x1cu
#define SR_EXT                  0x0cu
#define SR_OUT                  0x10u
#define SR_INT                  0x04u

/* Linux include/uapi/linux/pmu.h I2C definitions */
#define PMU_I2C_CMD             0x9au
#define PMU_I2C_MODE_SIMPLE     0x00u
#define PMU_I2C_MODE_STDSUB     0x01u
#define PMU_I2C_MODE_COMBINED   0x02u
#define PMU_I2C_BUS_STATUS      0x00u
#define PMU_I2C_STATUS_OK       0x00u
#define PMU_I2C_STATUS_DATAREAD 0x01u
#define PMU_I2C_STATUS_BUSY     0xfeu

/* Mac mini G4 (PowerMac10,1 / 10,2) Maxim MAX6642 thermal sensor */
#define MAX6642_BUS             1u
#define MAX6642_ADDR8           0x90u
#define MAX6642_MFG_MAXIM       0x4du

#define MAX6642_REG_LOCAL       0x00u
#define MAX6642_REG_REMOTE      0x01u
#define MAX6642_REG_STATUS      0x02u
#define MAX6642_REG_CONFIG      0x03u
#define MAX6642_REG_LOC_LIM     0x05u
#define MAX6642_REG_REM_LIM     0x07u
#define MAX6642_REG_REM_EXT     0x10u
#define MAX6642_REG_LOC_EXT     0x11u
#define MAX6642_REG_MFG_ID      0xfeu

static volatile uint8 *g_via = NULL;
static uint32_t g_tb_per_ms  = 41600u; /* Mac mini G4 default: 41.6 MHz */
static int g_sensor_present  = 0;
static uint8 g_cached_llim   = 70;
static uint8 g_cached_rlim   = 120;
static uint8 g_cached_cfg    = 0;
static pm_machine_t g_machine = PM_MACHINE_UNKNOWN;

static inline uint8 via_r(uint32 off)
{
    uint8 v = g_via[off];
    __asm__ volatile("eieio" ::: "memory");
    return v;
}

static inline void via_w(uint32 off, uint8 v)
{
    g_via[off] = v;
    __asm__ volatile("eieio" ::: "memory");
}

static int wait_tack(uint8 want, uint32 ms)
{
    uint32 s = pm_read_tbl();
    uint32 limit = ms * g_tb_per_ms;
    while ((via_r(VIA_B) & TACK) != want) {
        if ((uint32)(pm_read_tbl() - s) > limit)
            return 0;
    }
    return 1;
}

static int send_byte(uint8 x)
{
    if (!wait_tack(TACK, 50))
        return 0;
    via_w(VIA_ACR, (via_r(VIA_ACR) & ~SR_CTRL) | SR_OUT | SR_EXT);
    via_w(VIA_SR, x);
    via_w(VIA_B, via_r(VIA_B) & ~TREQ);
    if (!wait_tack(0, 50))
        return 0;
    via_w(VIA_B, via_r(VIA_B) | TREQ);
    if (!wait_tack(TACK, 50))
        return 0;
    via_w(VIA_IFR, SR_INT);
    return 1;
}

static int recv_byte(uint8 *out)
{
    uint32 s;
    if (!wait_tack(TACK, 50))
        return 0;
    via_w(VIA_ACR, (via_r(VIA_ACR) & ~SR_CTRL) | SR_EXT);
    (void)via_r(VIA_SR);
    via_w(VIA_B, via_r(VIA_B) & ~TREQ);
    if (!wait_tack(0, 50))
        return 0;
    via_w(VIA_B, via_r(VIA_B) | TREQ);
    if (!wait_tack(TACK, 50))
        return 0;
    s = pm_read_tbl();
    while (!(via_r(VIA_IFR) & SR_INT) && (uint32)(pm_read_tbl() - s) < g_tb_per_ms)
        ;
    *out = via_r(VIA_SR);
    via_w(VIA_IFR, SR_INT);
    return 1;
}

static uint8 pmu_setup(void)
{
    uint8 ier = via_r(VIA_IER) & 0x7fu;
    via_w(VIA_IER, 0x7fu);
    via_w(VIA_B, via_r(VIA_B) | TREQ);
    via_w(VIA_DIRB, (via_r(VIA_DIRB) | TREQ) & ~TACK);
    return ier;
}

static void pmu_done(uint8 ier)
{
    via_w(VIA_IER, 0x7fu);
    if (ier)
        via_w(VIA_IER, 0x80u | ier);
}

static int pmu_var(uint8 cmd, const uint8 *d, int n, uint8 *r, int max)
{
    uint8 len = 0, ier;
    int i, ok = 0;

    if (!g_via)
        return -1;

    IExec->Disable();
    ier = pmu_setup();
    if (send_byte(cmd) && send_byte((uint8)n)) {
        for (i = 0; i < n && send_byte(d[i]); i++)
            ;
        if (i == n && recv_byte(&len)) {
            for (i = 0; i < len; i++) {
                uint8 b;
                if (!recv_byte(&b))
                    break;
                if (i < max)
                    r[i] = b;
            }
            ok = (i == len);
        }
    }
    pmu_done(ier);
    IExec->Enable();
    return ok ? (int)len : -1;
}

static int pmu_i2c_read_reg(uint8 bus, uint8 addr8, uint8 reg, uint8 *out_val)
{
    uint8 req[7];
    uint8 reply[16];
    int retry, rlen = -1;

    for (retry = 0; retry < 16; retry++) {
        memset(req, 0, sizeof(req));
        req[0] = bus;
        req[1] = PMU_I2C_MODE_COMBINED;
        req[2] = 0;
        req[3] = addr8 & 0xfeu;
        req[4] = reg;
        req[5] = addr8 | 0x01u;
        req[6] = 1;
        memset(reply, 0xff, sizeof(reply));
        rlen = pmu_var(PMU_I2C_CMD, req, 7, reply, sizeof(reply));
        if (rlen >= 1 && reply[0] == PMU_I2C_STATUS_OK)
            break;
        IDOS->Delay(1);
    }
    if (rlen < 1 || reply[0] != PMU_I2C_STATUS_OK)
        return 0;

    for (retry = 0; retry < 16; retry++) {
        uint8 sreq[1] = { PMU_I2C_BUS_STATUS };
        IDOS->Delay(1);
        memset(reply, 0xff, sizeof(reply));
        rlen = pmu_var(PMU_I2C_CMD, sreq, 1, reply, sizeof(reply));
        if (rlen >= 2 && reply[0] == PMU_I2C_STATUS_DATAREAD) {
            *out_val = reply[1];
            return 1;
        }
        if (rlen >= 1 && reply[0] != PMU_I2C_STATUS_BUSY)
            return 0;
    }
    return 0;
}

/* The graphics chip tells the Mac mini from a PowerBook (pm_machine.c) */
static pm_machine_t detect_machine(void)
{
    struct Library *eb = IExec->OpenLibrary("expansion.library", 50);
    struct PCIIFace *ipci = eb ? (struct PCIIFace *)IExec->GetInterface(eb, "pci", 1, NULL) : NULL;
    pm_machine_t m = PM_MACHINE_UNKNOWN;

    if (ipci) {
        for (int i = 0; i < 4 && m == PM_MACHINE_UNKNOWN; i++) {
            struct PCIDevice *d = ipci->FindDeviceTags(
                FDT_VendorID, 0x1002,
                FDT_Index, i,
                TAG_DONE);
            if (!d)
                break;
            m = pm_machine_from_gpu(0x1002, d->ReadConfigWord(PCI_DEVICE_ID));
            ipci->FreeDevice(d);
        }
        IExec->DropInterface((struct Interface *)ipci);
    }
    if (eb)
        IExec->CloseLibrary(eb);
    return m;
}

pm_machine_t pm_machine(void)
{
    return g_machine;
}

static int find_apple_via(void)
{
    struct Library *eb = IExec->OpenLibrary("expansion.library", 50);
    struct PCIIFace *ipci = eb ? (struct PCIIFace *)IExec->GetInterface(eb, "pci", 1, NULL) : NULL;
    uint32 base = 0;
    int found_apple = 0;

    if (ipci) {
        for (int i = 0; i < 16; i++) {
            struct PCIDevice *d = ipci->FindDeviceTags(
                FDT_VendorID, 0x106b,
                FDT_Index, i,
                TAG_DONE);
            if (!d)
                break;
            found_apple = 1;
            struct PCIResourceRange *r = d->GetResourceRange(0);
            if (r) {
                if (r->Physical == MACIO_PHYS && r->Size >= 0x80000u)
                    base = r->BaseAddress;
                d->FreeResourceRange(r);
            }
            ipci->FreeDevice(d);
        }
        IExec->DropInterface((struct Interface *)ipci);
    }
    if (eb)
        IExec->CloseLibrary(eb);

    g_machine = detect_machine();

    if (!found_apple)
        return 0;

    if (base == 0)
        base = MACIO_PHYS;

    g_via = (volatile uint8 *)(base + VIA_OFF);
    return 1;
}

/*
 * PowerBook G4 (seen on the PowerBook5,7): Uni-N I2C bus 1 holds an
 * Analog Devices ADT7467 fan controller at 0x5C (Company ID register
 * 0x3E = 0x41, Device ID 0x3D = 0x68; temperatures: 0x25 remote 1,
 * 0x26 local, 0x27 remote 2; tach 1: 0x28 low byte first, then 0x29;
 * Config 5 0x7C bit 0 = two's complement) and an LM75-type sensor at
 * 0x92 (register 0: temperature MSB, LSB). Only read, never written:
 * the ADT7467 keeps running the fan as the firmware set it up.
 */
#define PB_I2C_BUS              1
#define ADT7467_ADDR8           0x5cu
#define ADT7467_REG_REMOTE1     0x25u
#define ADT7467_REG_LOCAL       0x26u
#define ADT7467_REG_REMOTE2     0x27u
#define ADT7467_REG_TACH1_LO    0x28u
#define ADT7467_REG_TACH1_HI    0x29u
#define ADT7467_REG_DEVICE_ID   0x3du
#define ADT7467_REG_COMPANY_ID  0x3eu
#define ADT7467_REG_CONFIG5     0x7cu
#define ADT7467_DEVICE_ID       0x68u
#define ADI_COMPANY_ID          0x41u
#define ADT_TEMP_FAULT          0x80u   /* open or shorted diode */
#define LM75_ADDR8              0x92u

static int g_adt_twos = 1;
static int g_has_lm75 = 0;

static int pb_sensor_init(void)
{
    uint8 id[2] = { 0, 0 }, cfg5 = 1, t[2];

    pm_uni2c_init(g_tb_per_ms);
    /* one register per transfer: the ADT7467 does not step to the next */
    if (!pm_uni2c_read(PB_I2C_BUS, ADT7467_ADDR8, ADT7467_REG_DEVICE_ID, &id[0], 1) ||
        !pm_uni2c_read(PB_I2C_BUS, ADT7467_ADDR8, ADT7467_REG_COMPANY_ID, &id[1], 1) ||
        id[0] != ADT7467_DEVICE_ID || id[1] != ADI_COMPANY_ID)
        return 0;
    if (pm_uni2c_read(PB_I2C_BUS, ADT7467_ADDR8, ADT7467_REG_CONFIG5, &cfg5, 1))
        g_adt_twos = cfg5 & 1u;
    g_has_lm75 = pm_uni2c_read(PB_I2C_BUS, LM75_ADDR8, 0, t, 2);
    g_sensor_present = 2;
    return 1;
}

static int pb_sensor_read(pm_temp_reading_t *out)
{
    uint8 v[3], lo = 0xff, hi = 0xff, t[2];

    for (int i = 0; i < 3; i++)
        if (!pm_uni2c_read(PB_I2C_BUS, ADT7467_ADDR8, ADT7467_REG_REMOTE1 + i, &v[i], 1))
            return 0;
    out->chip        = PM_CHIP_ADT7467;
    out->mfg_id      = ADI_COMPANY_ID;
    out->local_c_x4  = pm_decode_adt7467_x4(v[1], g_adt_twos);
    out->remote_c_x4 = v[0] == ADT_TEMP_FAULT ? out->local_c_x4
                                               : pm_decode_adt7467_x4(v[0], g_adt_twos);
    if (v[2] != ADT_TEMP_FAULT) {
        out->has_remote2  = 1;
        out->remote2_c_x4 = pm_decode_adt7467_x4(v[2], g_adt_twos);
    }
    /* the low byte first: that latches the high byte */
    if (pm_uni2c_read(PB_I2C_BUS, ADT7467_ADDR8, ADT7467_REG_TACH1_LO, &lo, 1) &&
        pm_uni2c_read(PB_I2C_BUS, ADT7467_ADDR8, ADT7467_REG_TACH1_HI, &hi, 1)) {
        out->has_fan = 1;
        out->fan_rpm = pm_adt7467_rpm((uint16)((hi << 8) | lo));
    }
    if (g_has_lm75 && pm_uni2c_read(PB_I2C_BUS, LM75_ADDR8, 0, t, 2)) {
        out->has_aux  = 1;
        out->aux_c_x4 = pm_decode_lm75_x4(t[0], t[1]);
    }
    out->valid = 1;
    return 1;
}

int pm_sensor_init(uint64_t tb_hz)
{
    uint8 mfg = 0;

    if (tb_hz >= 1000000ull)
        g_tb_per_ms = (uint32_t)(tb_hz / 1000ull);
    else
        g_tb_per_ms = 41600u;

    g_sensor_present = 0;
    if (!find_apple_via())
        return 0;

    /*
     * The MAX6642 at PMU I2C bus 1, 0x90 is a Mac mini part. A PowerBook's
     * PMU has its own I2C layout and no MAX6642 there; the probe froze a
     * PowerBook5,7 at boot. Talk to the PMU's I2C only on a Mac mini; a
     * PowerBook's thermal chips are on the Uni-N I2C cell instead.
     */
    if (g_machine == PM_MACHINE_POWERBOOK)
        return pb_sensor_init();
    if (g_machine != PM_MACHINE_MACMINI)
        return 0;

    if (pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_MFG_ID, &mfg) &&
        mfg == MAX6642_MFG_MAXIM) {
        (void)pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_LOC_LIM, &g_cached_llim);
        (void)pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_REM_LIM, &g_cached_rlim);
        (void)pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_CONFIG, &g_cached_cfg);
        g_sensor_present = 1;
        return 1;
    }
    return 0;
}

int pm_sensor_read(pm_temp_reading_t *out)
{
    uint8 loc = 0, rem = 0, loc_ext = 0, rem_ext = 0, stat = 0;

    memset(out, 0, sizeof(*out));
    if (!g_sensor_present)
        return 0;
    if (g_sensor_present == 2)
        return pb_sensor_read(out);

    if (!pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_LOCAL, &loc) ||
        !pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_REMOTE, &rem) ||
        !pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_LOC_EXT, &loc_ext) ||
        !pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_REM_EXT, &rem_ext) ||
        !pmu_i2c_read_reg(MAX6642_BUS, MAX6642_ADDR8, MAX6642_REG_STATUS, &stat)) {
        return 0;
    }

    out->valid          = 1;
    out->chip           = PM_CHIP_MAX6642;
    out->mfg_id         = MAX6642_MFG_MAXIM;
    out->status         = stat;
    out->config         = g_cached_cfg;
    out->local_limit_c  = g_cached_llim;
    out->remote_limit_c = g_cached_rlim;
    out->local_c_x4     = pm_decode_max6642_x4(loc, loc_ext);
    out->remote_c_x4    = pm_decode_max6642_x4(rem, rem_ext);
    return 1;
}
