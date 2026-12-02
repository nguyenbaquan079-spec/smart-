/* SMART CANE V4 - STM32F411CEU6, lap trinh truc tiep thanh ghi (ST RM0383)
 *
 * Thay Core/Src/main.c. Giu startup, linker script va SystemInit.
 * KHONG bam Generate Code tu file .ioc (CubeMX se ghi de file nay).
 * Ban cu duoc luu o Core/Src/main_v3_backup.c.txt.
 *
 * So do dau day (giu nguyen nhu ban V3):
 *   HC-SR04 so 1: VCC 5V, TRIG PB4, ECHO -> 2.2k -> PA0, PA0 -> 3.3k -> GND.
 *   HC-SR04 so 2: VCC 5V, TRIG PB5, ECHO -> 2.2k -> PA2, PA2 -> 3.3k -> GND.
 *   Coi     : module MH-FMD kich muc thap: VCC 3V3 (KHONG dung 5V), GND, I/O PB0.
 *             PB0 thap = keu. Neu VCC 5V, muc cao 3.3V khong tat duoc PNP -> keu mai.
 *   MPU6050 : VCC 3V3, SCL PB8, SDA PB9, AD0 GND (dia chi 0x68).
 *   Nut SOS : PB12 <-> GND (dung dien tro keo len trong chip).
 *   BT05    : RXD PA9, TXD PA10, 9600 8N1.
 *   LED     : PC13 tren board (sang muc thap).
 *
 * Giao thuc gui qua Bluetooth (moi dong ket thuc bang '\n'):
 *   Moi giay : OK            nhip song (trang web cu van hieu)
 *              DIST:<cm1>,<cm2>  khoang cach da loc cua cam bien 1 va 2,
 *                            -1 = khong co vat can / khong do duoc / cam bien tat
 *              IMU:<pitch>,<roll>,<tilt>   goc (do). tilt = do lech so voi
 *                            tu the luc hieu chuan (0..180)
 *   Su kien  : BTN:DOWN, BTN:UP      nut duoc nhan / nha
 *              SOS                    giu nut SOS_HOLD_MS
 *              FALL                   phat hien nga
 *              OBST:<cm>,<so cam bien>, CLEAR   vat can vao / ra khoi vung < NEAR_CM
 *              MPU_CAL, MPU_READY, MPU_ERR, BOOT:SMART_CANE_V4
 *
 * Coi: keu lien tuc khi BAT KY cam bien nao do < NEAR_CM (20 cm), ca hai
 * tu 20 cm tro len thi im lang. Hai cam bien phat xen ke, khong phat cung luc
 * de khong nghe nham echo cua nhau. SOS/FALL uu tien nhip coi khan cap trong ALARM_MS.
 * Giu IMU yen o tu the dung khi khoi dong cho den khi co MPU_READY
 * (LED nhap nhay trong luc hieu chuan).
 *
 * Toi uu so voi V3:
 *   - TIM2 vua la dong ho micro giay vua bat Echo (bo TIM5).
 *   - MPU6050 chi doc khi co mau moi: doc 1 byte INT_STATUS, roi 14 byte
 *     du lieu. Bus I2C ban khoang 25% thay vi ~95% nhu truoc.
 *   - Bo loc median-3 cho moi muc khoang cach, chiu duoc 2 lan mat echo.
 *   - Goc IMU tinh bang bo loc bu (complementary) giua gyro va gia toc,
 *     ham atan2/sqrt tu viet nen khong can thu vien math.
 */
#include <stdint.h>

/* ======================= Cau hinh ======================= */
#ifndef NEAR_CM
#define NEAR_CM                20u    /* coi keu khi < 20 cm */
#endif
#ifndef SOS_HOLD_MS
#define SOS_HOLD_MS            1500u  /* giu nut 1.5 s moi gui SOS */
#endif
#ifndef ALARM_MS
#define ALARM_MS               10000u /* nhip coi khi SOS/FALL; 0 = tat */
#endif
#define TELEMETRY_MS           1000u
#ifndef BUZZER_ACTIVE_LOW
#define BUZZER_ACTIVE_LOW      1u     /* 1: module coi MH-FMD "kich muc thap" (PNP tren board),
                                         PB0 muc thap = keu. VCC module PHAI la 3V3.
                                         0: coi qua transistor NPN, PB0 muc cao = keu. */
#endif
#ifndef DEBUG_SONAR
#define DEBUG_SONAR            0u     /* 1: gui them US1/US2:<trang thai>,<us> */
#endif
#ifndef SONAR_MASK
#define SONAR_MASK             3u     /* 1: chi cam bien 1, 2: chi cam bien 2, 3: ca hai */
#endif
#if SONAR_MASK < 1 || SONAR_MASK > 3
#error SONAR_MASK phai la 1, 2 hoac 3
#endif
#ifndef TEST_FALL_ON_BUTTON
#define TEST_FALL_ON_BUTTON    0u     /* 1: nut gui FALL de thu Telegram */
#endif

/* Phat hien nga */
#define IMPACT_G               2.5f
#define LOW_G                  0.65f
#define FAST_ROTATION_DPS      120.0f
#define TILT_COS_SQUARED       0.25f  /* cos(60 do)^2 */
#define STILL_GYRO_DPS         15.0f
#define STILL_VARIANCE_G2      0.005f
#define SETTLE_MS              500u
#define STILL_CONFIRM_MS       1500u
#define VERIFY_TIMEOUT_MS      6000u
#define IMPACT_WINDOW_MS       1200u
#define FALL_COOLDOWN_MS       15000u
#define WINDOW_SIZE            50u    /* 0.5 s o 100 Hz */

/* Sieu am */
#define US_PERIOD_MS           40u    /* khoang cach giua 2 lan phat (xen ke 2 cam bien,
                                         moi cam bien 80 ms/lan neu bat ca hai) */
#define US_TIMEOUT_MS          30u    /* echo dai nhat hop le 23.2 ms */
#define US_STALE_MS            300u
#define ECHO_MIN_US            116u   /* 2 cm */
#define ECHO_MAX_US            23200u /* 400 cm */
#define NEAR_EVENT_MS          200u   /* chong rung cho su kien OBST/CLEAR */

#define MS(x)                  ((uint32_t)(x) * 1000u)   /* ms -> us */
static uint32_t elapsed(uint32_t now, uint32_t start) { return now - start; }

/* ============ Phan thuat toan (khong phu thuoc phan cung) ============ */

/* ---- Khoang cach: median 3, bo qua toi da 2 lan mat echo ---- */
typedef struct {
    uint16_t hist[3], cm;
    uint8_t n, next, misses, valid;
    uint32_t updated;   /* thoi diem co so do hop le gan nhat */
} Range;
static Range ranges[2];   /* [0] = cam bien 1 (PB4/PA0), [1] = cam bien 2 (PB5/PA2) */

static int sonar_enabled(unsigned i) { return (SONAR_MASK >> i) & 1u; }

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c)
{
    uint16_t t;
    if (a > b) { t = a; a = b; b = t; }
    if (b > c) { t = b; b = c; c = t; }
    if (a > b) { b = a; }
    return b;
}
static void range_update(Range *r, uint32_t pulse_us, uint32_t now)
{
    if (pulse_us < ECHO_MIN_US || pulse_us > ECHO_MAX_US) {
        if (++r->misses >= 3u) { r->misses = 3u; r->n = 0; r->valid = 0; }
        return;
    }
    r->misses = 0;
    r->hist[r->next] = (uint16_t)((pulse_us + 29u) / 58u);
    r->next = (uint8_t)((r->next + 1u) % 3u);
    if (r->n < 3u) ++r->n;
    if (r->n == 1u) return;                   /* 1 mau: chua tin */
    if (r->n == 2u) {                         /* 2 mau: lay gia tri xa hon */
        uint16_t a = r->hist[0], b = r->hist[1];
        r->cm = a > b ? a : b;
    } else {
        r->cm = median3(r->hist[0], r->hist[1], r->hist[2]);
    }
    r->valid = 1; r->updated = now;
}
static int range_fresh(const Range *r, uint32_t now)
{
    return r->valid && elapsed(now, r->updated) < MS(US_STALE_MS);
}
static int32_t range_cm(unsigned i, uint32_t now)
{
    return sonar_enabled(i) && range_fresh(&ranges[i], now) ? (int32_t)ranges[i].cm : -1;
}
/* Cam bien gan nhat dang thay vat can < NEAR_CM: tra ve 0/1, hoac -1 neu khong co. */
static int nearest_near(uint32_t now)
{
    int best = -1;
    for (unsigned i = 0; i < 2u; ++i) {
        int32_t cm = range_cm(i, now);
        if (cm >= 0 && cm < (int32_t)NEAR_CM && (best < 0 || cm < (int32_t)ranges[best].cm))
            best = (int)i;
    }
    return best;
}
static uint32_t echo_width(uint32_t rise, uint32_t fall, uint32_t epoch)
{
    if (elapsed(rise, epoch) > MS(US_TIMEOUT_MS) ||
        elapsed(fall, epoch) > MS(US_TIMEOUT_MS)) return 0;
    return fall - rise;
}

/* ---- Toan vector va goc ---- */
typedef struct { float x, y, z; } Vec3;
static Vec3 vec_add(Vec3 a, Vec3 b) { return (Vec3){a.x+b.x, a.y+b.y, a.z+b.z}; }
static Vec3 vec_sub(Vec3 a, Vec3 b) { return (Vec3){a.x-b.x, a.y-b.y, a.z-b.z}; }
static Vec3 vec_scale(Vec3 a, float k) { return (Vec3){a.x*k, a.y*k, a.z*k}; }
static float dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static Vec3 cross(Vec3 a, Vec3 b)
{
    return (Vec3){a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}
static float fsqrt(float v)
{
    if (v <= 0.0f) return 0.0f;
#if defined(__ARM_FP)
    float r;
    __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(v));   /* 1 lenh FPU */
    return r;
#else
    return __builtin_sqrtf(v);
#endif
}
static float fabs_f(float v) { return v < 0.0f ? -v : v; }
/* atan2 xap xi da thuc, sai so < 0.1 do, tra ve do (-180..180]. */
static float atan2_deg(float y, float x)
{
    float ax = fabs_f(x), ay = fabs_f(y);
    float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    if (mx == 0.0f) return 0.0f;
    float a = mn / mx, s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    if (y < 0.0f) r = -r;
    return r * 57.2957795f;
}
static float wrap180(float d)
{
    if (d > 180.0f) d -= 360.0f;
    else if (d < -180.0f) d += 360.0f;
    return d;
}
static int32_t round_i(float v) { return (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f)); }

/* Bo loc bu: tich phan gyro, keo ve goc tu gia toc khi gay khong bi gia toc manh. */
typedef struct {
    float pitch, roll;
    Vec3 gravity, ref;     /* gravity da loc thong thap; ref = tu the hieu chuan */
    uint32_t last;
    uint8_t ready;
} Attitude;
static Attitude att;

static void attitude_reset(Vec3 ref)
{
    att = (Attitude){0};
    att.ref = ref;
}
static void attitude_update(Vec3 a, Vec3 w, uint32_t now)
{
    float acc_roll = atan2_deg(a.y, a.z);
    float acc_pitch = atan2_deg(-a.x, fsqrt(a.y*a.y + a.z*a.z));
    if (!att.ready || elapsed(now, att.last) > MS(50)) {
        att.roll = acc_roll; att.pitch = acc_pitch; att.gravity = a; att.ready = 1;
    } else {
        float dt = (float)elapsed(now, att.last) * 1e-6f;
        float a2 = dot(a, a);
        float k = (a2 > 0.8f*0.8f && a2 < 1.2f*1.2f) ? 0.02f : 0.0f;
        att.roll = wrap180(att.roll + w.x * dt);
        att.pitch = att.pitch + w.y * dt;
        att.roll = wrap180(att.roll + k * wrap180(acc_roll - att.roll));
        att.pitch = att.pitch + k * (acc_pitch - att.pitch);
        att.gravity = vec_add(att.gravity, vec_scale(vec_sub(a, att.gravity), 0.1f));
    }
    att.last = now;
}
static float attitude_tilt(void)
{
    Vec3 c = cross(att.gravity, att.ref);
    return atan2_deg(fsqrt(dot(c, c)), dot(att.gravity, att.ref));
}

/* ---- Phat hien nga (giu thuat toan V3 da kiem chung) ---- */
typedef enum { FD_MONITOR, FD_WAIT_IMPACT, FD_SETTLE, FD_VERIFY, FD_COOLDOWN } FallState;
typedef struct {
    FallState state;
    Vec3 reference, frozen, acc[WINDOW_SIZE], sum;
    float gyro2[WINDOW_SIZE], sum_acc2, sum_gyro2;
    uint32_t since, still_since, previous_sample;
    uint16_t pos, count;
    uint8_t still_active, have_sample;
} FallDetector;
static FallDetector detector;

static void window_reset(void)
{
    detector.sum = (Vec3){0, 0, 0};
    detector.sum_acc2 = 0; detector.sum_gyro2 = 0;
    detector.pos = 0; detector.count = 0;
    detector.still_active = 0;
}
static void fall_reset(Vec3 reference)
{
    detector = (FallDetector){0};
    detector.reference = reference;
    detector.state = FD_MONITOR;
}
static void window_push(Vec3 a, Vec3 w)
{
    uint16_t p = detector.pos;
    float w2 = dot(w, w);
    if (detector.count == WINDOW_SIZE) {
        Vec3 old = detector.acc[p];
        detector.sum = vec_sub(detector.sum, old);
        detector.sum_acc2 -= dot(old, old);
        detector.sum_gyro2 -= detector.gyro2[p];
    } else ++detector.count;
    detector.acc[p] = a; detector.gyro2[p] = w2;
    detector.sum = vec_add(detector.sum, a);
    detector.sum_acc2 += dot(a, a);
    detector.sum_gyro2 += w2;
    detector.pos = (uint16_t)((p + 1u) % WINDOW_SIZE);
}
static int changed_posture(Vec3 a, Vec3 reference)
{
    float a2 = dot(a, a), b2 = dot(reference, reference), d = dot(a, reference);
    if (a2 < 0.2f || b2 < 0.2f) return 0;
    return d <= 0.0f || d*d < TILT_COS_SQUARED * a2 * b2;
}
/* Goi 1 lan cho moi mau 100 Hz moi; tra ve 1 dung 1 lan khi nga. */
static int fall_step(Vec3 a, Vec3 w, uint32_t now)
{
    float a2 = dot(a, a), w2 = dot(w, w);
    if (detector.have_sample && elapsed(now, detector.previous_sample) > MS(50)) {
        detector.state = FD_MONITOR;      /* mat mau khong duoc tinh la nam yen */
        window_reset();
    }
    detector.have_sample = 1; detector.previous_sample = now;

    if (detector.state == FD_COOLDOWN) {
        if (elapsed(now, detector.since) < MS(FALL_COOLDOWN_MS)) return 0;
        detector.state = FD_MONITOR;
        window_reset();
    }
    switch (detector.state) {
    case FD_MONITOR:
        if (a2 > IMPACT_G*IMPACT_G) {
            detector.frozen = detector.reference;
            detector.since = now; detector.state = FD_SETTLE;
        } else if (a2 < LOW_G*LOW_G || w2 > FAST_ROTATION_DPS*FAST_ROTATION_DPS) {
            detector.frozen = detector.reference;
            detector.since = now; detector.state = FD_WAIT_IMPACT;
        } else if (a2 > 0.85f*0.85f && a2 < 1.15f*1.15f && w2 < 35.0f*35.0f) {
            detector.reference = vec_add(vec_scale(detector.reference, 0.99f), vec_scale(a, 0.01f));
        }
        break;
    case FD_WAIT_IMPACT:
        if (elapsed(now, detector.since) > MS(IMPACT_WINDOW_MS)) {
            detector.state = FD_MONITOR;
        } else if (a2 > IMPACT_G*IMPACT_G) {
            detector.since = now; detector.state = FD_SETTLE;
        }
        break;
    case FD_SETTLE:
        if (elapsed(now, detector.since) >= MS(SETTLE_MS)) {
            window_reset(); detector.state = FD_VERIFY;
        }
        break;
    case FD_VERIFY: {
        if (elapsed(now, detector.since) > MS(VERIFY_TIMEOUT_MS)) {
            window_reset(); detector.state = FD_MONITOR; break;
        }
        window_push(a, w);
        if (detector.count < WINDOW_SIZE) break;
        Vec3 mean = vec_scale(detector.sum, 1.0f / (float)WINDOW_SIZE);
        float mean2 = dot(mean, mean);
        float variance = detector.sum_acc2 / (float)WINDOW_SIZE - mean2;
        float mean_w2 = detector.sum_gyro2 / (float)WINDOW_SIZE;
        int stable = mean2 > 0.8f*0.8f && mean2 < 1.2f*1.2f
            && variance < STILL_VARIANCE_G2
            && mean_w2 < STILL_GYRO_DPS*STILL_GYRO_DPS
            && a2 > 0.8f*0.8f && a2 < 1.2f*1.2f
            && w2 < STILL_GYRO_DPS*STILL_GYRO_DPS
            && changed_posture(mean, detector.frozen);
        if (!stable) detector.still_active = 0;
        else if (!detector.still_active) {
            detector.still_active = 1; detector.still_since = now;
        } else if (elapsed(now, detector.still_since) >= MS(STILL_CONFIRM_MS)) {
            detector.state = FD_COOLDOWN; detector.since = now;
            return 1;
        }
        break;
    }
    case FD_COOLDOWN: break;
    }
    return 0;
}

/* Ghi so nguyen vao chuoi (khong dung printf). */
static void append_str(char *s, unsigned *n, const char *t) { while (*t) s[(*n)++] = *t++; }
static void append_int(char *s, unsigned *n, int32_t v)
{
    char d[11]; unsigned k = 0;
    uint32_t u = (uint32_t)v;
    if (v < 0) { s[(*n)++] = '-'; u = 0u - u; }
    do { d[k++] = (char)('0' + u % 10u); u /= 10u; } while (u);
    while (k) s[(*n)++] = d[--k];
}

#ifndef SMARTCANE_TEST
/* ======================= Thanh ghi ======================= */
#define REG32(a)       (*(volatile uint32_t *)(uintptr_t)(a))
#define BIT(n)         (1u << (n))

#define RCC_CR         REG32(0x40023800u)
#define RCC_CFGR       REG32(0x40023808u)
#define RCC_APB1RSTR   REG32(0x40023820u)
#define RCC_APB2RSTR   REG32(0x40023824u)
#define RCC_AHB1ENR    REG32(0x40023830u)
#define RCC_APB1ENR    REG32(0x40023840u)
#define RCC_APB2ENR    REG32(0x40023844u)

#define GPIOA          0x40020000u
#define GPIOB          0x40020400u
#define GPIOC          0x40020800u
#define GPIO_MODER(b)  REG32((b) + 0x00u)
#define GPIO_OTYPER(b) REG32((b) + 0x04u)
#define GPIO_OSPEEDR(b) REG32((b) + 0x08u)
#define GPIO_PUPDR(b)  REG32((b) + 0x0Cu)
#define GPIO_IDR(b)    REG32((b) + 0x10u)
#define GPIO_BSRR(b)   REG32((b) + 0x18u)
#define GPIO_AFRL(b)   REG32((b) + 0x20u)
#define GPIO_AFRH(b)   REG32((b) + 0x24u)

#define TIM2_CR1       REG32(0x40000000u)
#define TIM2_DIER      REG32(0x4000000Cu)
#define TIM2_SR        REG32(0x40000010u)
#define TIM2_EGR       REG32(0x40000014u)
#define TIM2_CCMR1     REG32(0x40000018u)
#define TIM2_CCMR2     REG32(0x4000001Cu)
#define TIM2_CCER      REG32(0x40000020u)
#define TIM2_CNT       REG32(0x40000024u)
#define TIM2_PSC       REG32(0x40000028u)
#define TIM2_ARR       REG32(0x4000002Cu)
#define TIM2_CCR1      REG32(0x40000034u)
#define TIM2_CCR2      REG32(0x40000038u)
#define TIM2_CCR3      REG32(0x4000003Cu)
#define TIM2_CCR4      REG32(0x40000040u)

#define USART1_SR      REG32(0x40011000u)
#define USART1_DR      REG32(0x40011004u)
#define USART1_BRR     REG32(0x40011008u)
#define USART1_CR1     REG32(0x4001100Cu)
#define USART1_CR2     REG32(0x40011010u)
#define USART1_CR3     REG32(0x40011014u)

#define I2C1_CR1       REG32(0x40005400u)
#define I2C1_CR2       REG32(0x40005404u)
#define I2C1_OAR1      REG32(0x40005408u)
#define I2C1_DR        REG32(0x40005410u)
#define I2C1_SR1       REG32(0x40005414u)
#define I2C1_SR2       REG32(0x40005418u)
#define I2C1_CCR       REG32(0x4000541Cu)
#define I2C1_TRISE     REG32(0x40005420u)
#define I2C_PE         BIT(0)
#define I2C_START      BIT(8)
#define I2C_STOP       BIT(9)
#define I2C_ACK        BIT(10)
#define I2C_POS        BIT(11)
#define SR1_SB         BIT(0)
#define SR1_ADDR       BIT(1)
#define SR1_BTF        BIT(2)
#define SR1_RXNE       BIT(6)
#define SR1_TXE        BIT(7)
#define SR1_ERRORS     0x0F00u   /* BERR, ARLO, AF, OVR */

#define SYSTICK_CTRL   REG32(0xE000E010u)
#define MPU_ADDR       0x68u

/* Dat che do 2 bit cho mot chan GPIO. */
static void pin_mode(uint32_t port, unsigned pin, uint32_t mode, uint32_t pull)
{
    GPIO_PUPDR(port) = (GPIO_PUPDR(port) & ~(3u << (pin*2u))) | (pull << (pin*2u));
    GPIO_MODER(port) = (GPIO_MODER(port) & ~(3u << (pin*2u))) | (mode << (pin*2u));
}
static void pin_af(uint32_t port, unsigned pin, uint32_t af)
{
    if (pin < 8u) GPIO_AFRL(port) = (GPIO_AFRL(port) & ~(15u << (pin*4u))) | (af << (pin*4u));
    else GPIO_AFRH(port) = (GPIO_AFRH(port) & ~(15u << ((pin-8u)*4u))) | (af << ((pin-8u)*4u));
    pin_mode(port, pin, 2u, (GPIO_PUPDR(port) >> (pin*2u)) & 3u);
}

/* TIM2 32 bit, dem 1 MHz: dong ho chung cho toan chuong trinh. */
static uint32_t micros(void) { return TIM2_CNT; }
static void delay_us(uint32_t d) { uint32_t t = micros(); while (elapsed(micros(), t) < d) { } }

static void board_init(void)
{
    RCC_CR |= BIT(0);                     /* HSI 16 MHz */
    while (!(RCC_CR & BIT(1))) { }
    RCC_CFGR &= ~0xFCF3u;                 /* SYSCLK = HSI, AHB/APB1/APB2 chia 1 */
    while (RCC_CFGR & 0xCu) { }
    SYSTICK_CTRL = 0;                     /* khong dung ngat */

    RCC_AHB1ENR |= BIT(0) | BIT(1) | BIT(2);        /* GPIOA, B, C */
    RCC_APB1ENR |= BIT(0) | BIT(21);                /* TIM2, I2C1 */
    RCC_APB2ENR |= BIT(4);                          /* USART1 */
    (void)RCC_APB2ENR;
    RCC_APB1RSTR |= BIT(0) | BIT(21); RCC_APB1RSTR &= ~(BIT(0) | BIT(21));
    RCC_APB2RSTR |= BIT(4);           RCC_APB2RSTR &= ~BIT(4);

    /* TIM2: 16 MHz / 16 = 1 MHz. CKD=10 chi anh huong bo loc input capture. */
    TIM2_CR1 = BIT(9); TIM2_DIER = 0; TIM2_CCER = 0;
    TIM2_PSC = 15; TIM2_ARR = 0xFFFFFFFFu;
    TIM2_EGR = 1; TIM2_SR = 0; TIM2_CR1 = BIT(9) | BIT(0);

    /* USART1: PA9 TX, PA10 RX (keo len), AF7, 9600 baud. */
    GPIO_OSPEEDR(GPIOA) |= (2u << 18) | (2u << 20);
    pin_mode(GPIOA, 10, 0u, 1u);
    pin_af(GPIOA, 9, 7u); pin_af(GPIOA, 10, 7u);
    USART1_CR1 = 0; USART1_CR2 = 0; USART1_CR3 = 0;
    USART1_BRR = 1667;                    /* 16e6/9600 = 1666.7 */
    USART1_CR1 = BIT(13) | BIT(3) | BIT(2);   /* UE, TE, RE */

    /* Nut PB12 vao, keo len. LED PC13 ra, tat (muc cao). */
    pin_mode(GPIOB, 12, 0u, 1u);
    GPIO_BSRR(GPIOC) = BIT(13);
    GPIO_OTYPER(GPIOC) &= ~BIT(13);
    pin_mode(GPIOC, 13, 1u, 0u);
}

/* ---- UART: bo dem vong, moi lan goi day toi da 1 byte ---- */
#define TX_SIZE 512u
static char tx_buf[TX_SIZE];
static uint16_t tx_head, tx_tail;
static void uart_task(void)
{
    if (tx_head != tx_tail && (USART1_SR & BIT(7))) {
        USART1_DR = (uint8_t)tx_buf[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) % TX_SIZE);
    }
}
/* Dong thuong bi bo neu bo dem gan day; dong quan trong (SOS/FALL) luon co cho. */
static void uart_line(const char *s, int critical)
{
    uint16_t n = 0;
    while (s[n]) ++n;
    uint16_t free_space = (uint16_t)((tx_tail + TX_SIZE - tx_head - 1u) % TX_SIZE);
    if (free_space < n + (critical ? 0u : 64u)) return;
    for (uint16_t i = 0; i < n; ++i) {
        tx_buf[tx_head] = s[i];
        tx_head = (uint16_t)((tx_head + 1u) % TX_SIZE);
    }
}

/* ---- 2 x HC-SR04, Echo bat bang TIM2 (AF1) ----
 *   Cam bien 1: TRIG PB4, ECHO PA0 = TIM2_CH1. CC1 canh len, CC2 canh xuong (ca hai tren TI1).
 *   Cam bien 2: TRIG PB5, ECHO PA2 = TIM2_CH3. CC3 canh len, CC4 canh xuong (ca hai tren TI3).
 * Phan cung chot ca hai canh, vong lap chi doc co; khong can ngat.
 * Hai cam bien phat xen ke cach nhau US_PERIOD_MS. */
typedef enum { ECHO_WAIT, ECHO_OK, ECHO_HIGH, ECHO_NO_RISE, ECHO_NO_FALL,
               ECHO_OVERRUN, ECHO_RANGE } EchoStatus;
static int8_t us_active = -1;          /* cam bien dang cho echo, -1 = khong */
static uint8_t us_next;
static uint32_t us_epoch, us_last_ping, us_width[2];
static EchoStatus us_status[2];

static void sonar_init(void)
{
    /* CCxS=01 (TIx truc tiep) cho canh len, CCyS=10 (cung TIx) cho canh xuong.
     * ICxF=1100: mau 8 lan o 250 kHz, xung nhieu ngan hon ~32 us bi loc bo. */
    const uint32_t pair = 1u | (0xCu << 4) | (2u << 8) | (0xCu << 12);
    for (unsigned i = 0; i < 2u; ++i) {
        if (!sonar_enabled(i)) continue;
        unsigned trig = 4u + i, echo = i ? 2u : 0u;
        GPIO_BSRR(GPIOB) = BIT(trig + 16u);
        GPIO_OTYPER(GPIOB) &= ~BIT(trig);
        pin_mode(GPIOB, trig, 1u, 0u);    /* PB4 mac dinh la NJTRST, chuyen sang output */
        pin_mode(GPIOA, echo, 0u, 0u);
        pin_af(GPIOA, echo, 1u);
    }
    TIM2_CCMR1 = pair;
    TIM2_CCMR2 = pair;
    us_next = (uint8_t)(sonar_enabled(0) ? 0u : 1u);
    us_last_ping = micros() - MS(US_PERIOD_MS);
}
static void sonar_task(void)
{
    uint32_t now = micros();
    if (us_active >= 0) {
        unsigned i = (unsigned)us_active;
        const uint32_t rise = BIT(1u + 2u*i), got = rise | (rise << 1);
        const uint32_t over = (BIT(9) | BIT(10)) << (2u*i);
        uint32_t sr = TIM2_SR;
        if (!(sr & over) && (sr & got) != got && elapsed(now, us_epoch) < MS(US_TIMEOUT_MS))
            return;
        TIM2_CCER = 0;                    /* dong bang thanh ghi bat truoc khi doc */
        sr = TIM2_SR;
        uint32_t w = 0;
        EchoStatus st;
        if (sr & over) st = ECHO_OVERRUN;
        else if ((sr & got) == got) {
            w = i ? echo_width(TIM2_CCR3, TIM2_CCR4, us_epoch)
                  : echo_width(TIM2_CCR1, TIM2_CCR2, us_epoch);
            st = (w >= ECHO_MIN_US && w <= ECHO_MAX_US) ? ECHO_OK : ECHO_RANGE;
        } else st = (sr & rise) ? ECHO_NO_FALL : ECHO_NO_RISE;
        TIM2_SR = 0; us_active = -1;
        us_status[i] = st; us_width[i] = w;
        range_update(&ranges[i], st == ECHO_OK ? w : 0u, now);
        return;
    }
    if (elapsed(now, us_last_ping) < MS(US_PERIOD_MS)) return;
    us_last_ping = now;
    unsigned i = us_next;
    if (sonar_enabled(i ^ 1u)) us_next = (uint8_t)(i ^ 1u);
    if (GPIO_IDR(GPIOA) & (i ? BIT(2) : BIT(0))) {   /* Echo van cao: cam bien ket */
        us_status[i] = ECHO_HIGH; us_width[i] = 0;
        range_update(&ranges[i], 0, now);
        return;
    }
    GPIO_BSRR(GPIOB) = BIT(4u + i);
    delay_us(12);
    GPIO_BSRR(GPIOB) = BIT(4u + i + 16u);
    TIM2_SR = 0;                          /* chi bat canh sau khi ha Trig */
    us_epoch = micros();
    TIM2_CCER = i ? 0x3100u : 0x0031u;    /* CCx canh len, CCy canh xuong */
    us_active = (int8_t)i;
}

/* ---- I2C1 100 kHz: SCL PB8, SDA PB9 (AF4, open-drain) ---- */
static int wait_lines_high(uint32_t mask)
{
    uint32_t t = micros();
    while ((GPIO_IDR(GPIOB) & mask) != mask) {
        uart_task();
        if (elapsed(micros(), t) > MS(2)) return 0;
    }
    return 1;
}
static int i2c_init(void)
{
    I2C1_CR1 = 0;
    /* Giai phong bus neu slave giu SDA: tao toi da 9 xung SCL roi STOP. */
    GPIO_BSRR(GPIOB) = BIT(8) | BIT(9);
    GPIO_OTYPER(GPIOB) |= BIT(8) | BIT(9);
    pin_mode(GPIOB, 8, 1u, 1u); pin_mode(GPIOB, 9, 1u, 1u);
    if (!wait_lines_high(BIT(8))) return 0;
    for (unsigned i = 0; i < 9u && !(GPIO_IDR(GPIOB) & BIT(9)); ++i) {
        GPIO_BSRR(GPIOB) = BIT(8 + 16); delay_us(5);
        GPIO_BSRR(GPIOB) = BIT(8);
        if (!wait_lines_high(BIT(8))) return 0;
        delay_us(5);
    }
    GPIO_BSRR(GPIOB) = BIT(8 + 16) | BIT(9 + 16); delay_us(5);
    GPIO_BSRR(GPIOB) = BIT(8); delay_us(5);
    GPIO_BSRR(GPIOB) = BIT(9); delay_us(5);
    if (!wait_lines_high(BIT(8) | BIT(9))) return 0;

    GPIO_OSPEEDR(GPIOB) |= (2u << 16) | (2u << 18);
    pin_af(GPIOB, 8, 4u); pin_af(GPIOB, 9, 4u);
    RCC_APB1RSTR |= BIT(21); RCC_APB1RSTR &= ~BIT(21);
    I2C1_CR2 = 16;                        /* PCLK1 16 MHz */
    I2C1_OAR1 = BIT(14);
    I2C1_CCR = 80;                        /* 16e6 / (2*80) = 100 kHz */
    I2C1_TRISE = 17;                      /* 1000 ns * 16 MHz + 1 */
    I2C1_CR1 = I2C_PE | I2C_ACK;
    return 1;
}
static int wait_sr1(uint32_t flag, uint32_t t0)
{
    while (!(I2C1_SR1 & flag)) {
        uart_task();
        if ((I2C1_SR1 & SR1_ERRORS) || elapsed(micros(), t0) > MS(5)) return 0;
    }
    return 1;
}
static void clear_addr(void) { (void)I2C1_SR1; (void)I2C1_SR2; }
static int i2c_abort(void) { I2C1_CR1 |= I2C_STOP; I2C1_CR1 = 0; return 0; }
static int i2c_start_write(uint32_t t0)
{
    while (I2C1_SR2 & BIT(1)) {           /* BUSY */
        uart_task();
        if (elapsed(micros(), t0) > MS(5)) return 0;
    }
    I2C1_CR1 = (I2C1_CR1 & ~I2C_POS) | I2C_ACK | I2C_START;
    if (!wait_sr1(SR1_SB, t0)) return 0;
    I2C1_DR = MPU_ADDR << 1;
    if (!wait_sr1(SR1_ADDR, t0)) return 0;
    clear_addr();
    return 1;
}
static int mpu_write(uint8_t reg, uint8_t value)
{
    uint32_t t0 = micros();
    if (!i2c_start_write(t0) || !wait_sr1(SR1_TXE, t0)) return i2c_abort();
    I2C1_DR = reg;
    if (!wait_sr1(SR1_TXE, t0)) return i2c_abort();
    I2C1_DR = value;
    if (!wait_sr1(SR1_BTF, t0)) return i2c_abort();
    I2C1_CR1 |= I2C_STOP;
    return 1;
}
/* Doc n byte (n = 1 hoac n >= 3) theo quy trinh RM0383 muc 18.3.3. */
static int mpu_read(uint8_t reg, uint8_t *out, uint8_t n)
{
    if (n == 0u || n == 2u) return 0;
    uint32_t t0 = micros();
    if (!i2c_start_write(t0) || !wait_sr1(SR1_TXE, t0)) return i2c_abort();
    I2C1_DR = reg;
    if (!wait_sr1(SR1_BTF, t0)) return i2c_abort();
    I2C1_CR1 |= I2C_START;
    if (!wait_sr1(SR1_SB, t0)) return i2c_abort();
    I2C1_DR = (MPU_ADDR << 1) | 1u;
    if (!wait_sr1(SR1_ADDR, t0)) return i2c_abort();
    if (n == 1u) {
        I2C1_CR1 &= ~I2C_ACK;
        clear_addr();
        I2C1_CR1 |= I2C_STOP;
        if (!wait_sr1(SR1_RXNE, t0)) return i2c_abort();
        *out = (uint8_t)I2C1_DR;
    } else {
        clear_addr();
        while (n > 3u) {
            if (!wait_sr1(SR1_BTF, t0)) return i2c_abort();
            *out++ = (uint8_t)I2C1_DR; --n;
        }
        if (!wait_sr1(SR1_BTF, t0)) return i2c_abort();
        I2C1_CR1 &= ~I2C_ACK;
        *out++ = (uint8_t)I2C1_DR;
        if (!wait_sr1(SR1_BTF, t0)) return i2c_abort();
        I2C1_CR1 |= I2C_STOP;
        *out++ = (uint8_t)I2C1_DR;
        *out = (uint8_t)I2C1_DR;
    }
    I2C1_CR1 |= I2C_ACK;
    return 1;
}

/* ---- Coi PB0, LED PC13 ---- */
static uint8_t alarm_on, led_pulse;
static uint32_t alarm_since, alarm_len, led_since;

static void buzzer_set(int on)
{
    int high = BUZZER_ACTIVE_LOW ? !on : on;
    GPIO_BSRR(GPIOB) = high ? BIT(0) : BIT(16);
}
static void buzzer_init(void)
{
    buzzer_set(0);
    GPIO_OTYPER(GPIOB) &= ~BIT(0);
    pin_mode(GPIOB, 0, 1u, 0u);
}
static void alarm_start(uint32_t ms)
{
    if (ms == 0u) return;
    alarm_since = micros(); alarm_len = MS(ms); alarm_on = 1;
}
static void buzzer_task(uint32_t now)
{
    if (alarm_on) {
        uint32_t age = elapsed(now, alarm_since);
        if (age < alarm_len) { buzzer_set(age % MS(600) < MS(400)); return; }
        alarm_on = 0;
    }
    buzzer_set(nearest_near(now) >= 0);   /* 1 trong 2 cam bien < 20 cm: keu */
}
static void led_task(uint32_t now, int calibrating)
{
    if (led_pulse && elapsed(now, led_since) >= MS(800)) led_pulse = 0;
    int on = led_pulse || (calibrating && (elapsed(now, 0) / MS(250)) & 1u);
    GPIO_BSRR(GPIOC) = on ? BIT(13 + 16) : BIT(13);
}
static void send_alert(int is_fall)
{
    uart_line(is_fall ? "FALL\n" : "SOS\n", 1);
    led_since = micros(); led_pulse = 1;
    alarm_start(ALARM_MS);
}

/* ---- Nut SOS: chong doi 50 ms, giu SOS_HOLD_MS moi gui ---- */
static void button_task(uint32_t now)
{
    static uint8_t raw_prev = 1, stable = 1, sent = 0;
    static uint32_t changed, pressed;
    uint8_t raw = (GPIO_IDR(GPIOB) & BIT(12)) ? 1u : 0u;
    if (raw != raw_prev) { raw_prev = raw; changed = now; }
    if (raw != stable && elapsed(now, changed) >= MS(50)) {
        stable = raw; sent = 0;
        if (!stable) { pressed = now; uart_line("BTN:DOWN\n", 0); }
        else uart_line("BTN:UP\n", 0);
    }
    if (!stable && !sent && elapsed(now, pressed) >= MS(SOS_HOLD_MS)) {
        sent = 1;
        send_alert(TEST_FALL_ON_BUTTON ? 1 : 0);
    }
}

/* ---- Su kien vat can: bao OBST/CLEAR khi trang thai on dinh 200 ms ---- */
static void obstacle_task(uint32_t now)
{
    static uint8_t reported, pending;
    static uint32_t since;
    int who = nearest_near(now);
    uint8_t near = who >= 0;
    if (near != pending) { pending = near; since = now; }
    if (pending != reported && elapsed(now, since) >= MS(NEAR_EVENT_MS)) {
        reported = pending;
        if (reported) {
            char s[32]; unsigned n = 0;
            append_str(s, &n, "OBST:"); append_int(s, &n, ranges[who].cm);
            s[n++] = ','; s[n++] = (char)('1' + who); s[n++] = '\n'; s[n] = 0;
            uart_line(s, 0);
        } else uart_line("CLEAR\n", 0);
    }
}

/* ---- MPU6050: khoi tao theo trang thai, doc khi co mau moi ---- */
typedef enum { MPU_OFF, MPU_RESET_WAIT, MPU_START_WAIT, MPU_RUN } MpuState;
static MpuState mpu_state;
static uint32_t mpu_since, mpu_next, last_fresh;
static uint8_t calibrated;
static uint16_t cal_count;
static Vec3 gyro_bias, cal_a, cal_w, cal_prev;
static float cal_a2, cal_w2;

static void calibration_clear(void)
{
    cal_count = 0; cal_a = (Vec3){0, 0, 0}; cal_w = (Vec3){0, 0, 0};
    cal_a2 = 0; cal_w2 = 0;
}
static void sensor_failed(void)
{
    mpu_state = MPU_OFF; mpu_since = micros();
    calibrated = 0; calibration_clear();
    fall_reset((Vec3){0, 0, 1});
    uart_line("MPU_ERR\n", 0);
}
static int16_t s16(const uint8_t *p) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }

static void process_sample(Vec3 a, Vec3 w, uint32_t now)
{
    if (!calibrated) {
        /* Can ~2 s nam yen o tu the dung de lay bias gyro va tu the goc. */
        Vec3 delta = vec_sub(a, cal_prev); cal_prev = a;
        float a2 = dot(a, a);
        if (a2 < 0.85f*0.85f || a2 > 1.15f*1.15f || dot(w, w) > 20.0f*20.0f
            || (cal_count && dot(delta, delta) > 0.08f*0.08f)) {
            calibration_clear(); return;
        }
        cal_a = vec_add(cal_a, a); cal_w = vec_add(cal_w, w);
        cal_a2 += a2; cal_w2 += dot(w, w);
        if (++cal_count < 200u) return;
        Vec3 mean_a = vec_scale(cal_a, 1.0f / 200.0f);
        Vec3 mean_w = vec_scale(cal_w, 1.0f / 200.0f);
        if (cal_a2 / 200.0f - dot(mean_a, mean_a) > 0.0025f
            || cal_w2 / 200.0f - dot(mean_w, mean_w) > 4.0f) {
            calibration_clear(); return;
        }
        gyro_bias = mean_w; calibrated = 1;
        fall_reset(mean_a);
        attitude_reset(mean_a);
        uart_line("MPU_READY\n", 0);
        if (!alarm_on) alarm_start(100);
        return;
    }
    w = vec_sub(w, gyro_bias);
    attitude_update(a, w, now);
    if (fall_step(a, w, now)) send_alert(1);
}
static void mpu_task(uint32_t now)
{
    switch (mpu_state) {
    case MPU_OFF:
        if (elapsed(now, mpu_since) < MS(3000)) return;
        if (!i2c_init() || !mpu_write(0x6B, 0x80)) { sensor_failed(); return; }  /* reset */
        mpu_state = MPU_RESET_WAIT; mpu_since = micros();
        return;
    case MPU_RESET_WAIT: {
        if (elapsed(now, mpu_since) < MS(100)) return;
        uint8_t id = 0;
        if (!mpu_read(0x75, &id, 1) || id != 0x68
            || !mpu_write(0x6B, 0x01)     /* clock PLL gyro X */
            || !mpu_write(0x6C, 0x00)
            || !mpu_write(0x1A, 0x03)     /* DLPF 44 Hz */
            || !mpu_write(0x19, 9)        /* 1 kHz / (1+9) = 100 Hz */
            || !mpu_write(0x1B, 0x08)     /* gyro +-500 dps */
            || !mpu_write(0x1C, 0x10)     /* gia toc +-8 g */
            || !mpu_write(0x38, 0x01)) {  /* DATA_RDY */
            sensor_failed(); return;
        }
        mpu_state = MPU_START_WAIT; mpu_since = micros();
        return;
    }
    case MPU_START_WAIT:
        if (elapsed(now, mpu_since) < MS(100)) return;
        calibration_clear(); calibrated = 0;
        last_fresh = now; mpu_next = now;
        uart_line("MPU_CAL\n", 0);
        mpu_state = MPU_RUN;
        return;
    case MPU_RUN:
        break;
    }
    if ((int32_t)(now - mpu_next) < 0) return;    /* chua toi luc co mau moi */
    uint8_t st = 0;
    if (!mpu_read(0x3A, &st, 1)) { sensor_failed(); return; }  /* doc INT_STATUS xoa co */
    if (!(st & 1u)) {
        mpu_next = now + MS(1);
        if (elapsed(now, last_fresh) > MS(200)) sensor_failed();
        return;
    }
    uint8_t b[14];
    if (!mpu_read(0x3B, b, 14)) { sensor_failed(); return; }
    now = micros();
    mpu_next = now + MS(9);               /* mau ke tiep sau ~10 ms */
    if (elapsed(now, last_fresh) > MS(50) && calibrated) {
        calibrated = 0; calibration_clear(); uart_line("MPU_CAL\n", 0);
    }
    last_fresh = now;
    Vec3 a = {(float)s16(b + 0) / 4096.0f, (float)s16(b + 2) / 4096.0f, (float)s16(b + 4) / 4096.0f};
    Vec3 w = {(float)s16(b + 8) / 65.5f, (float)s16(b + 10) / 65.5f, (float)s16(b + 12) / 65.5f};
    process_sample(a, w, now);
}

/* ---- Bao cao moi giay ---- */
static void telemetry(uint32_t now)
{
    uart_line("OK\n", 0);
    char s[40]; unsigned n = 0;
    append_str(s, &n, "DIST:");
    append_int(s, &n, range_cm(0, now)); s[n++] = ',';
    append_int(s, &n, range_cm(1, now)); s[n++] = '\n'; s[n] = 0;
    uart_line(s, 0);
    if (calibrated && att.ready) {
        n = 0;
        append_str(s, &n, "IMU:");
        append_int(s, &n, round_i(att.pitch)); s[n++] = ',';
        append_int(s, &n, round_i(att.roll));  s[n++] = ',';
        append_int(s, &n, round_i(attitude_tilt()));
        s[n++] = '\n'; s[n] = 0;
        uart_line(s, 0);
    }
#if DEBUG_SONAR
    static const char *const names[] = {"WAIT", "OK", "ECHO_HIGH", "NO_RISE",
                                        "NO_FALL", "OVERRUN", "RANGE"};
    for (unsigned i = 0; i < 2u; ++i) {
        if (!sonar_enabled(i)) continue;
        n = 0;
        append_str(s, &n, i ? "US2:" : "US1:"); append_str(s, &n, names[us_status[i]]);
        s[n++] = ','; append_int(s, &n, (int32_t)us_width[i]); s[n++] = '\n'; s[n] = 0;
        uart_line(s, 0);
    }
#endif
}

int main(void)
{
    board_init();
    sonar_init();
    buzzer_init();
    fall_reset((Vec3){0, 0, 1});
    attitude_reset((Vec3){0, 0, 1});
    uart_line("BOOT:SMART_CANE_V4\n", 0);
    alarm_start(200);                     /* bip khoi dong */
    mpu_since = micros() - MS(3000);      /* khoi tao MPU ngay */
    uint32_t last_report = micros();
    for (;;) {
        uint32_t now = micros();
        uart_task();
        sonar_task();
        button_task(now);
        mpu_task(now);
        now = micros();
        obstacle_task(now);
        buzzer_task(now);
        led_task(now, !calibrated);
        if (elapsed(now, last_report) >= MS(TELEMETRY_MS)) {
            last_report = now;
            telemetry(now);
        }
    }
}
#endif
