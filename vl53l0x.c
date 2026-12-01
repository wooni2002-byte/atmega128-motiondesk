/*
 * VL53L0X 드라이버 (ATmega128, 16MHz, TWI/I2C)
 * Pololu VL53L0X 라이브러리의 초기화 순서를 C로 옮긴 것.
 * SCL = PD0, SDA = PD1
 *
 * 생략한 부분: 측정 시간(timing budget) 재계산, 장거리 모드 등
 *  -> 책상 높이 측정(수십 cm 이내)에는 영향 없음
 */
#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include "vl53l0x.h"

#define ADDR_W 0x52   // 0x29 << 1 | 0
#define ADDR_R 0x53   // 0x29 << 1 | 1

#define SYSRANGE_START                              0x00
#define SYSTEM_SEQUENCE_CONFIG                      0x01
#define SYSTEM_INTERRUPT_CONFIG_GPIO                0x0A
#define SYSTEM_INTERRUPT_CLEAR                      0x0B
#define RESULT_INTERRUPT_STATUS                     0x13
#define RESULT_RANGE_STATUS                         0x14
#define MSRC_CONFIG_CONTROL                         0x60
#define FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT 0x44
#define GPIO_HV_MUX_ACTIVE_HIGH                     0x84
#define GLOBAL_CONFIG_SPAD_ENABLES_REF_0            0xB0
#define GLOBAL_CONFIG_REF_EN_START_SELECT           0xB6
#define DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD         0x4E
#define DYNAMIC_SPAD_REF_EN_START_OFFSET            0x4F
#define VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV           0x89
#define IDENTIFICATION_MODEL_ID                     0xC0

static uint8_t stop_variable = 0;

/* ================= TWI (I2C) ================= */
static void twi_init(void) {
    TWSR = 0x00;
    TWBR = 72;                    // 16MHz -> 약 100kHz
}

static uint8_t twi_wait(void) {   // 센서가 빠져도 멈추지 않게 타임아웃
    uint16_t t = 0;
    while (!(TWCR & (1 << TWINT))) {
        if (++t == 0) return 0;
    }
    return 1;
}

static void twi_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);
}

static uint8_t twi_start(uint8_t addr_rw) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    if (!twi_wait()) return 0;
    uint8_t s = TWSR & 0xF8;
    if (s != 0x08 && s != 0x10) return 0;      // START / REPEATED START
    TWDR = addr_rw;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return 0;
    s = TWSR & 0xF8;
    return (s == 0x18 || s == 0x40);           // SLA+W ACK / SLA+R ACK
}

static uint8_t twi_write_byte(uint8_t d) {
    TWDR = d;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return 0;
    return ((TWSR & 0xF8) == 0x28);            // DATA ACK
}

static uint8_t twi_read_byte(uint8_t ack, uint8_t *d) {
    TWCR = (1 << TWINT) | (1 << TWEN) | (ack ? (1 << TWEA) : 0);
    if (!twi_wait()) return 0;
    *d = TWDR;
    return 1;
}

/* ================= 레지스터 읽기/쓰기 ================= */
static uint8_t reg_write(uint8_t reg, uint8_t val) {
    uint8_t ok = twi_start(ADDR_W) && twi_write_byte(reg) && twi_write_byte(val);
    twi_stop();
    return ok;
}

static uint8_t reg_write16(uint8_t reg, uint16_t val) {
    uint8_t ok = twi_start(ADDR_W) && twi_write_byte(reg)
              && twi_write_byte(val >> 8) && twi_write_byte(val & 0xFF);
    twi_stop();
    return ok;
}

static uint8_t reg_write_multi(uint8_t reg, const uint8_t *buf, uint8_t n) {
    uint8_t ok = twi_start(ADDR_W) && twi_write_byte(reg);
    for (uint8_t i = 0; ok && i < n; i++) ok = twi_write_byte(buf[i]);
    twi_stop();
    return ok;
}

static uint8_t reg_read(uint8_t reg, uint8_t *v) {
    uint8_t ok = twi_start(ADDR_W) && twi_write_byte(reg)
              && twi_start(ADDR_R) && twi_read_byte(0, v);
    twi_stop();
    return ok;
}

static uint8_t reg_read16(uint8_t reg, uint16_t *v) {
    uint8_t hi = 0, lo = 0;
    uint8_t ok = twi_start(ADDR_W) && twi_write_byte(reg)
              && twi_start(ADDR_R) && twi_read_byte(1, &hi) && twi_read_byte(0, &lo);
    twi_stop();
    *v = ((uint16_t)hi << 8) | lo;
    return ok;
}

static uint8_t reg_read_multi(uint8_t reg, uint8_t *buf, uint8_t n) {
    uint8_t ok = twi_start(ADDR_W) && twi_write_byte(reg) && twi_start(ADDR_R);
    for (uint8_t i = 0; ok && i < n; i++) ok = twi_read_byte(i < n - 1, &buf[i]);
    twi_stop();
    return ok;
}

// 짧게 쓰기 위한 도우미 (결과 무시 / 값 반환)
static void w(uint8_t r, uint8_t v) { reg_write(r, v); }
static uint8_t r8(uint8_t r) { uint8_t v = 0; reg_read(r, &v); return v; }

/* ================= 초기화 도우미 ================= */
static uint8_t get_spad_info(uint8_t *count, uint8_t *is_aperture) {
    w(0x80, 0x01); w(0xFF, 0x01); w(0x00, 0x00);
    w(0xFF, 0x06); w(0x83, r8(0x83) | 0x04);
    w(0xFF, 0x07); w(0x81, 0x01);
    w(0x80, 0x01);
    w(0x94, 0x6B);
    w(0x83, 0x00);

    uint16_t t = 0;
    while (r8(0x83) == 0x00) {
        _delay_us(100);
        if (++t > 5000) return 0;              // 약 0.5초 타임아웃
    }
    w(0x83, 0x01);
    uint8_t tmp = r8(0x92);
    *count = tmp & 0x7F;
    *is_aperture = (tmp >> 7) & 0x01;

    w(0x81, 0x00);
    w(0xFF, 0x06); w(0x83, r8(0x83) & ~0x04);
    w(0xFF, 0x01); w(0x00, 0x01);
    w(0xFF, 0x00); w(0x80, 0x00);
    return 1;
}

static uint8_t single_ref_calibration(uint8_t vhv_init_byte) {
    w(SYSRANGE_START, 0x01 | vhv_init_byte);
    uint16_t t = 0;
    while ((r8(RESULT_INTERRUPT_STATUS) & 0x07) == 0) {
        _delay_us(100);
        if (++t > 5000) return 0;
    }
    w(SYSTEM_INTERRUPT_CLEAR, 0x01);
    w(SYSRANGE_START, 0x00);
    return 1;
}

// ST 기본 튜닝값 (레지스터, 값) 쌍
static const uint8_t tuning[][2] PROGMEM = {
    {0xFF,0x01},{0x00,0x00},
    {0xFF,0x00},{0x09,0x00},{0x10,0x00},{0x11,0x00},
    {0x24,0x01},{0x25,0xFF},{0x75,0x00},
    {0xFF,0x01},{0x4E,0x2C},{0x48,0x00},{0x30,0x20},
    {0xFF,0x00},{0x30,0x09},{0x54,0x00},{0x31,0x04},{0x32,0x03},
    {0x40,0x83},{0x46,0x25},{0x60,0x00},{0x27,0x00},{0x50,0x06},
    {0x51,0x00},{0x52,0x96},{0x56,0x08},{0x57,0x30},{0x61,0x00},
    {0x62,0x00},{0x64,0x00},{0x65,0x00},{0x66,0xA0},
    {0xFF,0x01},{0x22,0x32},{0x47,0x14},{0x49,0xFF},{0x4A,0x00},
    {0xFF,0x00},{0x7A,0x0A},{0x7B,0x00},{0x78,0x21},
    {0xFF,0x01},{0x23,0x34},{0x42,0x00},{0x44,0xFF},{0x45,0x26},
    {0x46,0x05},{0x40,0x40},{0x0E,0x06},{0x20,0x1A},{0x43,0x40},
    {0xFF,0x00},{0x34,0x03},{0x35,0x44},
    {0xFF,0x01},{0x31,0x04},{0x4B,0x09},{0x4C,0x05},{0x4D,0x04},
    {0xFF,0x00},{0x44,0x00},{0x45,0x20},{0x47,0x08},{0x48,0x28},
    {0x67,0x00},{0x70,0x04},{0x71,0x01},{0x72,0xFE},{0x76,0x00},{0x77,0x00},
    {0xFF,0x01},{0x0D,0x01},
    {0xFF,0x00},{0x80,0x01},{0x01,0xF8},
    {0xFF,0x01},{0x8E,0x01},{0x00,0x01},
    {0xFF,0x00},{0x80,0x00}
};

/* ================= 공개 함수 ================= */
uint8_t vl53l0x_init(void) {
    twi_init();
    _delay_ms(5);

    // 센서가 연결되어 있는지 확인 (모델 ID = 0xEE)
    uint8_t id = 0;
    if (!reg_read(IDENTIFICATION_MODEL_ID, &id) || id != 0xEE) return 0;

    // Pololu 모듈은 I/O 2.8V 모드 사용
    w(VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, r8(VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV) | 0x01);

    w(0x88, 0x00);                                   // I2C 표준 모드
    w(0x80, 0x01); w(0xFF, 0x01); w(0x00, 0x00);
    stop_variable = r8(0x91);
    w(0x00, 0x01); w(0xFF, 0x00); w(0x80, 0x00);

    w(MSRC_CONFIG_CONTROL, r8(MSRC_CONFIG_CONTROL) | 0x12);
    reg_write16(FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, 32);   // 0.25 MCPS
    w(SYSTEM_SEQUENCE_CONFIG, 0xFF);

    // SPAD 설정
    uint8_t spad_count = 0, is_aperture = 0;
    if (!get_spad_info(&spad_count, &is_aperture)) return 0;

    uint8_t ref_spad_map[6];
    if (!reg_read_multi(GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6)) return 0;

    w(0xFF, 0x01);
    w(DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
    w(DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
    w(0xFF, 0x00);
    w(GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);

    uint8_t first_spad = is_aperture ? 12 : 0;
    uint8_t enabled = 0;
    for (uint8_t i = 0; i < 48; i++) {
        if (i < first_spad || enabled == spad_count) {
            ref_spad_map[i / 8] &= ~(1 << (i % 8));
        } else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x01) {
            enabled++;
        }
    }
    reg_write_multi(GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    // 튜닝 설정 로드
    for (uint8_t i = 0; i < sizeof(tuning) / 2; i++) {
        w(pgm_read_byte(&tuning[i][0]), pgm_read_byte(&tuning[i][1]));
    }

    // 인터럽트 설정: "새 측정값 준비됨"
    w(SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    w(GPIO_HV_MUX_ACTIVE_HIGH, r8(GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10);
    w(SYSTEM_INTERRUPT_CLEAR, 0x01);

    w(SYSTEM_SEQUENCE_CONFIG, 0xE8);

    // 보정(캘리브레이션)
    w(SYSTEM_SEQUENCE_CONFIG, 0x01);
    if (!single_ref_calibration(0x40)) return 0;
    w(SYSTEM_SEQUENCE_CONFIG, 0x02);
    if (!single_ref_calibration(0x00)) return 0;
    w(SYSTEM_SEQUENCE_CONFIG, 0xE8);

    // 연속 측정 시작 (back-to-back)
    w(0x80, 0x01); w(0xFF, 0x01); w(0x00, 0x00);
    w(0x91, stop_variable);
    w(0x00, 0x01); w(0xFF, 0x00); w(0x80, 0x00);
    w(SYSRANGE_START, 0x02);

    return 1;
}

uint16_t read_distance_mm(void) {
    static uint16_t last_good = 0xFFFF;   // 유효한 값이 나오기 전에는 오류 상태
    static uint8_t  fail = 0;

    uint8_t  st = 0, ready = 0;
    uint16_t range = 0xFFFF;

    for (uint16_t t = 0; t < 600; t++) {          // 최대 약 0.3초 대기
        if (!reg_read(RESULT_INTERRUPT_STATUS, &st)) break;
        if (st & 0x07) { ready = 1; break; }
        _delay_us(500);
    }

    if (ready) {
        uint8_t ok = reg_read16(RESULT_RANGE_STATUS + 10, &range);
        w(SYSTEM_INTERRUPT_CLEAR, 0x01);
        if (ok && range < 8190) {                 // 8190 이상은 "측정 불가" 값
            last_good = range;
            fail = 0;
            return last_good;
        }
    }

    // 한두 번 튀는 값은 직전 값 유지, 5번 연속 실패하면 오류(0xFFFF)
    if (fail < 255) fail++;
    if (fail >= 5) return 0xFFFF;
    return last_good;
}

// 비차단 읽기: 새 측정값이 준비됐을 때만 읽고 바로 돌아옴
uint8_t vl53l0x_poll(uint16_t *mm) {
    uint8_t st = 0;
    if (!reg_read(RESULT_INTERRUPT_STATUS, &st)) return 0;
    if (!(st & 0x07)) return 0;                    // 아직 측정 중

    uint16_t range = 0;
    uint8_t ok = reg_read16(RESULT_RANGE_STATUS + 10, &range);
    w(SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (!ok) return 0;
    if (range >= 8190) return 2;                   // 측정 불가
    *mm = range;
    return 1;
}
