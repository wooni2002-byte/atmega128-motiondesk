/*
 * 모션데스크 메인 (ATmega128, 16MHz)
 *
 *  프로젝트에 넣을 파일: 이 파일(main.c로 사용), vl53l0x.c, vl53l0x.h  (3개)
 *
 *  [하드웨어]
 *   TWI   (PD0=SCL, PD1=SDA) : VL53L0X  - 책상 아래, 바닥을 향해 설치 (VIN=5V, VDD 비연결)
 *   UART0 (PE0/PE1)          : USB-TTL -> PC (테라텀 / 파이썬)  115200bps
 *   UART1 (PD2/PD3)          : 블루투스  9600bps
 *   PB0=UP, PB1=DOWN 스위치 / PC0=PUL, PC1=DIR (TB6600) / PF0 = ACS712
 *
 *  [PC 명령 - UART0, 한 글자]  'U' = 올려라, 'D' = 내려라, 'S' = 정지
 *     0.5초 동안 새 명령이 없으면 자동 정지 (PC가 꺼지거나 선이 빠져도 멈춤)
 *     -> PC는 100ms마다 계속 보내야 함. 테라텀에서 U를 연타해 시험 가능
 *
 *  [안전장치]  바닥 거리 센서
 *     - 기준 거리보다 OBSTACLE_MM 이상 가까워지면 (다리/물체) 즉시 정지
 *     - 반사된 빛을 못 받으면 즉시 정지
 *     - 센서 응답이 끊기면 모터 정지
 *     - 정지 후에는 내려가기만 막고(SAFETY_ALLOW_UP=1이면) 올라가기는 허용
 *
 *  [리미트 스위치]  상단 PB2 (NC + 내부 풀업: 평소 0, 눌리거나 선이 빠지면 1)
 *     - 올라가다 닿으면 즉시 정지 -> 자동으로 BACK_STEPS만큼 후퇴 -> 올리기를 놓을 때까지 상승 잠금
 *     - 스위치 / 블루투스 / PC 어느 쪽 명령이든 똑같이 적용됨
 *     - 하단 리미트(선택): BOTTOM_LIMIT_ENABLE 1 + PB3
 *
 *  [우선순위]  물리 스위치 > 블루투스 > PC 명령
 *
 *  테라텀 출력 예:
 *   State: UP    Floor: 612 mm  Safe: OK  Steps: 1320  Current: 412 mA  Max: 830 mA
 */
#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdlib.h>
#include "vl53l0x.h"

// ===== 물리 스위치 (외부 풀다운) =====
#define UP_SW   PB0
#define DOWN_SW PB1

// ===== TB6600 =====
#define PUL PC0
#define DIR PC1

// UP 방향일 때 DIR 핀 레벨 (1 = HIGH, 0 = LOW)
// 리미트 스위치 코드에서 "실제 정상 작동 확인한 방향"(UP = LOW)을 따름
// ★ 위 스위치를 눌렀을 때 책상이 내려가면 이 값만 반대로(0 <-> 1) 바꾸세요
#define DIR_UP_LEVEL 0

// 블루투스 'U'/'D'를 서로 바꿔서 해석 (0 = 그대로, 1 = 반대)
// 이전 빌드에서 앱의 U는 DIR=LOW로 움직였고, 지금 설정(0)도 DIR=LOW라서 앱 동작은 그대로임
// ★ 앱의 위 버튼이 책상을 내리면 이 값만 반대로 바꾸세요 (스위치 방향에는 영향 없음)
#define BT_REVERSE 0

// ===== ACS712 20A =====
#define ACS_ADC_CH   0
#define ACS_MV_PER_A 100L

// ===== 과전류 보호 =====
// 0 = 감지 끔 / 값을 넣으면 그 전류(mA)를 넘을 때 정지
#define OC_LIMIT_MA 0

// ===== 바닥 감지 안전장치 (VL53L0X) =====
// ★ 1 = 사용 (권장). 0 = 센서 없이 시험할 때만 (안전장치가 완전히 꺼짐, 위험!)
#define SAFETY_ENABLE   1
#define OBSTACLE_MM     60     // 기준 거리보다 이만큼 가까워지면 정지 (작을수록 민감)
#define OBSTACLE_COUNT  2      // 연속 N번 가까우면 정지 (약 70ms)
#define NOECHO_COUNT    3      // 연속 N번 반사를 못 받으면 정지 (약 100ms)
#define SAFE_MIN_MM     50     // 이보다 가까운 것이 보이면 무조건 정지
#define FLOOR_MAX_MM    1200   // 이보다 멀면 "반사 없음"으로 취급 (센서 한계)
#define CLEAR_MM        30     // 기준 거리에서 이 안쪽으로 돌아오면 정상 후보
#define CLEAR_COUNT     10     // 연속 N번 정상이면 정지 해제 (약 0.4초)
#define FLOOR_FILTER    16     // 기준 거리가 책상 움직임을 따라가는 속도 (클수록 느림)
#define SAFETY_ALLOW_UP 1      // 정지 상태에서도 위로 올리는 것은 허용 (물체에서 멀어지는 방향)
#define SENSOR_POLL_MS  5      // 센서 확인 간격
#define SENSOR_STALE_MS 300    // 이 시간 동안 센서 응답이 없으면 센서 오류 -> 모터 정지

// ===== PC 명령 =====
#define PC_TIMEOUT_MS 500      // 이 시간 동안 새 명령이 없으면 자동 정지
#define PC_HOLDOFF_MS 1500     // 스위치/블루투스를 조작한 뒤 이 시간 동안 PC 명령 무시

// ===== 블루투스 안전 타임아웃 =====
// 0 = 끔 (앱이 U를 한 번 보내고 S로 멈추는 방식)
// 1000 = 앱이 버튼을 누르는 동안 명령을 반복 전송하는 방식일 때, 끊기면 1초 뒤 정지
#define BT_TIMEOUT_MS 0

// ===== 임시 소프트 리미트 (리미트스위치를 달기 전까지의 보호용) =====
// 전원을 켠 위치를 Steps 0으로 보고, 이 범위를 벗어나는 이동을 막음.
// 사용법: 책상을 중간쯤에 두고 전원 ON -> 스위치로 끝까지 가기 전 안전한 지점의
//         Steps 값을 테라텀에서 읽어 아래에 입력 -> ENABLE을 1로
#define SOFT_LIMIT_ENABLE      0
#define SOFT_LIMIT_UP_STEPS    100000L
#define SOFT_LIMIT_DOWN_STEPS  (-100000L)

// ===== 리미트 스위치 =====
// 상단: PB2, NC 스위치 + 내부 풀업 (평소 0, 눌리거나 선이 빠지면 1 -> 고장나도 안전한 쪽)
#define TOP_LIMIT PB2
// 하단(선택): 같은 방식으로 PB3에 달았으면 1. 닿으면 내려가기만 막음(후퇴 없음)
#define BOTTOM_LIMIT_ENABLE 0
#define BOTTOM_LIMIT        PB3
// 상단 리미트에 닿으면 자동으로 내려가는 스텝 수 (펄스 수)
//   20mm = 20 / 리드(mm) x 회전당 펄스수(200 x 마이크로스텝)
//   예) 리드 2mm, 2분할(400펄스): 20/2 x 400 = 4000
//   예) 리드 8mm, 2분할(400펄스): 20/8 x 400 = 1000   <- 리드가 8mm면 4000은 80mm임!
#define BACK_STEPS 4000L

// ===== UART0 (J204, PC) =====
#define BAUD       115200UL
#define UBRR_VALUE (((F_CPU + 4UL * BAUD) / (8UL * BAUD)) - 1)   // U2X=1 기준

// ===== UART1 (블루투스) =====
#define BT_BAUD     9600UL
#define UBRR1_VALUE ((F_CPU / (16UL * BT_BAUD)) - 1)

// ===== 펄스 속도 =====
// STEP 신호가 HIGH <-> LOW로 바뀌는 간격(us). 75 -> 150us 주기 = 약 6.7kHz
#define PULSE_HALF_US 75

// ===== 측정/출력 간격 =====
#define MEASURE_MS 20          // 전류 측정
#define PRINT_MS   100         // PC 출력
#define BT_SEND_MS 250         // 앱으로 전송
#define BT_SEND_SENSOR 1       // 1 = 앱에 바닥 거리/안전 상태도 전송, 0 = 기존 3개 항목만
#define MS_TO_TICKS(ms) ((uint32_t)(ms) * 1000UL / PULSE_HALF_US)

// ===== 앱 전송용 상태 =====
#define MOTOR_STOP 0
#define MOTOR_UP   1
#define MOTOR_DOWN 2

// ===== 안전 상태 코드 =====
#define SAFE_OK       0
#define SAFE_OBSTACLE 1
#define SAFE_NOECHO   2
#define SAFE_SENSOR   3

// =====================================================================
//  리미트 스위치
// =====================================================================
static void limit_init(void)
{
   DDRB  &= ~(1 << TOP_LIMIT);
   PORTB |=  (1 << TOP_LIMIT);            // 내부 풀업 (NC 스위치: 평소 0)
#if BOTTOM_LIMIT_ENABLE
   DDRB  &= ~(1 << BOTTOM_LIMIT);
   PORTB |=  (1 << BOTTOM_LIMIT);
#endif
}

// 노이즈로 잘못 걸리지 않게 100us 간격으로 두 번 확인
static inline uint8_t limit_up_hit(void)
{
   if (!(PINB & (1 << TOP_LIMIT))) return 0;
   _delay_us(100);
   return (PINB & (1 << TOP_LIMIT)) != 0;
}

static inline uint8_t limit_down_hit(void)
{
#if BOTTOM_LIMIT_ENABLE
   if (!(PINB & (1 << BOTTOM_LIMIT))) return 0;
   _delay_us(100);
   return (PINB & (1 << BOTTOM_LIMIT)) != 0;
#else
   return 0;
#endif
}

static const char *limit_text(void)
{
   if (PINB & (1 << TOP_LIMIT)) return "TOP";
#if BOTTOM_LIMIT_ENABLE
   if (PINB & (1 << BOTTOM_LIMIT)) return "BOTTOM";
#endif
   return "-";
}

// ===== 전역 변수 =====
volatile uint8_t  motor_running = 0;
volatile uint8_t  step_state    = 0;
volatile uint32_t tick_count    = 0;          // 75us마다 +1 (32비트라 약 3.8일 후에야 넘침)
volatile int32_t  step_count    = 0;
volatile int8_t   step_inc      = 1;          // UP이면 +1, DOWN이면 -1

volatile char     bt_cmd     = 'S';
volatile uint32_t bt_rx_tick = 0;
volatile char     pc_cmd     = 'S';
volatile uint32_t pc_rx_tick = 0;
volatile uint16_t pc_rx_count = 0;             // PC에서 받은 명령 개수 (진단용)

int8_t   move_dir     = 0;                    // 1=UP, -1=DOWN, 0=STOP
int8_t   blocked_dir  = 0;                    // 과전류로 막힌 방향
uint8_t  cmd_src      = 0;                    // 1=스위치 2=블루투스 3=PC
uint16_t adc_zero     = 512;
uint16_t max_current_ma = 0;

// 바닥 거리 센서 상태
int16_t  floor_mm     = 0;
uint8_t  floor_valid  = 0;
int32_t  ref_x16      = 0;                    // 기준 거리 (x16)
uint8_t  ref_valid    = 0;
uint8_t  sensor_ok    = 0;
uint8_t  safety_active = 0;
uint8_t  safety_reason = SAFE_OK;
uint8_t  safety_event  = 0;                   // 새로 정지가 걸린 순간 1

// 블루투스 송신 버퍼
volatile char    tx_buf[48];
volatile uint8_t tx_index = 0;
volatile uint8_t tx_busy  = 0;

// ===== Timer1 인터럽트: PULSE_HALF_US마다 STEP 신호 반전 =====
ISR(TIMER1_COMPA_vect)
{
   if (motor_running)
   {
      step_state ^= 1;

      if (step_state)
      {
         PORTC |= (1 << PUL);
         step_count += step_inc;              // 펄스 올라갈 때 1스텝
      }
      else
      {
         PORTC &= ~(1 << PUL);
      }
   }
   else
   {
      step_state = 0;
      PORTC &= ~(1 << PUL);
   }

   tick_count++;
}

void timer1_init(void)
{
   TCCR1A = 0;
   TCCR1B = 0;
   TCNT1  = 0;

   OCR1A = (PULSE_HALF_US * 2) - 1;           // 2MHz 기준 75us = 150카운트 -> 149

   TCCR1B = (1 << WGM12) | (1 << CS11);       // CTC, 분주비 8
   TIMSK |= (1 << OCIE1A);
}

static uint32_t get_ticks(void)
{
   uint32_t t = 0;
   ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t = tick_count; }
   return t;
}

// ===== UART0 (PC / 테라텀) =====
void uart_init(void)
{
   UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
   UBRR0L = (uint8_t)UBRR_VALUE;

   UCSR0A = (1 << U2X0);
   UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);   // 수신 인터럽트
   UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

// PC 명령 수신: 'U' 'D' 'S' (소문자도 허용)
ISR(USART0_RX_vect)
{
   char c = UDR0;

   if (c >= 'a' && c <= 'z') c -= 32;

   if (c == 'U' || c == 'D' || c == 'S')
   {
      pc_cmd = c;
      pc_rx_tick = tick_count;
      pc_rx_count++;
   }
}

void uart_tx(char data)
{
   while (!(UCSR0A & (1 << UDRE0)));
   UDR0 = data;
}

void uart_print(const char *str)
{
   while (*str) uart_tx(*str++);
}

void uart_print_number(int32_t number)
{
   char buffer[16];
   ltoa(number, buffer, 10);
   uart_print(buffer);
}

// ===== UART1 (블루투스) =====
void uart1_init(void)
{
   UBRR1H = (uint8_t)(UBRR1_VALUE >> 8);
   UBRR1L = (uint8_t)UBRR1_VALUE;

   UCSR1A = 0;
   UCSR1B = (1 << RXEN1) | (1 << TXEN1) | (1 << RXCIE1);
   UCSR1C = (1 << UCSZ11) | (1 << UCSZ10);
}

ISR(USART1_RX_vect)
{
   char c = UDR1;

   if (c == 'U' || c == 'D' || c == 'S')
   {
      bt_cmd = c;
      bt_rx_tick = tick_count;
   }
}

ISR(USART1_UDRE_vect)
{
   char c = tx_buf[tx_index];

   if (c != '\0')
   {
      UDR1 = c;
      tx_index++;
   }
   else
   {
      UCSR1B &= ~(1 << UDRIE1);
      tx_busy = 0;
   }
}

uint8_t append_number(uint8_t i, uint16_t value)
{
   char digits[5];
   uint8_t n = 0;

   do
   {
      digits[n++] = '0' + (value % 10);
      value /= 10;
   }
   while (value > 0);

   while (n > 0)
      tx_buf[i++] = digits[--n];

   return i;
}

// 앱으로 전송
//   BT_SEND_SENSOR 1 : "STATE,현재전류,최대전류,바닥거리,안전상태\n"
//                      예) "UP,412,830,612,OK\n"  /  "STOP,0,830,540,OBSTACLE\n"
//                      바닥거리 = mm (0 이면 측정 불가), 안전상태 = OK / OBSTACLE / NOECHO / SENSOR
//   BT_SEND_SENSOR 0 : "STATE,현재전류,최대전류\n" (기존 앱 형식 그대로)
void send_data(uint8_t state, uint16_t current_ma, uint16_t max_ma,
               uint16_t floor_mm_out, const char *safe)
{
   if (tx_busy) return;

   const char *name;
   if (state == MOTOR_UP)        name = "UP";
   else if (state == MOTOR_DOWN) name = "DOWN";
   else                          name = "STOP";

   uint8_t i = 0;
   while (*name) tx_buf[i++] = *name++;

   tx_buf[i++] = ',';
   i = append_number(i, current_ma);
   tx_buf[i++] = ',';
   i = append_number(i, max_ma);
#if BT_SEND_SENSOR
   tx_buf[i++] = ',';
   i = append_number(i, floor_mm_out);
   tx_buf[i++] = ',';
   while (*safe) tx_buf[i++] = *safe++;
#else
   (void)floor_mm_out;
   (void)safe;
#endif
   tx_buf[i++] = '\n';
   tx_buf[i]   = '\0';

   tx_index = 0;
   tx_busy  = 1;
   UCSR1B |= (1 << UDRIE1);
}

// ===== ADC / 전류 =====
void adc_init(void)
{
   ADMUX  = (1 << REFS0);
   ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}

uint16_t adc_read(void)
{
   ADMUX = (ADMUX & 0xE0) | ACS_ADC_CH;
   ADCSRA |= (1 << ADSC);
   while (ADCSRA & (1 << ADSC));
   return ADC;
}

void current_calibrate(void)
{
   uint32_t sum = 0;

   for (uint8_t i = 0; i < 64; i++)
   {
      sum += adc_read();
      _delay_ms(2);
   }

   adc_zero = (uint16_t)(sum / 64);
}

int32_t current_read_ma(void)
{
   int32_t sum = 0;

   for (uint8_t i = 0; i < 32; i++)
      sum += (int32_t)adc_read() - (int32_t)adc_zero;

   return (sum * (5000000L / ACS_MV_PER_A)) / (32L * 1023L);
}

// =====================================================================
//  바닥 감지 안전장치
// =====================================================================
static void safety_trip(uint8_t reason)
{
#if SAFETY_ENABLE
   if (!safety_active)
   {
      safety_active = 1;
      safety_event  = 1;               // motor_control이 즉시 정지시킴
   }
   safety_reason = reason;
   if (reason == SAFE_NOECHO) ref_valid = 0;   // 반사가 돌아오면 기준을 다시 잡음
#else
   (void)reason;
#endif
}

static void safety_release(void)
{
   safety_active = 0;
   safety_reason = SAFE_OK;
}

// 센서를 읽고 안전 판단 (비차단: 새 값이 있을 때만 읽음)
void sensor_update(void)
{
   static uint32_t last_poll  = 0;
   static uint32_t last_alive = 0;
   static uint8_t  had_alive  = 0;
   static uint8_t  bad_cnt = 0, near_cnt = 0, clear_cnt = 0, learn_cnt = 0;

   uint32_t now = get_ticks();

   if ((now - last_poll) >= MS_TO_TICKS(SENSOR_POLL_MS))
   {
      last_poll = now;

      uint16_t d = 0;
      uint8_t  r = vl53l0x_poll(&d);        // 0=새 값 없음, 1=유효, 2=반사 없음

      if (r == 1 && d > FLOOR_MAX_MM) r = 2;
      if (r == 1 || r == 2) { last_alive = now; had_alive = 1; }

      if (r == 1)
      {
         floor_mm    = (int16_t)d;
         floor_valid = 1;
         bad_cnt     = 0;

         if (!ref_valid)
         {
            ref_x16   = (int32_t)d * 16;
            ref_valid = 1;
            learn_cnt = 5;                   // 처음 몇 번은 기준만 학습
         }

         int16_t ref  = (int16_t)(ref_x16 / 16);
         uint8_t near = 0;

         if (learn_cnt > 0)
         {
            learn_cnt--;
            ref_x16 = (int32_t)d * 16;
            ref     = (int16_t)d;
         }
         else
         {
            near = (d < SAFE_MIN_MM) || ((int16_t)d < ref - OBSTACLE_MM);
         }

         uint8_t clear = (d >= SAFE_MIN_MM) && ((int16_t)d >= ref - CLEAR_MM);

         if (near)
         {
            clear_cnt = 0;
            if (near_cnt < OBSTACLE_COUNT) near_cnt++;
            if (near_cnt >= OBSTACLE_COUNT) safety_trip(SAFE_OBSTACLE);
         }
         else
         {
            near_cnt = 0;
            // 정상일 때만 기준이 책상의 움직임을 천천히 따라감
            if (!safety_active)
               ref_x16 += ((int32_t)d * 16 - ref_x16) / FLOOR_FILTER;
         }

         if (safety_active)
         {
            if (clear && !near)
            {
               if (++clear_cnt >= CLEAR_COUNT) { safety_release(); clear_cnt = 0; }
            }
            else clear_cnt = 0;
         }
      }
      else if (r == 2)
      {
         floor_valid = 0;
         near_cnt    = 0;
         clear_cnt   = 0;
         if (bad_cnt < NOECHO_COUNT) bad_cnt++;
         if (bad_cnt >= NOECHO_COUNT) safety_trip(SAFE_NOECHO);
      }
   }

   sensor_ok = had_alive && ((now - last_alive) < MS_TO_TICKS(SENSOR_STALE_MS));
   if (!sensor_ok) floor_valid = 0;
}

static uint8_t safe_code(void)
{
#if SAFETY_ENABLE
   if (!sensor_ok)    return SAFE_SENSOR;
   if (safety_active) return safety_reason;
#endif
   return SAFE_OK;
}

static const char *safe_text(uint8_t code)
{
   if (code == SAFE_OBSTACLE) return "OBSTACLE";
   if (code == SAFE_NOECHO)   return "NOECHO";
   if (code == SAFE_SENSOR)   return "SENSOR";
   return "OK";
}

// ===== 모터 방향 핀 =====
static inline void dir_pin(uint8_t high)
{
   if (high) PORTC |=  (1 << DIR);
   else      PORTC &= ~(1 << DIR);
}

// ===== 스위치 / 블루투스 / PC 명령 -> 모터 제어 =====
void motor_control(void)
{
   static uint32_t last_manual = 0;
   static uint8_t  had_manual  = 0;
   static uint8_t  need_release = 0;
   static uint8_t  backoff_active = 0;     // 상단 리미트 후 자동 후퇴 중
   static int32_t  backoff_start  = 0;
   static uint8_t  up_lock        = 0;     // 후퇴 직후 상승 잠금

   uint8_t up_pressed   = (PINB & (1 << UP_SW))   != 0;
   uint8_t down_pressed = (PINB & (1 << DOWN_SW)) != 0;

   // 명령이 끊기면 자동 정지 (연결 끊김 대비)
#if BT_TIMEOUT_MS > 0
   ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
   {
      if (bt_cmd != 'S' && (tick_count - bt_rx_tick) >= MS_TO_TICKS(BT_TIMEOUT_MS))
         bt_cmd = 'S';
   }
#endif
   ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
   {
      if (pc_cmd != 'S' && (tick_count - pc_rx_tick) >= MS_TO_TICKS(PC_TIMEOUT_MS))
         pc_cmd = 'S';
   }

   int8_t  want = 0;
   uint8_t src  = 0;                          // 1=스위치 2=블루투스 3=PC

   // 1순위: 물리 스위치 (둘 다 누르면 정지)
   if (up_pressed && down_pressed)  want = 0;
   else if (up_pressed)             { want = 1;  src = 1; }
   else if (down_pressed)           { want = -1; src = 1; }
   else
   {
      // 2순위: 블루투스
      char c = bt_cmd;
      if (c == 'U')      { want = BT_REVERSE ? -1 : 1;  src = 2; }
      else if (c == 'D') { want = BT_REVERSE ? 1 : -1;  src = 2; }
   }

   // 스위치를 누르면 블루투스 명령은 취소 (뗀 뒤 저절로 다시 움직이는 것을 방지)
   if (up_pressed || down_pressed) bt_cmd = 'S';

   // 수동 조작 직후에는 잠시 PC 명령을 무시
   uint32_t now = get_ticks();
   if (up_pressed || down_pressed || src == 2) { last_manual = now; had_manual = 1; }
   else if (had_manual && (now - last_manual) >= MS_TO_TICKS(PC_HOLDOFF_MS)) had_manual = 0;

   // 3순위: PC 명령
   if (want == 0 && !had_manual)
   {
      char c = pc_cmd;
      if (c == 'U')      { want = 1;  src = 3; }
      else if (c == 'D') { want = -1; src = 3; }
   }

   int8_t raw_want = want;                    // 사용자 명령 (스위치/블루투스/PC)

   // ----- 상단 리미트: 닿으면 멈추고 자동 후퇴 -----
   if (raw_want <= 0) up_lock = 0;            // 올리기 명령을 놓으면 잠금 해제

   int32_t s_now = 0;
   ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { s_now = step_count; }

   if (backoff_active)
   {
      // 후퇴 중에는 스위치/블루투스/PC 명령을 무시하고 BACK_STEPS만큼 내려감
      if ((backoff_start - s_now) >= BACK_STEPS)
      {
         backoff_active = 0;
         want = 0;
         uart_print("BACK COMPLETE\r\n");
      }
      else
      {
         want = -1;
         src  = 4;
      }
   }
   else
   {
      if (want > 0 && up_lock) want = 0;      // 후퇴 직후: 올리기를 놓을 때까지 상승 금지

      if (want > 0 && limit_up_hit())
      {
         backoff_active = 1;
         backoff_start  = s_now;
         up_lock        = 1;
         want = -1;
         src  = 4;
         uart_print("TOP LIMIT -> BACK\r\n");
      }
   }

   // ----- 하단 리미트 (선택) -----
   if (want < 0 && limit_down_hit()) want = 0;

#if SOFT_LIMIT_ENABLE
   {
      int32_t s = 0;
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { s = step_count; }
      if (want > 0 && s >= SOFT_LIMIT_UP_STEPS)   want = 0;
      if (want < 0 && s <= SOFT_LIMIT_DOWN_STEPS) want = 0;
   }
#endif

   // ----- 바닥 감지 안전장치 -----
#if SAFETY_ENABLE
   if (safety_event) { safety_event = 0; need_release = 1; }

   // 정지가 걸리면 조작을 한 번 놓을 때까지(PC는 'S'를 보낼 때까지) 움직이지 않음
   if (need_release)
   {
      if (raw_want == 0) need_release = 0;
      else               want = 0;
   }

   if (!sensor_ok)
   {
      want = 0;                               // 센서 오류: 모든 방향 정지
   }
   else if (safety_active)
   {
      if (want < 0) want = 0;                 // 내려가기 차단
      else if (want > 0 && !SAFETY_ALLOW_UP) want = 0;
   }
#endif

   // 과전류로 막힌 방향은 명령이 바뀔 때까지 무시
   if (blocked_dir != 0 && want != blocked_dir) blocked_dir = 0;
   if (want == blocked_dir) want = 0;

   // 후퇴가 막히면(안전정지 / 센서 오류 / 하단 리미트 / 과전류) 후퇴 취소
   if (backoff_active && want >= 0)
   {
      backoff_active = 0;
      uart_print("BACK ABORT\r\n");
   }

   if (want != 0) cmd_src = src;

   if (want != move_dir)
   {
      motor_running = 0;                      // STEP 중지
      _delay_us(200);                         // 타이머가 PUL을 LOW로 정리할 시간

      if (want > 0)      { dir_pin(DIR_UP_LEVEL);  step_inc = 1;  }
      else if (want < 0) { dir_pin(!DIR_UP_LEVEL); step_inc = -1; }

      _delay_us(50);                          // DIR 안정 시간

      motor_running = (want != 0);
      move_dir = want;
   }
}

// ===== 메인 =====
int main(void)
{
   // PB0, PB1 입력 (외부 풀다운)
   DDRB  &= ~((1 << UP_SW) | (1 << DOWN_SW));
   PORTB &= ~((1 << UP_SW) | (1 << DOWN_SW));

   // PC0, PC1 출력
   DDRC  |= (1 << PUL) | (1 << DIR);
   PORTC &= ~(1 << PUL);

   // PF0 ADC 입력
   DDRF  &= ~(1 << PF0);
   PORTF &= ~(1 << PF0);

   limit_init();
   adc_init();
   uart_init();
   uart1_init();

   _delay_ms(300);
   current_calibrate();                       // 모터 정지 상태에서

   uint8_t sensor_init_ok = vl53l0x_init();

   timer1_init();
   sei();

   uart_print("\r\n");
   uart_print("HELLO ATMEGA128\r\n");
   uart_print("Floor sensor + ACS712 + Bluetooth + PC\r\n");
   uart_print("Zero ADC = ");
   uart_print_number(adc_zero);
   uart_print(sensor_init_ok ? "\r\nSensor OK\r\n" : "\r\nSENSOR INIT FAIL (check wiring)\r\n");
#if !SAFETY_ENABLE
   uart_print("WARNING: SAFETY DISABLED\r\n");
#endif
   uart_print("System Ready\r\n");

   int32_t  cur        = 0;
   uint8_t  oc_cnt     = 0;
   int8_t   last_dir   = 0;
   uint8_t  last_sc    = SAFE_SENSOR;         // 부팅 직후 센서 대기 메시지는 생략
   uint32_t last_meas  = get_ticks();
   uint32_t last_print = last_meas;
   uint32_t last_bt    = last_meas;

   while (1)
   {
      sensor_update();
      motor_control();

      // 방향/상태가 바뀌면 바로 출력
      if (move_dir != last_dir)
      {
         last_dir = move_dir;
         if (move_dir > 0)      uart_print("[UP]");
         else if (move_dir < 0) uart_print("[DOWN]");
         else                   uart_print("[STOP]");
         if (move_dir != 0)
            uart_print(cmd_src == 4 ? " (AUTO)" : (cmd_src == 3 ? " (PC)" : (cmd_src == 2 ? " (BT)" : " (SW)")));
         uart_print("\r\n");
      }

      // 안전 상태가 바뀌면 바로 출력
      uint8_t sc = safe_code();
      if (sc != last_sc)
      {
         last_sc = sc;
         if (sc == SAFE_OK) uart_print("SAFETY: CLEAR\r\n");
         else
         {
            uart_print("SAFETY STOP: ");
            uart_print(safe_text(sc));
            uart_print(" (Floor ");
            if (floor_valid) uart_print_number(floor_mm); else uart_print("NONE");
            uart_print(" mm, Ref ");
            uart_print_number(ref_x16 / 16);
            uart_print(" mm)\r\n");
         }
      }

      uint32_t now = get_ticks();

      // MEASURE_MS마다 전류 측정 + 최대 전류 갱신 + 과전류 검사
      if ((now - last_meas) >= MS_TO_TICKS(MEASURE_MS))
      {
         last_meas = now;
         cur = current_read_ma();

         uint32_t a = (cur < 0) ? (uint32_t)(-cur) : (uint32_t)cur;
         if (a > 65535UL) a = 65535UL;
         if ((uint16_t)a > max_current_ma) max_current_ma = (uint16_t)a;

         if (OC_LIMIT_MA > 0 && motor_running)
         {
            if (a > OC_LIMIT_MA)
            {
               if (++oc_cnt >= 5)             // 약 100ms 연속 초과
               {
                  motor_running = 0;
                  blocked_dir   = move_dir;
                  move_dir      = 0;
                  bt_cmd        = 'S';
                  pc_cmd        = 'S';
                  oc_cnt        = 0;
                  uart_print("OVERCURRENT - STOP\r\n");
               }
            }
            else oc_cnt = 0;
         }
         else oc_cnt = 0;
      }

      // BT_SEND_MS마다 앱으로 전송
      if ((now - last_bt) >= MS_TO_TICKS(BT_SEND_MS))
      {
         last_bt = now;

         uint32_t a = (cur < 0) ? (uint32_t)(-cur) : (uint32_t)cur;
         if (a > 65535UL) a = 65535UL;

         uint8_t state = (move_dir > 0) ? MOTOR_UP :
                         (move_dir < 0) ? MOTOR_DOWN : MOTOR_STOP;
         uint16_t fl = (floor_valid && floor_mm > 0) ? (uint16_t)floor_mm : 0;
         send_data(state, (uint16_t)a, max_current_ma, fl, safe_text(safe_code()));
      }

      // PRINT_MS마다 PC로 상태 출력
      if ((now - last_print) >= MS_TO_TICKS(PRINT_MS))
      {
         last_print = now;

         int32_t s = 0;
         ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { s = step_count; }

         uart_print("State: ");
         uart_print(move_dir > 0 ? "UP  " : (move_dir < 0 ? "DOWN" : "STOP"));
         uart_print("  Rx: ");
         uart_print_number(pc_rx_count);
         uart_print("  Floor: ");
         if (floor_valid) { uart_print_number(floor_mm); uart_print(" mm"); }
         else             uart_print("NONE");
         uart_print("  Safe: ");
         uart_print(safe_text(sc));
         uart_print("  Limit: ");
         uart_print(limit_text());
         uart_print("  Steps: ");
         uart_print_number(s);
         uart_print("  Current: ");
         uart_print_number(cur);
         uart_print(" mA  Max: ");
         uart_print_number(max_current_ma);
         uart_print(" mA\r\n");
      }
   }
}
