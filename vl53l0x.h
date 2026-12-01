#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdint.h>

// 센서 초기화 (전원 켠 직후 1번). 성공 1, 실패 0
uint8_t vl53l0x_init(void);

// 거리(mm) 읽기. 연속 측정 실패 시 0xFFFF 반환
uint16_t read_distance_mm(void);

// 비차단 읽기 (메인 루프용)
//   0 = 아직 새 값 없음 / 통신 실패
//   1 = 유효한 새 값 (*mm에 저장)
//   2 = 측정 불가 값 (범위 밖)
uint8_t vl53l0x_poll(uint16_t *mm);

#endif