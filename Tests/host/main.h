#ifndef HOST_MAIN_H
#define HOST_MAIN_H
#include <stdint.h>
typedef struct { int unused; } TIM_HandleTypeDef;
typedef struct { int unused; } UART_HandleTypeDef;
#define HAL_OK 0
#define LED_GPIO_Port 0
#define LED_Pin 0
#define GPIO_PIN_SET 1
uint32_t HAL_GetTick(void);
int HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *);
void HAL_GPIO_WritePin(int, int, int);
void HAL_GPIO_TogglePin(int, int);
#endif
