#include "stm32f4xx.h"

volatile uint16_t servo_pb6_angle = 90;
volatile uint16_t servo_pb7_angle = 90;

static uint16_t angle_to_pulse(uint16_t angle)
{
    if (angle > 180u)
    {
        angle = 180u;
    }

    return (uint16_t)(500u + ((uint32_t)angle * 2000u) / 180u);
}

int main(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

    GPIOB->MODER &= ~((3u << (6u * 2u)) | (3u << (7u * 2u)));
    GPIOB->MODER |= (2u << (6u * 2u)) | (2u << (7u * 2u));
    GPIOB->AFR[0] &= ~((15u << (6u * 4u)) | (15u << (7u * 4u)));
    GPIOB->AFR[0] |= (2u << (6u * 4u)) | (2u << (7u * 4u));

    TIM4->PSC = 83u;
    TIM4->ARR = 19999u;
    TIM4->CCMR1 = (6u << 4u) | TIM_CCMR1_OC1PE |
                  (6u << 12u) | TIM_CCMR1_OC2PE;
    TIM4->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM4->CCR1 = angle_to_pulse(servo_pb6_angle);
    TIM4->CCR2 = angle_to_pulse(servo_pb7_angle);
    TIM4->CR1 = TIM_CR1_ARPE;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 |= TIM_CR1_CEN;

    while (1)
    {
        TIM4->CCR1 = angle_to_pulse(servo_pb6_angle);
        TIM4->CCR2 = angle_to_pulse(servo_pb7_angle);
    }
}
