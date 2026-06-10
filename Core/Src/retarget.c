#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <sys/unistd.h>

extern UART_HandleTypeDef huart1;

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}