#include "gd32f4xx.h"
#include "systick.h"
#include <stdio.h>
#include "main.h"
#include "string.h"

/* ========== 魔数定义 ========== */
#define MAGIC_ADDR          0x0800BFFCU        // Sector 2 最后一个字
#define IAP_MAGIC           0x5A5A5A5AU        // 有效App标志

int main(void)
{
    SystemInit();
    systick_config();
    
    rcu_periph_clock_enable(RCU_GPIOH);
    gpio_mode_set(GPIOH, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE,GPIO_PIN_5);
    gpio_output_options_set(GPIOH, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ,GPIO_PIN_5);
    
    gpio_bit_set(GPIOH,GPIO_PIN_5);
    Uart2Init();
    delay_1ms(100);
    printf("\r\n========== Bootloader ==========\r\n");
    /* ★ 检测魔数 */
    uint32_t magic = *(volatile uint32_t*)MAGIC_ADDR;
    printf("Magic @ 0x%08X: 0x%08X\r\n", MAGIC_ADDR, magic);
    if(magic == IAP_MAGIC) {
        printf("Magic OK! Jump to App...\r\n");
        delay_1ms(100);
        jump_to_app();
    }
    
    iap_state_machline();

    while(1)
    {
        for(volatile int i = 0; i < 5000000; i++);
        gpio_bit_toggle(GPIOH,GPIO_PIN_5);
        printf("len toggele\r\n");
    }
    
}

