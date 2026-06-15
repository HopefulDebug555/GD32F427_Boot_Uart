#include "zy_uart.h"
#include "gd32f4xx.h"
#include "string.h"
#include "stdio.h"
#include "systick.h"

/* ========== 配置宏 ========== */
#define APP_BASE_ADDR       0x08010000U

#define BUF_LEN         8192U

/* 串口助手协议命令 */
#define CMD_START               "START"
#define CMD_SIZE_PREFIX         "SIZE:"
#define TIMEOUT_1S              20000000UL      // 约1秒
#define TIMEOUT_LINE            (TIMEOUT_1S * 3) // 等一行超时3秒
#define TIMEOUT_BYTE            (TIMEOUT_1S * 5) // 等一个字节超时5秒

/* ========== 魔数定义 ========== */
#define MAGIC_ADDR          0x0800BFFCU        // Sector 2 最后一个字
#define IAP_MAGIC           0x5A5A5A5AU        // 有效App标志

/* ========== 状态机枚举 ========== */
typedef enum {
    STATE_IDLE = 0,
    STATE_WAIT_SIZE,
    STATE_WAIT_BIN,
    STATE_RECEIVING,
    STATE_CHECK
}iap_state_t;

/* ========== 分包协议定义 ========== */
#define PKT_SYNC            0xAA
#define PKT_TYPE_DATA       0x01
#define PKT_TYPE_BATCH      0x02
#define PKT_TYPE_END        0x03
#define PKT_ACK             0xCC
#define PKT_NAK             0xEE
#define PKT_MAX_DATA        256
#define PKT_BATCH_COUNT     10      // 每10包一批

static volatile uint8_t  batch_crcs[PKT_BATCH_COUNT];                    // 存10包的CRC
static volatile uint8_t  batch_idx = 0;                                  // 包索引

static volatile uint8_t  rx_buf[BUF_LEN];
static volatile uint16_t rx_write = 0;      // 中断写入位置
static volatile uint16_t rx_read = 0;       // 主循环读取位置
static volatile uint8_t  rx_new_data = 0;   // 有新数据标志

static iap_state_t g_state = STATE_IDLE;
static uint32_t g_bin_size = 0;
static uint32_t g_bytes_received = 0;
static volatile uint32_t g_flash_addr = APP_BASE_ADDR;

void Uart2Init(void)
{
    /* 使能时钟 */
    rcu_periph_clock_enable(RCU_USART2);
    rcu_periph_clock_enable(RCU_GPIOB);
    
    /* 配置GPIO复用 */
    gpio_af_set(GPIOB, GPIO_AF_7, GPIO_PIN_11);
    gpio_af_set(GPIOB, GPIO_AF_7, GPIO_PIN_10);
    
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_11);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_11);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_10);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_10);
    
    /* USART配置 */
    usart_deinit(USART2);
    usart_baudrate_set(USART2, 115200);
    usart_word_length_set(USART2, USART_WL_8BIT);
    usart_stop_bit_set(USART2, USART_STB_1BIT);
    usart_parity_config(USART2, USART_PM_NONE);
    usart_receive_config(USART2, USART_RECEIVE_ENABLE);
    usart_transmit_config(USART2, USART_TRANSMIT_ENABLE);
    
    /* 使能接收中断（每次一个字节，简单可靠） */
    nvic_irq_enable(USART2_IRQn, 0, 0);
    usart_interrupt_enable(USART2, USART_INT_RBNE);  // 接收缓冲区非空中断
    
    usart_enable(USART2);
}

static void uart_send_byte(uint8_t data)
{
    usart_data_transmit(USART2, data);
    while(RESET == usart_flag_get(USART2, USART_FLAG_TBE));
}

int fputc(int ch, FILE *f)
{
    usart_data_transmit(USART2, (uint8_t)ch);
    while(RESET == usart_flag_get(USART2, USART_FLAG_TBE));
    return ch;
}


void uart_send(uint8_t *data, uint32_t len)
{
    for(uint32_t i = 0; i < len; i++) {
        uart_send_byte(data[i]);
    }
}
void uart_send_str(const char *str)
{
    uart_send((uint8_t*)str, strlen(str));
}


void USART2_IRQHandler(void)
{
    uint8_t ch = 0;
    if(RESET != usart_interrupt_flag_get(USART2, USART_INT_FLAG_RBNE)) 
    {
        usart_interrupt_flag_clear(USART2,USART_INT_FLAG_RBNE);
        ch = usart_data_receive(USART2);
        uint16_t next = (rx_write +1) % BUF_LEN;
        if(next != rx_read)
        {
            rx_buf[rx_write] = ch;
            rx_write = next;
            rx_new_data = 1;
        }
    }
}

/* ============================== FIFO操作 ============================== */
static uint8_t fifo_read(uint8_t *byte)
{
    if(rx_read == rx_write) {
        return 0;   // 空
    }
    *byte = rx_buf[rx_read];
    rx_read = (rx_read + 1) % BUF_LEN;
    return 1;
}
static void fifo_flush(void)
{
    rx_read = rx_write;
    rx_new_data = 0;
}

static uint8_t fifo_read_line(char *line, uint16_t max_len, uint32_t timeout_loop)
{
    uint16_t idx = 0;
    uint8_t byte;
    
    while(timeout_loop--) {
        if(fifo_read(&byte)) {
            if(byte == '\n') {
                line[idx] = '\0';
                return 1;   // 成功
            }
            if(byte == '\r') continue;   // 丢掉回车
            if(idx < max_len - 1) {
                line[idx++] = byte;
            }   // 超出 max_len 的字符静默丢弃
        }
    }
    return 0;   // 超时
}
/**
 * 读精确数量的字节
 * 超时返回 0，成功返回 1
 */
static uint8_t fifo_read_bytes(uint8_t *buf, uint32_t count, uint32_t timeout_loop)
{
    uint32_t got = 0;
    uint32_t current_timeout = timeout_loop; // 使用局部变量倒计时
    while(got < count) {
        if(fifo_read(&buf[got])) {
            got++;
            current_timeout = timeout_loop;  // ★ 成功读到一个字节，重置超时时间！
        } else if(--current_timeout == 0) {
            return 0;   // 超时
        }
    }
    return 1;
}

/** 
 * 等待一行（阻塞+超时），进入前先清空FIFO 
 * 防止之前残留数据干扰
 */
static uint8_t wait_line(char *line, uint16_t max_len)
{
    fifo_flush();
    return fifo_read_line(line, max_len, TIMEOUT_LINE);
}


/* ============================== FLASH操作 ============================== */
static void erase_app_sectors(void)
{
    uint32_t sectors[] = {
        CTL_SECTOR_NUMBER_4,  CTL_SECTOR_NUMBER_5,
        CTL_SECTOR_NUMBER_6,  CTL_SECTOR_NUMBER_7,
        CTL_SECTOR_NUMBER_8,  CTL_SECTOR_NUMBER_9,
        CTL_SECTOR_NUMBER_10
    };
    
    fmc_unlock();
    fmc_flag_clear(FMC_FLAG_END | FMC_FLAG_OPERR | FMC_FLAG_WPERR | FMC_FLAG_PGMERR | FMC_FLAG_PGSERR);
    
    for(uint32_t i = 0; i < sizeof(sectors)/sizeof(sectors[0]); i++) {
        printf("  Erase sector %d...", i + 4);
        if(FMC_READY != fmc_sector_erase(sectors[i])) {
            printf("FAIL!\r\n");
        } else {
            printf("OK\r\n");
        }
        fmc_ready_wait(FMC_TIMEOUT_COUNT);
        fmc_flag_clear(FMC_FLAG_END | FMC_FLAG_OPERR | FMC_FLAG_WPERR | FMC_FLAG_PGMERR | FMC_FLAG_PGSERR);
    }
    
    fmc_lock();
}

static uint8_t flash_write_word(uint32_t addr, uint32_t data)
{
    fmc_unlock();
    fmc_flag_clear(FMC_FLAG_END | FMC_FLAG_OPERR | FMC_FLAG_WPERR | FMC_FLAG_PGMERR | FMC_FLAG_PGSERR);
    
    if(FMC_READY != fmc_word_program(addr, data)) {
        fmc_lock();
        return 1;   // 失败
    }
    fmc_ready_wait(FMC_TIMEOUT_COUNT);
    
    fmc_lock();
    
    /* 读回校验 */
    if(*(volatile uint32_t*)addr != data) return 2;
    
    return 0;   // 成功
}

/**
 * 批量写入 Flash —— 全程只解锁/锁定一次
 * addr: 起始地址（需 4 字节对齐）
 * data: 数据缓冲区
 * len:  数据长度（字节，需是 4 的整数倍）
 * 返回: 0=成功  1=编程失败  2=校验失败
 */
static uint8_t flash_write_batch(uint32_t addr, uint8_t *data, uint32_t len)
{
    uint32_t word_data;

    fmc_unlock();
    fmc_flag_clear(FMC_FLAG_END | FMC_FLAG_OPERR | FMC_FLAG_WPERR |
                   FMC_FLAG_PGMERR | FMC_FLAG_PGSERR);

    for (uint32_t i = 0; i < len; i += 4)
    {
        /* 组装一个字（小端序） */
        word_data = (uint32_t)data[i]
                  | ((uint32_t)data[i + 1] << 8)
                  | ((uint32_t)data[i + 2] << 16)
                  | ((uint32_t)data[i + 3] << 24);

        if (FMC_READY != fmc_word_program(addr, word_data))
        {
            fmc_lock();
            return 1;   /* 编程失败 */
        }
        fmc_ready_wait(FMC_TIMEOUT_COUNT);

        /* 读回校验 */
        if (*(volatile uint32_t*)addr != word_data)
        {
            fmc_lock();
            return 2;   /* 校验失败 */
        }

        addr += 4;
    }

    fmc_lock();
    return 0;   /* 成功 */
}


/* ============================== APP跳转 ============================== */
typedef void (*func_ptr)(void);
void jump_to_app(void)
{
    uint32_t *app_vec = (uint32_t *)APP_BASE_ADDR;
    uint32_t sp  = app_vec[0];
    uint32_t pc  = app_vec[1];

    /* 校验 SP 和 PC 是否合法 */
    if(sp < 0x20000000 || sp > 0x20040000) return;
    if((pc & 0xFFFFFFFE) < 0x08008000 || (pc & 0xFFFFFFFE) > 0x08100000) return;

    usart_disable(USART2);  // 关串口
    fmc_lock(); 
    /* 1. 关全局中断（核弹级清场，防止任何中断在跳转瞬间捣乱） */
    __disable_irq();

    /* 2. 关 SysTick */
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;

    /* 3. 提前把向量表指向 APP，防止跳转中途跑飞 */
    SCB->VTOR = APP_BASE_ADDR;

    /* 5. 纯硬件级汇编跳转 */
    __asm volatile (
        "msr msp, %0    \n" // 设置主堆栈指针 MSP
        "dsb            \n" // 数据同步屏障
        "isb            \n" // 指令同步屏障
        "bx  %1         \n" // 跳转到 APP 的 Reset_Handler
        :
        : "r" (sp), "r" (pc)
        : "memory"
    );
}

/* ============================== IAP操作 ============================== */
/**
 * 计算一包数据的 XOR CRC
 * start: 从序号字节开始（跳过0xAA）
 * len:   序号(1) + 类型(1) + 长度(2) + payload(L)
 */
static uint8_t calc_xor_crc(uint8_t *start, uint32_t len)
{
    uint8_t crc = 0;
    for(uint32_t i = 0; i < len; i++) {
        crc ^= start[i];
    }
    return crc;
}
/**
 * ★ 接收一个完整的数据包
 * 返回 0=失败超时,  1=数据包OK,  2=批CRC包OK,  3=结束包OK
 * pkt_data: 输出payload数据 只缓存数据
 * pkt_len:  输出payload长度 
 * pkt_seq:  输出序号
 * crc:       输出CRC
 */
static uint8_t pkt_receive(uint8_t *pkt_data, uint16_t *pkt_len, uint8_t *pkt_seq,uint8_t *crc)
{   
    uint8_t byte = 0;
    uint8_t header[4] = {0};//存放4字节的头部
    uint8_t pkt_type = 0;
    uint8_t  pkt_crc;
    uint8_t  local_crc;
    
    
    while(1)
    {
        if(0 == fifo_read_bytes(&byte,1,TIMEOUT_BYTE))
        {
            //printf("[PKT] SYNC timeout\r\n");
            //没有收到数据
            return 0;
        }
        if(byte == PKT_SYNC) 
        {
            //printf("[PKT] skip 0x%02X\r\n", byte);  // 看看有没有垃圾字节
            break;//收到帧头
        }
    }
    //读取四个字节头部
    if(0 == fifo_read_bytes(header,4,TIMEOUT_BYTE)) 
    {
        //printf("[PKT] HDR timeout\r\n");
        return 0;
    }
    
    *pkt_seq = header[0];//返回包序号
    pkt_type = header[1];//包类型
    *pkt_len = (uint16_t)header[2] | ((uint16_t)header[3] << 8);
    //printf("[PKT] seq=%d type=%d len=%d\r\n", *pkt_seq, pkt_type, *pkt_len);
    if(*pkt_len > PKT_MAX_DATA)
    {
        //printf("[PKT] LEN ERR\r\n");
        return 0;
    }
    
    /* 3. 读 payload */
    if(*pkt_len > 0)
    {
        if(!fifo_read_bytes(pkt_data, *pkt_len, TIMEOUT_BYTE)) 
        {
            //printf("[PKT] PAYLOAD timeout (got partial)\r\n");
            return 0;
        }
    }
    
    /* 4. 读 CRC */
    if(!fifo_read_bytes(&pkt_crc, 1, TIMEOUT_BYTE)) 
    {
        //printf("[PKT] CRC timeout\r\n");
        return 0;
    }
    
    /* 5. 计算本地 CRC = header[4] ^ payload */
    local_crc = calc_xor_crc(header, 4) ^ calc_xor_crc(pkt_data, *pkt_len);
    //判断CRC
    if(local_crc != pkt_crc) 
    {
        printf("[MCU_ERR] CRC Fail! C:0x%02X G:0x%02X\r\n", local_crc, pkt_crc);
        return 0;
    }
    *crc = local_crc;
    //printf("[PKT] CRC OK\r\n");
    /* 6. 返回类型 */
    if(pkt_type == PKT_TYPE_DATA)  return 1;
    if(pkt_type == PKT_TYPE_BATCH) return 2;
    if(pkt_type == PKT_TYPE_END)   return 3;
    
    return 0;
}


static void pkt_send_ack(uint8_t seq)    { uart_send_byte(PKT_ACK); uart_send_byte(seq); }
static void pkt_send_nak(uint8_t seq)    { uart_send_byte(PKT_NAK); uart_send_byte(seq); }


void iap_state_machline(void)
{
    char line[64];

    uint8_t  pkt_data[PKT_MAX_DATA];
    uint16_t pkt_len;
    uint8_t  pkt_seq;
    uint8_t  result;
    uint8_t  local_crc;
    
    printf("BOOT OK\r\n");
    while(1)
    {
         switch(g_state)
         {
                case STATE_IDLE:
                if(wait_line(line,sizeof(line)))
                {
                    printf("Received: %s\r\n", line);
                    if(strcmp(line,"START") == 0)
                    {
                        //这里写清除flash
                        erase_app_sectors();
                        uart_send_str("ERASE_OK\r\n");
                        g_state = STATE_WAIT_SIZE;
                    }
                    else if(strcmp(line,"QUERY") == 0)
                    {
                        uart_send_str("BOOT OK\r\n");
                    }
                    else
                    {
                        uart_send_str("CMD_ERR\r\n");
                    }
                }
                break;
             case STATE_WAIT_SIZE:
                if(wait_line(line,sizeof(line)))
                {
                    if(strncmp(line,"SIZE:",5) == 0)
                    {
                        g_bin_size = atoi(&line[5]);
                        if(g_bin_size == 0 || g_bin_size > 960 *1024)
                        {
                            uart_send_str("SIZE_ERR\r\n");
                            g_state = STATE_IDLE;
                        }
                        else
                        {
                            g_flash_addr = APP_BASE_ADDR;
                            g_bytes_received = 0;
                            batch_idx = 0;
                            g_state = STATE_WAIT_BIN;
                            uart_send_str("SEND_BIN\r\n");
                        }
                     }
                }
                break;
            case STATE_WAIT_BIN:
                if(rx_read != rx_write) {
                    g_state = STATE_RECEIVING;
                }
                break;
            case STATE_RECEIVING:
                //读取一帧
                //fifo_flush();
                result = pkt_receive(pkt_data,&pkt_len,&pkt_seq,&local_crc);
                if(result == 0)
                {
                    pkt_send_nak(pkt_seq);
                    //g_state = STATE_IDLE;
                    delay_1ms(10); // 给上位机一点反应时间
                    fifo_flush();
                    break;
                }
                else if(result == 1)
                {
                    if(batch_idx < PKT_BATCH_COUNT)
                    {
                        //保存CRC
                        batch_crcs[batch_idx++] = local_crc;
                        /* ★ 批量写入 Flash，一次 unlock/lock */
                        uint8_t write_err = flash_write_batch(g_flash_addr, pkt_data, pkt_len);
                        if(write_err)
                        {
                            //printf("Flash err=%d @0x%08X\r\n", write_err, (unsigned int)g_flash_addr);
                            g_state = STATE_IDLE;
                            g_flash_addr   = APP_BASE_ADDR;
                            g_bytes_received = 0;
                            batch_idx = 0;
                            pkt_send_nak(pkt_seq);
                            break;
                        }
                        g_flash_addr += pkt_len;
                        g_bytes_received += pkt_len;
                        pkt_send_ack(pkt_seq);
                        
                    }
                    else
                    {
                        //该收到CRC校验包没有收到
                        g_flash_addr = APP_BASE_ADDR;
                        g_bytes_received = 0;
                        batch_idx = 0;
                        g_state = STATE_IDLE;
                        pkt_send_nak(pkt_seq);   // 通知 PC
                        fifo_flush();
                        break;
                    }
                }
                else if(result == 2)
                {
                    //校验包
                    if(batch_idx == 0)
                    {
                        /* 真正的异常：一包数据都没收到，却收到了批次校验包 */
                        g_flash_addr = APP_BASE_ADDR;
                        g_bytes_received = 0;
                        batch_idx = 0;
                        g_state = STATE_IDLE;
                        pkt_send_nak(pkt_seq);
                        fifo_flush();
                        break;
                    }
                    else
                    {
                        uint8_t ok = 1;
                        for(uint8_t i = 0;i < batch_idx;i++)
                        {
                            if(pkt_data[i] != batch_crcs[i])
                            {
                                ok = 0;
                            }
                        }
                        
                        if(ok)
                        {
                            batch_idx = 0;
                            pkt_send_ack(pkt_seq);
                        }
                        else
                        {
                            pkt_send_nak(pkt_seq);
                            g_state = STATE_IDLE;
                            break;
                        }
                    }
                }
                else if(result == 3)
                {
                    uint32_t file_size = (uint32_t)pkt_data[0]
                                   | ((uint32_t)pkt_data[1] << 8)
                                   | ((uint32_t)pkt_data[2] << 16)
                                   | ((uint32_t)pkt_data[3] << 24);
                    if(file_size == g_bytes_received)
                    {
                        pkt_send_ack(pkt_seq);
                        g_state = STATE_CHECK;
                    }
                    else
                    {
                        pkt_send_nak(pkt_seq);
                        g_state = STATE_IDLE;
                    }
                }
                break;
            case STATE_CHECK:
                printf("\r\n===== Verify =====\r\n");
                printf("Got: %d / Expected: %d\r\n", g_bytes_received, g_bin_size);
                if(g_bytes_received >= g_bin_size)
                {
                    uint32_t sp = *(volatile uint32_t*)APP_BASE_ADDR;
                    printf("SP=0x%08X\r\n", sp);
                    if(sp >= 0x20000000 && sp <= 0x20040000)
                    {
                        printf("Verify OK!\r\n");
                        //写魔数
                        fmc_unlock();
                        fmc_flag_clear(FMC_FLAG_END | FMC_FLAG_OPERR | FMC_FLAG_WPERR | FMC_FLAG_PGMERR | FMC_FLAG_PGSERR);
                        fmc_sector_erase(CTL_SECTOR_NUMBER_2);
                        fmc_lock();
                        
                        uint8_t err = flash_write_word(MAGIC_ADDR, IAP_MAGIC);
                        if(err) 
                        {
                            printf("Magic write FAIL!\r\n");
                            uart_send_str("MAGIC_ERR\r\n");
                        } else 
                        {
                            printf("Magic written.\r\n");
                            uart_send_str("OK\r\n");
                            delay_1ms(500);
                            jump_to_app();
                        }
                    }
                    else
                    {
                        printf("Bad SP!\r\n");
                        uart_send_str("VERIFY_FAIL\r\n");
                    }
                }
                else
                {
                    printf("Size mismatch!\r\n");
                    uart_send_str("SIZE_MISMATCH\r\n");
                }
                g_state = STATE_IDLE;
                break;
            default:
                break;
         }
    }
}
