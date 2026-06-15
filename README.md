# MCU_GD32F4xx_demo
小张的学习仓库
# 使用说明
## bootloader命令
START\r\n       开始升级  
SIZE:xx\r\n     设置升级文件大小  
## APP修改
### main函数开头添加:
SCB->VTOR = 0x08010000;  
__enable_irq();
### 修改system_gd32f4xx.c
把宏定义VECT_TAB_OFFSET改成:
#define VECT_TAB_OFFSET  (uint32_t)0x10000             /* vector table base offset */
### 魔法棒设置
![keil设置图](./keil_set.png)

# 更新
## 更新之后不能用串口工具升级，需要用对应的python脚本
使用pyhton脚本把端口号修改、文件名修改即可
