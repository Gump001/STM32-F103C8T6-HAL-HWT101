// 防止头文件重复包含的宏定义
#ifndef __HWT101_H_
#define __HWT101_H_

// 包含HAL库头文件
#include "stm32f1xx_hal.h"


/* 全局变量声明 - 添加这些行 */
extern float fAcc[3];
extern float fGyro[3];
extern float fAngle[3];
//main函数里直接会用


/* 硬件引脚定义 */
#define IIC_GPIO_PORT    GPIOB      // I2C使用的GPIO端口（B端口）
#define IIC_SCL_PIN      GPIO_PIN_10  // SCL时钟线引脚（PB10）
#define IIC_SDA_PIN      GPIO_PIN_11  // SDA数据线引脚（PB11）

/* 函数声明 - 这些函数可供外部文件调用 */

// I2C基础函数
void IIC_Init(void);                 // I2C初始化
void IIC_Start(void);               // I2C起始信号
void IIC_Stop(void);                // I2C停止信号
uint8_t IIC_Wait_Ack(void);         // 等待应答
void IIC_Ack(void);                 // 发送应答
void IIC_NAck(void);                // 发送非应答
void IIC_Send_Byte(uint8_t txd);    // 发送一个字节
uint8_t IIC_Read_Byte(uint8_t ack); // 读取一个字节

// I2C读写封装函数
int32_t IICreadBytes(uint8_t dev, uint8_t reg, uint8_t *data, uint32_t length);   // 读取多个字节
int32_t IICwriteBytes(uint8_t dev, uint8_t reg, uint8_t* data, uint32_t length);  // 写入多个字节

// HWT101传感器函数
void HWT101_Init();                 // 陀螺仪初始化
void HWT101_GetValue();             // 获取传感器数据

// 示例使用代码（注释说明）
//-------------------------------------------------------------------------------------------------
/* USER CODE BEGIN 2 */
    // HWT101_Init();  // 在程序初始化部分调用传感器初始化
/* USER CODE END 2 */

/* USER CODE BEGIN 3 */
    // extern float fAcc[3], fGyro[3], fAngle[3];  // 声明外部变量
    // HWT101_GetValue();  // 在主循环中调用获取数据

    // 传感器校准示例（注释掉的代码）
    // if (WitStartIYAWCali() != WIT_HAL_OK)  // 开始零偏校准
    // {
    //     OLED_ShowString(3, 3, "Error");  // 校准失败显示错误
    // }else{
    //     OLED_ShowString(5, 5, "ok");     // 校准成功显示OK
    // }
/* USER CODE END 3 */
//-------------------------------------------------------------------------------------------------

#endif  // 结束头文件保护宏
