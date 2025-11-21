// 包含头文件
#include "HWT101.h"           // HWT101陀螺仪驱动头文件
#include "stm32f1xx_hal_gpio.h"  // STM32F4 HAL库GPIO头文件
#include <stdio.h>             // 标准输入输出，用于printf调试
#include "wit_c_sdk.h"         // 维特智能传感器SDK头文件

/* 私有函数声明 - 这些函数只在当前文件内部使用 */
static void SDA_IN(void);      // 设置SDA为输入模式
static void SDA_OUT(void);     // 设置SDA为输出模式  
static void Delay(uint32_t count);  // 微秒级延时函数

// 数据更新标志位定义
#define ACC_UPDATE      0x01   // 加速度数据更新标志
#define GYRO_UPDATE     0x02   // 陀螺仪数据更新标志
#define ANGLE_UPDATE    0x04   // 角度数据更新标志
#define MAG_UPDATE      0x08   // 磁力计数据更新标志
#define READ_UPDATE     0x80   // 读取数据更新标志

// 全局变量定义
static volatile char s_cDataUpdate = 0;  // 数据更新标志位（volatile防止编译器优化）
static volatile char s_cCmd = 0xff;      // 命令标志位
float fAcc[3], fGyro[3], fAngle[3];     // 存储加速度、角速度、角度的数组

// 函数声明
static void CmdProcess(void);           // 命令处理函数
static void AutoScanSensor(void);       // 自动扫描传感器地址函数
static void CopeSensorData(uint32_t uiReg, uint32_t uiRegNum);  // 传感器数据处理回调函数

//-------------------------------------------------------
// 延时函数（从F1移植到F4的时序调整）
//-------------------------------------------------------
#define F1_CLOCK       72     // F1主频72MHz
#define F4_CLOCK       168    // F4主频168MHz
#define DELAY_SCALE    ((float)F4_CLOCK / F1_CLOCK)  // 延时缩放系数

// 微秒级延时函数
static void Delay(uint32_t count)
{
    // 基于F1的循环延时，通过系数适配F4频率
    volatile uint32_t i = (uint32_t)(count * 8 * DELAY_SCALE);
    while(i--);  // 空循环实现延时
}

//-------------------------------------------------------
// GPIO模式切换函数
//-------------------------------------------------------
// 设置SDA为输入模式（用于读取数据）
static void SDA_IN(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};  // GPIO初始化结构体
    GPIO_InitStruct.Pin = IIC_SDA_PIN;        // 配置SDA引脚
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;   // 输入模式
    GPIO_InitStruct.Pull = GPIO_PULLUP;       // 上拉电阻
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;  // 高速模式
    HAL_GPIO_Init(IIC_GPIO_PORT, &GPIO_InitStruct);  // 初始化GPIO
}

// 设置SDA为输出模式（用于发送数据）
static void SDA_OUT(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = IIC_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;    // 开漏输出模式
    GPIO_InitStruct.Pull = GPIO_PULLUP;            // 上拉电阻
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(IIC_GPIO_PORT, &GPIO_InitStruct);
}

//-------------------------------------------------------
// I2C初始化函数
//-------------------------------------------------------
void IIC_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();  // 使能GPIOB时钟
    
    /* SCL引脚初始化 */
    GPIO_InitStruct.Pin = IIC_SCL_PIN;         // SCL时钟引脚
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD; // 开漏输出
    GPIO_InitStruct.Pull = GPIO_PULLUP;         // 上拉
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;  // 高速
    HAL_GPIO_Init(IIC_GPIO_PORT, &GPIO_InitStruct);
    
    /* 初始化SDA为输出模式 */
    SDA_OUT();
    
    /* 初始状态：SCL和SDA都置高 */
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN|IIC_SDA_PIN, GPIO_PIN_SET);
}

//-------------------------------------------------------
// I2C总线控制函数
//-------------------------------------------------------
// I2C起始信号
void IIC_Start(void)
{
    SDA_OUT();  // 设置SDA为输出
    // 起始条件：SDA从高到低变化时，SCL为高
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SDA_PIN, GPIO_PIN_SET);  // SDA高
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_SET);  // SCL高
    Delay(5);   // 延时保持
    
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SDA_PIN, GPIO_PIN_RESET);  // SDA拉低
    Delay(5);
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL拉低
}

// I2C停止信号
void IIC_Stop(void)
{
    SDA_OUT();  // 设置SDA为输出
    // 停止条件：SDA从低到高变化时，SCL为高
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL低
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SDA_PIN, GPIO_PIN_RESET);  // SDA低
    Delay(5);
    
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_SET);    // SCL高
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SDA_PIN, GPIO_PIN_SET);    // SDA高
    Delay(5);
}

// 等待从设备应答
uint8_t IIC_Wait_Ack(void)
{
    uint8_t ucErrTime = 0;
    SDA_IN();  // 设置SDA为输入，准备读取ACK
    
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SDA_PIN, GPIO_PIN_SET);  // 释放SDA
    Delay(1);
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_SET);  // SCL置高
    Delay(5);
    
    // 等待SDA被从设备拉低（ACK信号）
    while(HAL_GPIO_ReadPin(IIC_GPIO_PORT, IIC_SDA_PIN))
    {
        if(++ucErrTime > 50)  // 超时判断
        {
            IIC_Stop();      // 超时则停止传输
            return 1;        // 返回错误
        }
        Delay(5);
    }
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL拉低
    return 0;  // 成功收到ACK
}

// 发送应答信号
void IIC_Ack(void)
{
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL低
    SDA_OUT();  // SDA设为输出
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SDA_PIN, GPIO_PIN_RESET);  // SDA拉低（ACK）
    Delay(5);
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_SET);    // SCL高
    Delay(5);
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL低
}

// 发送非应答信号
void IIC_NAck(void)
{
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL低
    SDA_OUT();  // SDA设为输出
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SDA_PIN, GPIO_PIN_SET);    // SDA高（NACK）
    Delay(5);
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_SET);    // SCL高
    Delay(5);
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL低
}

//-------------------------------------------------------
// 数据传输函数
//-------------------------------------------------------
// 发送一个字节数据
void IIC_Send_Byte(uint8_t txd)
{
    uint8_t t;
    SDA_OUT();  // SDA设为输出
    HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL低
    
    // 逐位发送，从高位开始
    for(t=0; t<8; t++)
    {
        // 根据当前位设置SDA电平
        HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SDA_PIN, (txd & 0x80) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        txd <<= 1;  // 左移准备下一位
        Delay(2);
        
        // 产生时钟脉冲
        HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_SET);  // SCL高
        Delay(5);
        HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL低
        Delay(3);
    }
}

// 读取一个字节数据
uint8_t IIC_Read_Byte(uint8_t ack)
{
    uint8_t i, receive = 0;
    SDA_IN();  // SDA设为输入，准备读取
    
    for(i=0; i<8; i++)
    {
        HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_RESET);  // SCL低
        Delay(5);
        HAL_GPIO_WritePin(IIC_GPIO_PORT, IIC_SCL_PIN, GPIO_PIN_SET);    // SCL高
        receive <<= 1;  // 左移接收位
        if(HAL_GPIO_ReadPin(IIC_GPIO_PORT, IIC_SDA_PIN)) receive |= 0x01;  // 读取SDA状态
        Delay(5);
    }
    if(ack) IIC_Ack();   // 发送ACK
    else IIC_NAck();     // 发送NACK
    return receive;
}

//-------------------------------------------------------
// I2C读写封装函数
//-------------------------------------------------------
// 从I2C设备读取多个字节
int32_t IICreadBytes(uint8_t dev, uint8_t reg, uint8_t *data, uint32_t length)
{
    IIC_Start();  // 起始信号
    IIC_Send_Byte(dev & 0xFE);  // 发送设备地址（写模式）
    if(IIC_Wait_Ack()) return 0;  // 等待ACK
    
    IIC_Send_Byte(reg);  // 发送寄存器地址
    if(IIC_Wait_Ack()) return 0;
    
    IIC_Start();  // 重复起始信号
    IIC_Send_Byte(dev | 0x01);  // 发送设备地址（读模式）
    if(IIC_Wait_Ack()) return 0;
    
    // 连续读取数据
    for(uint32_t i=0; i<length; i++)
    {
        data[i] = IIC_Read_Byte((i != (length-1)) ? 1 : 0);  // 最后一个字节发NACK
    }
    IIC_Stop();  // 停止信号
    return 1;    // 读取成功
}

// 向I2C设备写入多个字节
int32_t IICwriteBytes(uint8_t dev, uint8_t reg, uint8_t* data, uint32_t length)
{
    IIC_Start();  // 起始信号
    IIC_Send_Byte(dev & 0xFE);  // 发送设备地址（写模式）
    if(IIC_Wait_Ack()) return 0;
    
    IIC_Send_Byte(reg);  // 发送寄存器地址
    if(IIC_Wait_Ack()) return 0;
    
    // 连续写入数据
    for(uint32_t i=0; i<length; i++)
    {
        IIC_Send_Byte(data[i]);  // 发送数据字节
        if(IIC_Wait_Ack()) return 0;
    }
    IIC_Stop();  // 停止信号
    return 1;    // 写入成功
}

// 毫秒级延时函数（供SDK使用）
void delay_ms(uint16_t ucMs)
{
    volatile uint32_t i = ucMs * 168000 / 4;  // 基于F4主频的粗略延时
    while(i--);
}

//-------------------------------------------------------
// 传感器数据处理回调函数
//-------------------------------------------------------
static void CopeSensorData(uint32_t uiReg, uint32_t uiRegNum)
{
    int i;
    // 遍历所有更新的寄存器
    for(i = 0; i < uiRegNum; i++)
    {
        switch(uiReg)
        {
            // 注释掉的case表示这些寄存器也会触发更新，但当前只关注特定寄存器
            case AZ:  // Z轴加速度寄存器
                s_cDataUpdate |= ACC_UPDATE;  // 设置加速度更新标志
                break;
            case GZ:  // Z轴陀螺仪寄存器  
                s_cDataUpdate |= GYRO_UPDATE;  // 设置陀螺仪更新标志
                break;
            case HZ:  // Z轴磁力计寄存器
                s_cDataUpdate |= MAG_UPDATE;  // 设置磁力计更新标志
                break;
            case Yaw:  // 偏航角寄存器
                s_cDataUpdate |= ANGLE_UPDATE;  // 设置角度更新标志
                break;
            default:   // 其他寄存器
                s_cDataUpdate |= READ_UPDATE;  // 设置读取更新标志
                break;
        }
        uiReg++;  // 检查下一个寄存器
    }
}

//-------------------------------------------------------
// 自动扫描传感器地址函数
//-------------------------------------------------------
static void AutoScanSensor(void)
{
    int i, iRetry;
    
    // 扫描所有可能的I2C地址（0x00-0x7E）
    for(i = 0; i < 0x7F; i++)
    {
        WitInit(WIT_PROTOCOL_I2C, i);  // 初始化传感器
        iRetry = 2;  // 重试次数
        do
        {
            s_cDataUpdate = 0;  // 清除更新标志
            WitReadReg(AX, 3);  // 读取加速度寄存器
            delay_ms(5);         // 短暂延时
            if(s_cDataUpdate != 0)  // 如果收到数据
            {
                // 找到传感器，地址为i
                return;  // 找到传感器，直接返回
            }
            iRetry--;  // 减少重试次数
        }while(iRetry);        // 重试机制
    }
    // 扫描完成未找到传感器
}

//-------------------------------------------------------
// HWT101陀螺仪初始化函数
//-------------------------------------------------------
void HWT101_Init()
{
    // 初始化传感器SDK（I2C协议，地址0x50）
    WitInit(WIT_PROTOCOL_I2C, 0x50);
    // 注册I2C读写函数
    WitI2cFuncRegister(IICwriteBytes, IICreadBytes);
    // 注册数据回调函数
    WitRegisterCallBack(CopeSensorData);
    // 注册延时函数
    WitDelayMsRegister(delay_ms);
    // 自动扫描并连接传感器
    AutoScanSensor();    
}

//-------------------------------------------------------
// 获取传感器数据函数
//-------------------------------------------------------
void HWT101_GetValue()
{
    // 读取12个寄存器（AX到Yaw）
    WitReadReg(AX, 12);
    
    // 检查是否有数据更新
    if(s_cDataUpdate)
    {
        // 转换原始数据为物理量
        for(int i = 0; i < 3; i++)
        {
            // 加速度转换：16g量程，-32768~32767对应-16g~16g
            fAcc[i] = sReg[AX+i] / 32768.0f * 16.0f;
            // 角速度转换：2000dps量程
            fGyro[i] = sReg[GX+i] / 32768.0f * 2000.0f;
            // 角度转换：-180°~180°
            fAngle[i] = sReg[Roll+i] / 32768.0f * 180.0f;
        }
        
        // 处理加速度数据更新
        if(s_cDataUpdate & ACC_UPDATE)
        {
            // 可以在此添加加速度数据处理代码
            s_cDataUpdate &= ~ACC_UPDATE;  // 清除标志位
        }
        
        // 处理陀螺仪数据更新
        if(s_cDataUpdate & GYRO_UPDATE)
        {
            // 可以在此添加陀螺仪数据处理代码
            s_cDataUpdate &= ~GYRO_UPDATE;  // 清除标志位
        }
        
        // 处理角度数据更新
        if(s_cDataUpdate & ANGLE_UPDATE)
        {
            // 可以在此添加角度数据处理代码
            s_cDataUpdate &= ~ANGLE_UPDATE;  // 清除标志位
        }
        
        // 处理磁力计数据更新
        if(s_cDataUpdate & MAG_UPDATE)
        {
            // 可以在此添加磁力计数据处理代码
            s_cDataUpdate &= ~MAG_UPDATE;  // 清除标志位
        }
    }
}