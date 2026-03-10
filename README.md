# BNO08x Embedded Driver for STM32F4
BNO08x 系列传感器嵌入式驱动库，支持 UART、I2C、SPI 三种通信接口，基于 STM32F4 HAL 库开发。
- **三接口支持**：UART / I2C / SPI 三种通信方式独立实现
- **HAL 库开发**：基于 STM32F4xx HAL 库
- **数据输出**：支持 VOFA+ 数据可视化协议

## 📋通信流程 (SPI 示例)
### 1.硬件链接
```
    BNO08X_VDD       --->  3.3V
    BNO08X_GND       --->  GND
    BNO08X_SPI_CS_N  --->  PC4
    BNO08X_SPI_SCK   --->  --
    BNO08X_SPI_MISO  --->     |- 硬件spi1
    BNO08X_SPI_MOSI  --->  --
    BNO08X_INT       --->  PC3（下降沿外部引脚中断）
    BNO08X_RST_N     --->  PC1
    BNO08X_PS0       --->  PA10
```
### 2.spi通信流程
1. 模式选择：拉高PS0引脚（PS1引脚物理拉高电平），确保上电后选择SPI模式
2. reset：拉低RST_N引脚,低电平时间 > 10ns,等待初始化时间>94ms
3. 清除广告数据包：bno08x会发送三个数据包，需依次等待INT拉低后读取
```
    channel 0 广告数据包     ：0x14 0x01 0x00 0x00 0x00 ...
    channel 2 SH-2初始化消息 : 0x14 0x00 0x02 0x00 0xF1 ...
    channel 1 重启完成消息   ：0x05 0x00 0x01 0x00 0x01 
```
读取完后bno08x进入睡眠状态，进一步操作需要进行wake  

4. 建立通信（获取Product ID）：操作前需要wake并需要响应两个Product ID
```
    wake(拉低ps0引脚) --> 等待INT引脚拉低 --> 拉高ps0 
    --> 发送REPORT_ID_PRODUCT_ID_REQ（0xF9）shtp数据包 
    --> 等待INT引脚拉低 --> 读取第1个Product ID数据包(0x14 0x00 0x02 0x01 0xF8 ...) 
    --> 等待INT引脚拉低 --> 读取第2个Product ID数据包(0x34 0x00 0x02 0x02 0xF8 ...) 
```
读取完后bno08x进入睡眠状态，进一步操作需要进行wake  
5. 配属数据SetFeatureCommand：以配置REPORT_ID_ACCEL（0x01）为例
```
    wake(拉低ps0引脚) --> 等待INT引脚拉低 --> 拉高ps0 
    --> 发送REPORT_ID_SET_FEATURE(0xFD) + ACCEL(0x01) shtp数据包 
    --> 等待INT引脚拉低 --> 读取Get Feature Response(0xfc)
```
6. 读取数据:打开EXTI使能，清除pending cnt，在外部引脚中断挂起标志位并在while循环中处理数据。
### 3.踩坑记录
1. gpio,spi等外设初始化时间短于bno08x初始化时间，导致会在配置bno08x时跳中断，导致初始化时轮询INT引脚捕捉不到低电平  
> 解决方案：初始化stm32外设时关闭EXTI，初始化完成后重新打开EXTI
2. RESET时确保PS0为高电平以启动spi模式
3. reset后没有完全清除三个自动发起的数据包，只读了一个channel的数据包后就开始发送Product I请求，导致校验不过。
4. 将CS_HIGH()和CS_LOW()封装在BNO08x_SPI_Transfer函数中，导致时序出错，只能够读取到第一个数据报数据，之后均出现错位
5. 发起Product ID之前没有进行wake操作，导致无响应
6. wake操作失败，gpio拉低PS0引脚时即使有0.7v的电压也无法唤醒
> 解决方案：将ps0配置为下拉推挽输出
7. Set_Feature前需要唤醒操作，否则读到0x00 0x00 0x00 0x00 shtp header无效数据
8. Set_Feature时同样需要读取在INT下降沿返回的get_Features数据包
9. 缓冲数组shtp_data_rx长度大于276，因在重启第一个广告数据包长度即为276