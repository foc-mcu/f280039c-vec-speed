# f280039c-vec-speed

F280039C (C2000) 电机速度闭环控制

## 硬件
- MCU: TMS320F280039C (100MHz, C28x DSP)
- 工具链: TI v22.6.2.LTS
- 调试: XDS110 USB Debug Probe

## 功能
- eQEP 正交编码器测速 (32bit 环绕处理)
- V/F 开环启动
- 速度闭环 PI 调节
- SVPWM + 三次谐波注入
- SCI 上位机通信

## 性能
- 稳态转速 13653 counts/s，波动 ±3.4%
- 编译选项: --float_support=fpu32 --tmu_support=tmu0
