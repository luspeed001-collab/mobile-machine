# 授权范围与第三方声明

根目录 [MIT 许可证](LICENSE)适用于本项目拥有授权权利的自有软件。
第三方代码保留其原作者的版权和适用条款，混合来源的文件同时适用各部分的条款。

| 来源 | 仓库内的范围 | 适用声明 |
| --- | --- | --- |
| FIRST 和 WPILib 贡献者 | `Bsp/Src/car_model.c`、`Bsp/Inc/car_model.h` 以及 `backup/Bsp/` 的对应文件中的运动学改编 | [随附的 WPILib 许可](licenses/WPILib.txt)和[上游项目](https://github.com/wpilibsuite/allwpilib) |
| Arm CMSIS | `Drivers/CMSIS/` 中标注 Apache-2.0 的文件 | [Apache License 2.0](licenses/Apache-2.0.txt)，保留各文件的版权及归属声明 |
| STMicroelectronics | `Drivers/STM32H7xx_HAL_Driver/`、`Drivers/CMSIS/Device/ST/` 以及工程和备份中的 ST 启动、外设初始化与模板代码 | 以各文件的版权头为准。适用 BSD 三条款的部分见[随附的 ST 许可](licenses/STMicroelectronics-BSD-3-Clause.txt) |
| 硬石嵌入式开发团队 | `Bsp/` 内 `bsp_debug_usart.*`、`bsp_key.*`，以及含硬石版权声明的 `Src/main.c`、`Src/stm32h7xx_assert.c` 和备份中的对应文件 | 保留原版权声明。`bsp_debug_usart.c` 源码明确注明“请勿商用”。涉及这些例程的复用和分发以权利方授权为准 |

以上固件路径均相对于 `firmware/H743_RC_Vehicle/`。

## 固件二进制

通过 `MDK-ARM/Objects/` 和 `backup/MDK-ARM/Objects/` 提供的 HEX、AXF 为原型车固件归档。分发其中涉及的第三方代码时，按适用条款随附相应的版权声明、许可证和免责声明。商用前应核对二进制所用组件的授权，尤其是带有商用限制的例程。

## 图纸和资料

`cad/`、`docs/` 中的 CAD 图纸、照片、采购资料、接线和调试记录、供应商手册公开供查阅。文件中的版权和其他权利由各权利方保留。转载、改编、制造和商用须依据适用的权利方授权。
