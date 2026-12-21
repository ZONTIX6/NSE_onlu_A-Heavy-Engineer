# 4 寸 ST7796S 屏幕点屏程序

这是大疆 RoboMaster A 板的独立屏幕固件。上电后显示示例任务码 `452+321+254+312` 和示例计数 `PICK 10`、`PLACE 11`。用于确认方向、字形和接线。正式数据由调用方传入 `St7796s_Show()`，四组三位数字依次填入 `digits`，未拿到任务码时设置 `task_valid=false`。

## 连线

| 屏端 | A 板中间 2×10 排针 |
|---|---|
| VCC | R2，屏板 J1 断开时使用 5 V |
| GND | R1 |
| CS | J2 / PE4 |
| RESET | M1 / PC3 |
| DC/RS | L1 / PC2 |
| SDI/MOSI | K1 / PE6 |
| SCK | K2 / PE12 |
| LED | N1 / PC4 |

屏板 J1 短接时，屏端 VCC 接稳压 3.3 V，并与 A 板共地。只使用显示功能时，SDO、触摸和 SD 卡信号留空。[屏幕原理图](https://www.lcdwiki.com/res/MSP4021/4.0inch_SPI_Schematic.pdf#page=1)

## 构建

在仓库根目录运行，工具链需在 PATH 中，或使用 `GCC_PATH` 指定其 bin 目录。

```powershell
mingw32-make -f display_demo/Makefile
```

生成 `build/display_demo/st7796s_demo.hex`。这是独立启动镜像，烧录会替换 A 板当前运行程序，项目实验完成后可刷回原镜像。只使用扇区擦除。当前只做离线构建，尚待实板点屏。
