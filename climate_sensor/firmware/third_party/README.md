# Third-party code

| Folder | What | License |
|---|---|---|
| `cmsis` | Arm CMSIS and the STM32F7 device headers | Apache-2.0, `cmsis/LICENSE.txt` |
| `freertos` | FreeRTOS kernel 11.1 | MIT, in the file headers |
| `hal` | STM32F7 HAL drivers 1.3.4 | BSD-3-Clause, `hal/LICENSE.md` |
| `lan8742` | Ethernet PHY driver from STMicroelectronics | BSD-3-Clause, `lan8742/LICENSE.md` |
| `lwip` | lwIP 2.2.1 and its FreeRTOS port | BSD-3-Clause, `lwip/COPYING` |
| `sht3x` | SHT31 driver by Konstantin Belyalov, humidity changed to 0.01 % steps | MIT |

`../startup` holds the start-up code and linker script that STM32CubeIDE generates, and
`../app/ethernetif.c` follows ST's LwIP example for this board.
