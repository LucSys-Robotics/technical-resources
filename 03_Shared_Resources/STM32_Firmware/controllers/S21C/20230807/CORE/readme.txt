STM32F10x startup files

The three STM32 startup files correspond to Flash density:
  startup_stm32f10x_ld.s: low density, up to 32 KB Flash.
  startup_stm32f10x_md.s: medium density, 64-128 KB Flash.
  startup_stm32f10x_hd.s: high density, 256 KB Flash and above within the supported device family.

Select the startup file for the actual STM32 device. The S21C project selects
startup_stm32f10x_hd.s for STM32F103RC. Do not change it based on filename similarity.
