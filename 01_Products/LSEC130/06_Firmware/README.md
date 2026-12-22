# Firmware Images

| File | Target | Image origin | Validation |
|---|---|---|---|
| [S21C_20230807.hex](Charging_Station_S21C/S21C_20230807.hex) | S21C station, STM32F103RC project | Unmodified image distributed with the 2023-08-07 S21C source | Intel HEX record checksum/address checks; not rebuilt or flashed in this publication |

SHA-256:

```text
c1418b4a8b9f8ae91fcd066cf042abbd91b869606de54d761eac96b798578184  Charging_Station_S21C/S21C_20230807.hex
```

The two S21C images in the input archive were byte-identical; this directory contains one copy. There is no verified S23C V2.0 or chassis-controller image in this product directory. Select chassis firmware through its existing model/controller page. Match the physical board before programming.
