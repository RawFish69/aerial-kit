# AK ESC Rev A block diagram (proposed, not built)

```mermaid
flowchart LR
  BAT["Battery 3S-6S"] --> TVS["SMBJ26A TVS"]
  BAT --> CAP["470 uF + 12 x 10 uF"]
  BAT --> LDO1["TPS7A1601<br/>10.1 V"]
  LDO1 --> LDO2["TLV767<br/>3.3 V"]
  LDO1 --> DRV["DRV8300N<br/>+ 3 bootstrap diodes"]
  LDO2 --> MCU["STM32G071KBU6"]
  FC["Flight controller"] <-- "DShot (PB4)" --> MCU
  MCU -- "telemetry (PB6)" --> FC
  MCU -- "6 x PWM, TIM1" --> DRV
  DRV --> FETS["6 x BSC014N04LS<br/>three half bridges"]
  CAP --> FETS
  FETS --> MOTOR["Motor phases A, B, C"]
  FETS -- "low-side return" --> SHUNT["0.5 mOhm shunt"]
  SHUNT --> BATN["Battery negative"]
  SHUNT --> CSA["INA181A3"]
  CSA -- "ADC (PA4) and COMP1 trip (PA1)" --> MCU
  MOTOR -- "BEMF dividers and neutral, COMP2" --> MCU
  NTC["NTC by the FETs"] --> MCU
  BAT -- "100k/10k (PA6)" --> MCU
```
