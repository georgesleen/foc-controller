# System diagrams

## Overview

```mermaid
---
title: System overview
config:
  layout: elk
  theme: base
  htmlLabels: false
  themeVariables:
    fontSize: 16px
    lineColor: "#8a94a6"
    titleColor: "#8a94a6"
    clusterBkg: "#f6f7f9"
    clusterBorder: "#c3c9d4"
  themeCSS: ".edgeLabel rect, .edgeLabel .background { fill: #ffffff !important; opacity: 1 !important; }"
  flowchart:
    wrappingWidth: 400
    padding: 12
---
flowchart TB
    USB["USB-C input"]
    BAT["Battery / bench input"]
    BUS("`**Motor bus**
    7–22 V`")
    PROT["Bus protection"]
    LOGIC["Logic power"]
    MCU["Controller"]
    STAGE["Power stage"]
    SENSE["Current sensing"]
    OCP["Overcurrent protection"]
    MOTOR[["Motor"]]
    ENC["Encoder"]

    USB -->|one-way| BUS
    BAT <-->|regen in battery mode| BUS
    BUS --- PROT
    BUS --> LOGIC
    USB -.->|logic-only mode| LOGIC
    LOGIC --> MCU
    LOGIC -->|gate supply| STAGE
    USB -->|USB data · PD| MCU
    BUS --> STAGE
    MCU -->|PWM| STAGE
    STAGE -->|phases| SENSE -->|phases| MOTOR
    SENSE -->|PWM-synced samples| MCU
    SENSE --> OCP
    OCP -->|all gates off| STAGE
    OCP -->|fault| MCU
    MOTOR -.- ENC -->|angle| MCU

    classDef power fill:#f8d7d3,stroke:#c0392b,stroke-width:2px,color:#111
    classDef bus fill:#f8d7d3,stroke:#c0392b,stroke-width:4px,color:#111
    classDef logic fill:#d6e4fa,stroke:#2c5aa0,stroke-width:2px,color:#111
    classDef protect fill:#fbeec2,stroke:#b8860b,stroke-width:2px,color:#111
    classDef sense fill:#d7efd4,stroke:#2e7d32,stroke-width:2px,color:#111
    classDef ext fill:#ffffff,stroke:#8a94a6,stroke-width:1px,stroke-dasharray:4 3,color:#555
    class USB,BAT,STAGE,MOTOR power
    class BUS bus
    class LOGIC,MCU logic
    class PROT,OCP protect
    class SENSE,ENC sense
```

## Power path

```mermaid
---
title: Power path
config:
  layout: dagre
  theme: base
  htmlLabels: false
  themeVariables:
    fontSize: 16px
    lineColor: "#8a94a6"
    titleColor: "#8a94a6"
    clusterBkg: "#f6f7f9"
    clusterBorder: "#c3c9d4"
  themeCSS: ".edgeLabel rect, .edgeLabel .background { fill: #ffffff !important; opacity: 1 !important; }"
  flowchart:
    wrappingWidth: 400
    padding: 12
---
flowchart TB
    subgraph USBIN["USB-C input"]
        USB["USB-C"]
        PD["PD sink"]
        EFUSE["`**eFuse**
        one-way`"]
    end
    subgraph BATIN["Battery / bench input"]
        XT60["Battery connector"]
        RPP["`**Input switch**
        two-way, reverse-polarity protected`"]
        IBAT["Battery current sense"]
    end

    BUS("`**Motor bus**
    7–22 V`")

    subgraph PROT["Bus protection"]
        TVS["TVS"]
        CAPS["Bulk caps"]
        CHOP["`**Brake chopper**
        on 22.8 V · off 22.2 V`"]
    end

    subgraph LOGIC["Logic power"]
        AUXLDO["4.5 V aux LDO"]
        BUCK["5 V buck"]
        OR["Ideal-diode OR"]
        LDO["3.3 V LDO"]
        REF["2.5 V reference"]
        GVDD["11 V gate supply"]
    end

    MCU["Controller"]
    DRV["Gate driver"]
    BRIDGE["MOSFET bridge"]
    ANALOG["Analog front end"]

    USB -->|CC| PD
    USB -->|VBUS| EFUSE --> BUS
    USB -.->|VBUS| AUXLDO -.->|4.5 V| OR
    XT60 --> RPP --> IBAT <--> BUS
    BUS --- TVS
    BUS --- CAPS
    BUS --- CHOP
    BUS --> BUCK -->|5 V| OR -->|4.5–5 V| LDO -->|3.3 V| MCU
    BUCK -->|5 V| ANALOG
    BUCK --> REF -->|2.5 V| ANALOG
    BUS --> GVDD -->|11 V| DRV
    BUS --> BRIDGE
    PD -.->|I2C| MCU
    MCU -.->|enable| EFUSE
    MCU -.->|enable| RPP
    CHOP -.->|status| MCU
    classDef power fill:#f8d7d3,stroke:#c0392b,stroke-width:2px,color:#111
    classDef bus fill:#f8d7d3,stroke:#c0392b,stroke-width:4px,color:#111
    classDef logic fill:#d6e4fa,stroke:#2c5aa0,stroke-width:2px,color:#111
    classDef protect fill:#fbeec2,stroke:#b8860b,stroke-width:2px,color:#111
    classDef sense fill:#d7efd4,stroke:#2e7d32,stroke-width:2px,color:#111
    classDef ext fill:#ffffff,stroke:#8a94a6,stroke-width:1px,stroke-dasharray:4 3,color:#555
    class USB,EFUSE,XT60,RPP,AUXLDO,BUCK,GVDD power
    class BUS bus
    class PD,OR,LDO,REF logic
    class TVS,CAPS,CHOP protect
    class IBAT sense
    class MCU,DRV,BRIDGE,ANALOG ext
```

## Control and sensing loop

```mermaid
---
title: Control and sensing loop
config:
  layout: dagre
  theme: base
  htmlLabels: false
  themeVariables:
    fontSize: 16px
    lineColor: "#8a94a6"
    titleColor: "#8a94a6"
    clusterBkg: "#f6f7f9"
    clusterBorder: "#c3c9d4"
  themeCSS: ".edgeLabel rect, .edgeLabel .background { fill: #ffffff !important; opacity: 1 !important; }"
  flowchart:
    wrappingWidth: 400
    padding: 12
---
flowchart TB
    subgraph RP["Controller"]
        SYNC["`**Sync PWM slice**
        sample timing`"]
        PIO["`**PIO**
        ADC capture`"]
        DMA["`**DMA**
        ring buffer`"]
        CORE1["`**Core 1**
        FOC current loop`"]
        PWM["`**PWM slices**
        6 outputs`"]
        SPI["SPI"]
        CORE0["`**Core 0**
        USB · PD · supervisor`"]
    end

    subgraph STAGE["Power stage"]
        BUF["Gating buffer"]
        DRV["Gate driver"]
        BRIDGE["MOSFET bridge"]
    end

    subgraph SENSE["Current sensing"]
        SHUNT["Phase shunts ×3"]
        INA["Current-sense amps ×3"]
        ADC["Simultaneous ADCs ×3"]
    end

    subgraph OCP["Overcurrent protection"]
        COMP["Window comparators"]
        LATCH["Fault latch"]
    end

    MOTOR[["Motor"]]
    ENC["Encoder"]

    SYNC -->|edge| PIO
    PIO <-->|CS · SCLK · data| ADC
    PIO --> DMA --> CORE1 --> PWM
    PWM -->|6× PWM| BUF --> DRV --> BRIDGE
    BRIDGE -->|phases| SHUNT -->|phases| MOTOR
    SHUNT --> INA --> ADC
    INA --> COMP --> LATCH
    LATCH -->|OE: gates off| BUF
    LATCH -->|IRQ| CORE1
    MOTOR -.- ENC <-->|SPI| SPI --> CORE1
    CORE0 <-->|setpoints · telemetry| CORE1
    classDef power fill:#f8d7d3,stroke:#c0392b,stroke-width:2px,color:#111
    classDef bus fill:#f8d7d3,stroke:#c0392b,stroke-width:4px,color:#111
    classDef logic fill:#d6e4fa,stroke:#2c5aa0,stroke-width:2px,color:#111
    classDef protect fill:#fbeec2,stroke:#b8860b,stroke-width:2px,color:#111
    classDef sense fill:#d7efd4,stroke:#2e7d32,stroke-width:2px,color:#111
    classDef ext fill:#ffffff,stroke:#8a94a6,stroke-width:1px,stroke-dasharray:4 3,color:#555
    class DRV,BRIDGE,MOTOR power
    class SYNC,PIO,DMA,CORE1,PWM,SPI,CORE0,BUF logic
    class COMP,LATCH protect
    class SHUNT,INA,ADC,ENC sense
```
