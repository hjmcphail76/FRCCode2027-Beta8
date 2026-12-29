```mermaid
%%{init: {"flowchart": {"nodeSpacing": 40, "rankSpacing": 55}}}%%
flowchart TD
  In([Driver inputs + robot mode]):::input --> Co["<b>Coordinator</b><br/>picks each subsystem's state"]:::brain
  Co <-->|"wanted state / status"| S["<b>Subsystem</b><br/>WantedState → CurrentState<br/>transitions only if needed<br/>then drives outputs"]:::sub
  Cmd([Commands: autos, SysId]):::input -.->|direct control| S
  S -->|"set / read"| B["<b>BaseMotor</b><br/>built by MotorFactory"]:::motor
  B --> HW["TalonFX · SparkMax · Sim"]:::hw
  B -->|periodicUpdateLogger| L["<b>MotorLogger</b><br/>connected · temperature<br/>position · velocity"]:::log
  L --> AK[("AdvantageKit<br/>path/name/signal")]:::log

  classDef input fill:#374151,stroke:#9ca3af,color:#fff
  classDef brain fill:#6d28d9,stroke:#c4b5fd,color:#fff
  classDef sub fill:#1d4ed8,stroke:#93c5fd,color:#fff
  classDef motor fill:#b45309,stroke:#fcd34d,color:#fff
  classDef hw fill:#78350f,stroke:#fcd34d,color:#fff
  classDef log fill:#047857,stroke:#6ee7b7,color:#fff
```

Drive uses its own GyroIO and ModuleIO layers instead of BaseMotor.
