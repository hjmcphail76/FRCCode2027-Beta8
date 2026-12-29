```mermaid
flowchart TD
  In[Driver inputs + robot mode] --> Co[Coordinator<br/>WantedState → CurrentState]
  Co <-->|WantedState down, status up| S

  subgraph S[Subsystem, one per mechanism]
    direction TB
    W[WantedState] --> T[Handle transitions<br/>wait states only if needed]
    T --> C[CurrentState]
    C --> A[Apply outputs]
  end

  S <--> IO[Hardware IO<br/>real or sim]
  Cmd[Commands<br/>autos, characterization] -.->|direct control| S
```