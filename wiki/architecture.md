# Architettura a 3 Livelli — Booster K1

```mermaid
flowchart TB
    subgraph ctrl["Controller"]
        ui["UserInterface"]
        brain["Brain"]
    end
    subgraph middle_layer["Middle layer"]
        perceptor["Perceptor"]
    end
    subgraph sim["SIM_ROB"]
        rob["RobotBody"]
        gz[("GazeboSim")]
    end

    ui -->|"goal"| brain
    brain -->|"commands"| perceptor
    perceptor -->|"actuation_middle"| rob
    perceptor -->|"percepts"| brain
    rob -->|"actuation_low"| gz
    gz -->|"sensors_raw"| rob
    rob -->|"sensors"| perceptor

    classDef proc fill:#e8f1ff,stroke:#2b6cb0,color:#1a365d
    classDef simnode fill:#fff4e5,stroke:#c05621,color:#7b341e
    class ui,brain,rob,perceptor proc
    class gz simnode
```
