# Architecture

`GUI -> UNO R4 -> MKS ESP32FOC V1 -> motor`

The MKS is a calibrated current-FOC slave. The UNO R4 owns high-level commands, profiles, position/velocity PID and test safety. This is intentionally close to the future exoskeleton integration, where the bench command generator will be replaced by the existing assistance/tension/safety logic.
