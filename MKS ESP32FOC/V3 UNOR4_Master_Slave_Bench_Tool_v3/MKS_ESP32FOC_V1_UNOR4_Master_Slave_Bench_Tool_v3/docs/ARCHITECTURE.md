# Architecture

The same permanent MKS firmware supports two exclusive command paths.

## Direct commissioning and standalone bench

`PC GUI -> USB -> MKS ESP32FOC V1 -> motor`

Used for progressive encoder, current-zero, voltage-FOC, current-FOC, PID and profile tests without the Arduino master.

## Final-like master-slave bench

`PC GUI -> USB -> UNO R4 -> UART -> MKS ESP32FOC V1 -> motor`

The MKS is the fast current-FOC motor node. The UNO R4 owns high-level torque, relative-position, velocity, profiles and outer-loop safety.

USB direct and UART master command ownership are mutually exclusive. Both paths boot disabled and ARM starts at zero target.
