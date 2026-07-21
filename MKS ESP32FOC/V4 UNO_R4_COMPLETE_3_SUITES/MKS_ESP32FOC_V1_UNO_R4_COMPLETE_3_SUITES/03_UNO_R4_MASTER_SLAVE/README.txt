SUITE 3 — UNO R4 MASTER / MKS SLAVE

Upload to MKS:
  firmware\MKS_Slave_Node\MKS_Slave_Node.ino

Upload to UNO R4:
  firmware\UNO_R4_Master_Bench\UNO_R4_Master_Bench.ino

Then use the GUI launchers in numerical order.

Connection:
  PC -> USB -> UNO R4 -> UART -> MKS -> motor

The MKS UART RX/TX pins are GUI-configurable and stored in MKS configuration.
The UNO R4 uses its hardware Serial1 pins D0/RX and D1/TX.
Default supply: 24 V, GUI-configurable.
No magnet-strength checks are present.
