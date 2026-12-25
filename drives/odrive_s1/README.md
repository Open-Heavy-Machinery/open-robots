# A simulated ODrive S1

What a controller sees of an [ODrive S1](https://docs.odriverobotics.com/v/latest/hardware/s1-datasheet.html) from the CAN bus, in velocity control. Frames and the shaft's measured motion go in; frames and the speed the shaft should have come out. It is ISO C11 and knows nothing about the simulator that turns the shaft, so the same drive can move an ideal shaft, MuJoCo or, later, Gazebo.

## Messages

The identifier is `(node_id << 5) | command`, 11 bits. Values are little-endian. From [ODrive's documentation, 0.6.12](https://docs.odriverobotics.com/v/0.6.12/manual/can-protocol.html):

| Command | Message | What the simulated drive does |
|---|---|---|
| `0x01` | Heartbeat | sends it every 100 ms, or when asked |
| `0x02` | Estop | lets go of the motor at once; the heartbeat says ESTOP_REQUESTED until Clear_Errors |
| `0x07` | Set_Axis_State | idle (0, 1) and closed loop control (8) |
| `0x09` | Get_Encoder_Estimates | sends position and speed every 10 ms, or when asked |
| `0x0b` | Set_Controller_Mode | velocity control, with the input passed through or ramped |
| `0x0d` | Set_Input_Vel | takes the speed, in rev/s of the motor's shaft; ignores the torque |
| `0x18` | Clear_Errors | clears the reason of the last disarm |

Messages to node `0x3f` reach every drive. "When asked" means a frame with the same identifier and no payload. Anything else sent to the drive has no effect, and the drive **counts it** as unsupported or malformed.

## Not simulated

- **The watchdog, and every error but an Estop** *(planned for v0.2)*. A drive here never fails by itself.
- **Torque, current, voltage, temperature and the drive's limits.** The shaft is assumed to follow the ramp.
- **Position and torque control, calibration, and parameters by SDO.** The drive starts already calibrated.
- **Requests with the RTR bit.** open-tick does not deliver those frames. Ask with an empty payload, which ODrive also accepts.

## An Estop is not a lock

After an Estop the drive obeys the next request for closed loop control, even without a Clear_Errors. That is ODrive's documented behaviour: the disarm reason "does not prevent the axis from getting re-armed". A controller that must stay stopped has to remember it by itself.

## Assumed

ODrive's documentation does not say these, and they have not been compared with a real drive:

- On entering closed loop control, the ramp starts from the shaft's measured speed.
- A speed sent while idle is kept, and used on entering closed loop control.
- An Estop while already idle leaves no error.
- A message too short for its values, or a speed that is not a finite number, is ignored.
