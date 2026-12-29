# climate_sensor

A temperature and humidity sensor on the network whose readings carry the time at which they
were measured. The same protocol runs on an STM32 and in a program that stands in for it.

```
      STM32F767ZI  or  simulated_board                 computer
 ┌──────────────────────────────────────┐      ┌─────────────────────┐
 │ clock_sync <── NTP exchange every 2 s ├─UDP──┤ climate_receiver    │
 │     │                                │      │   answers with its  │
 │     v                                │      │   own system time   │
 │   clock ──> reading + time, 2 per s  ├─UDP─>│         │           │
 └──────────────────────────────────────┘      └─────────┼───────────┘
                                                         v
                                          /climate, /diagnostics (ROS 2)
```

| Folder | What it does |
|---|---|
| `firmware/core` | NTP messages, clock synchronization and the sensor message, in C without hardware code |
| `firmware/app` | The STM32: Ethernet driver with hardware time stamps, clock, tasks |
| `src` | `climate_receiver` and `simulated_board`, both ROS 2 nodes in C++ |
| `test` | Tests of the core, and of both nodes over real UDP sockets |

## Time

Every exchange gives four times: request sent (T1) and reply received (T4) on the board's clock,
request received (T2) and reply sent (T3) on the computer's clock.

$$
\text{offset} = \frac{(T_2 - T_1) + (T_3 - T_4)}{2}
\qquad
\text{delay} = (T_4 - T_1) - (T_3 - T_2)
$$

- **First a step, then only the speed.** An offset above 10 ms is corrected at once. After that a
  PI controller makes the clock run slightly faster or slower, so time never jumps. Its integral
  part learns how far the crystal is off.
- **Slow exchanges are dropped.** A packet that waited in a queue gives a wrong offset. An
  exchange counts only if its delay is within 0.2 ms of the best of the last eight.
- **Replies are matched by a random number** that the server copies back, so late and foreign
  packets are ignored.
- **A reading is published only while the clock is synchronized**: four good exchanges in a row,
  lost again after a step or five bad or missing ones. Until then the board asks four times a second,
  so it is ready about a second after a start or after someone changed the computer's time.

## Firmware

For the NUCLEO-F767ZI with an SHT31, on FreeRTOS and lwIP.

- The Ethernet peripheral has a clock of its own that stamps every frame in hardware as it is sent
  and received, so interrupts and task switches do not add to T1 and T4. That clock is the
  board's time. Its speed is set in steps of 0.5 ppb.
- Each exchange is also measured with software time stamps. Both offsets go to the computer and
  appear on `/diagnostics`.
- Three tasks: Ethernet, clock and sensor. Received frames go to lwIP without being copied.

| Part | Pin | Board |
|---|---|---|
| SHT31, address 0x45 | SCL, SDA | PB8 (D15), PB9 (D14) |
| | VCC, GND | 5V, GND |
| Ethernet | | straight to the computer, set to 192.168.10.1 |

The green LED is on while the clock is synchronized, the blue one changes with every message.

```bash
cd firmware
make            # needs arm-none-eabi-gcc
make flash      # needs STM32CubeProgrammer
```

Addresses and intervals are in `firmware/config/config.h`.

## Sensor message

52 bytes over UDP, big-endian, with a CRC-32: sequence number, time in ns, temperature, humidity,
the state of the clock and a number that changes at every start. The receiver uses them to count
lost messages and to notice a restart. A lost reading is not sent again: the next one follows half a
second later and is newer. For the time UDP matters even more, because waiting for a repeated packet
would count as network delay and make the offset wrong. The layout is in `firmware/core/sensor_packet.h`.

## Results

**On the NUCLEO-F767ZI**, connected straight to a Windows PC that answered its time requests, for
10 minutes with one exchange every 2 s. The offsets are what the board measured from its hardware
time stamps.

| | |
|---|---|
| Synchronized after the first message | 2.0 s |
| Offset from the computer, 278 of 300 exchanges that were used | median 15 µs, 95 % within 56 µs, largest 0.12 ms |
| The other 22 exchanges | delayed on the way, with offsets up to 3.8 ms, and left out by the delay check |
| Messages received | 1201 of 1201 |

**In simulation**, measured with the simulated board during the six patrols of `run_scenario.py`, where the true error
of its clock is known. The clock starts in 1970 and runs 40 ppm fast.

| | |
|---|---|
| Clock error once synchronized, sampled every 10 s | at most 0.09 ms |
| The computer's own time was set forward by 0.4 to 0.8 s during the patrols | the board noticed, corrected itself and every visited checkpoint still got its reading |
