# Role System and Roles

Role system overview:
- Roles are modular features enabled by parameters.
- Roles are compiled in if USE_*_ROLE in
  [COMMON/source/roleConf.h](../../../COMMON/source/roleConf.h) is true.
- Roles are instantiated at startup if their ROLE.* parameter is enabled.
- Each role inherits RoleBase and implements subscribe() and start().
- Hardware resources are acquired via boardResource.tryAcquire(...).

Source reference: [roles.readme.txt](../../../roles.readme.txt) and
[COMMON/source/](../../../COMMON/source/) (files named *Role*).

## Roles (summary)

### ServoRole (ROLE.servo.pwm, ROLE.servo.smart)
Receives uavcan.equipment.actuator.ArrayCommand and routes to PWM or smart servo
backend.

PWM params:
- role.servo.pwm.ch1-4.frequency
- role.servo.pwm.ch1-4.shot125
- role.servo.pwm.ch5-7.frequency
- role.servo.pwm.ch5-7.shot125
- role.servo.pwm.map_index1
- role.servo.pwm.channel_mask
  Bit mapping: bit0=PA08, bit1=PA09, bit2=PA10, bit3=PA11, bit4=PB04, bit5=PA04, bit6=PB07.

Smart servo params:
- role.servo.smart.map_index1
- role.servo.smart.num_servos
- role.servo.smart.status_frequency

Outputs:
- uavcan.equipment.actuator.Status (smart servo status only)

Wiring:
- PWM CH1..CH4 on TIM1 (PA08..PA11)
- PWM CH5..CH7 on TIM3 (PB04, PA04, PB07)
- Smart servos use UART (USART2 on MicroCAN)

Resource notes:
- Enabling any of CH5..CH7 reserves TIM3 for ServoPWM.
- CH5 on PB04 conflicts with USART2 RX (`UART_RX`).
- CH6 on PA04 conflicts with SPI peripheral chip select (`SPI_PERIPH_CS`).
- CH7 on PB07 conflicts with I2C1 SDA and with roles already documented on TIM3_CH4
  (LED strip, voltmeter).
- If only CH1..CH4 are enabled, ServoPWM stays on TIM1 and does not reserve TIM3.

### EscDshot (ROLE.esc.dshot)
Receives uavcan.equipment.esc.RawCommand and drives DShot on TIM1 CH1..CH4.

Params:
- role.esc.dshot.map_index1
- role.esc.dshot.channel_mask
- role.esc.dshot.cmd_rate (ChibiOS ticks)
- role.esc.dshot.rpm_freq_div (0 disables telemetry)

Telemetry:
- uavcan.equipment.esc.Status if bidirectional DShot is enabled.

Wiring:
- TIM1 CH1..CH4 on PA08..PA11 (MicroCAN)

### SBUS RC (ROLE.sbus)
Reads SBUS on UART and publishes dronecan.sensors.rc.RCInput.

Params:
- role.sbus.channel_mask
- role.sbus.id
- role.sbus.debug_uart_ttl (true: non-inverted TTL debug input, false: normal SBUS inversion)

Wiring:
- SBUS on USART2 RX (PB04) on MicroCAN

### SerialStream (ROLE.tunnel.serial)
UART <-> uavcan.tunnel.Broadcast bridge.

Params:
- role.tunnel.serial.protocol
- bus.serial.baudrate

Wiring:
- USART2 TX/RX on PB03/PB04 (MicroCAN)

### GpsUBX (ROLE.gnss.ubx)
Decodes UBX from UART and publishes:
- uavcan.equipment.gnss.Fix2 (NAV-PVT)
- uavcan.equipment.gnss.Auxiliary (DOP/SAT)

Params:
- bus.serial.baudrate

Notes:
- `bus.serial.baudrate > 0`: fixed UART baudrate.
- `bus.serial.baudrate = 0`: GNSS UBX auto-baud probing on `57600`, `115200`, `230400`.
- Detect baud, then configure GPS while keeping that detected baud.

Wiring:
- USART2 TX/RX on PB03/PB04 (MicroCAN)

### QMC5883 Magnetometer (ROLE.i2c.magnetometer.q5883)
Publishes uavcan.equipment.ahrs.MagneticFieldStrength2.

Params:
- role.i2c.magnetometer.q5883.range (2 or 8 gauss)
- role.i2c.magnetometer.q5883.rot_deg (0/90/180/270)
- role.i2c.magnetometer.q5883.sensor_id

Wiring:
- I2C1 on PA15 (SCL) + PB07 (SDA)

### MPL3115A2 Barometer (ROLE.i2c.barometer.mpl3115a2)
Publishes uavcan.equipment.air_data.StaticPressure and StaticTemperature.

Wiring:
- I2C1 on PA15 (SCL) + PB07 (SDA)

### HealthSurvey (ROLE.health.survey)
Publishes board health:
- uavcan.equipment.device.Temperature
- uavcan.equipment.power.CircuitStatus (battery + 3.3V)

### LED Strip (ROLE.led2812)
Receives uavcan.equipment.indication.LightsCommand to drive WS2812 strip.

Params:
- role.led2812.led_number (1..8)

Wiring:
- TIM3_CH4 on PB07 (shared with voltmeter)

### Voltmeter (ROLE.voltmeter)
Displays battery status on WS2812 LED strip. Can blank LEDs based on GPS speed.

Params:
- role.voltmeter.cells
- role.voltmeter.brightness
- role.voltmeter.gps_speed_off_mps

Wiring:
- TIM3_CH4 on PB07 (shared with LED strip)

### TemplateRole (ROLE.template)
Minimal example role for developers. Subscribes to uavcan.protocol.NodeStatus and
optionally logs every N messages.

Params:
- role.template.log_every (0 disables logging)

### IMAV beacon (ROLE.imav.beacon)

Detects the sound and red flashes of the IMAV 2026 mannequin beacon. Ground
height measurement with a VL53L4CX is optional and disabled by default.

Params:

- `role.imav.audio.band_low_hz` (2000..2600 Hz, default 2000; reboot after
  changing it)
- `role.imav.audio.continuous_snr` (5 Hz SNR updates during sustained alarms,
  default false for MotionSCOUT). Save and reboot after changing it.
- `role.imav.light.i2c_address` (0x44..0x47)
- `role.imav.light.beginning_pattern` (recognize the startup pattern in
  addition to the steady pattern; default false, reboot after changing it)
- `role.imav.light.adaptive_pattern` (default false): keep the original
  spectral detector and add the video's triplets/slow flashes in parallel.
  Regular timings and the startup toggle retain their effect; save and reboot.
  CREE stays separate and
  takes precedence. See [adaptive light](imav_adaptive_light.md).
- `role.imav.light.cree_test` (CREE headlamp bench profile, 8 Hz and about
  50% duty, white or red-filtered; default false). Overrides startup detection
  and the pulse timings below while enabled; save and reboot after changing
  it. See [CREE tests](cree_test.md).
- `role.imav.light.high_ms` (50..200, default 100),
  `role.imav.light.steady_low_ms` (150..400, default 233) and
  `role.imav.light.beginning_low_ms` (250..600, default 400): pulse timings
  used by the temporal and harmonic filters; reboot after changing them
- `role.imav.time_of_flight` (enable the optional VL53L4CX, default false)
- `role.imav.tof.period_ms` (100..1000 ms, default 200 ms when enabled)
- `role.imav.debug.publish.optional` (add 5 Hz derived tuning and data-ready
  optical samples at up to about 139 Hz to the mandatory navigation output,
  default false and applied live)

Outputs:

- `snr` and `lit` use `uavcan.protocol.debug.KeyValue`. `snr` is sent at the
  end of each recognized audio burst. With `continuous_snr` enabled, a
  sustained sound also publishes the peak of each 200 ms window. The final
  partial window is sent when the sound ends. `lit` is sent per optical flash at its
  DFT-estimated falling edge in spectral modes or its observed falling edge
  when a new video motif is acquired. A zero marks loss when neither path
  recognizes a motif, then repeats at 1 Hz.
- When `role.imav.debug.publish.optional` is true, `a0`, `p0`, `sdb`, `aud`,
  `frq` and `cad` provide the accompanying audio tuning measurements at 5 Hz.
  Light tuning at 5 Hz adds red ratio `lrr`, relative red AC `lac`,
  instantaneous score `lis`, finite-window frequency `lhz`, coherence `lcs`,
  fast-path score `lfs`, relative periodic strength `lps`, lock count `lpc`, saturation count
  `lsa`, read-error count
  `ler` and sample-gap count `lgp`, high/low durations inferred from H2/H1
  `lon/lof`, harmonic-shape score `lts` and
  selected pattern `lpt` (`0` none, `1` startup, `2` steady, `3` CREE test,
  `4` adaptive). While `lpt=4`, `lhz` is the whole-cycle frequency,
  `lon/lof` are observed durations, `lcs/lts` describe timing consistency and
  `lps` is the learned score. `lpn` gives flashes per learned cycle (1 or 3;
  zero without an adaptive lock).
  Each data-ready optical
  sample adds raw `lrd/lgn/lbl/lwh`, overload `lov`, sample counter `lct` and
  modulo-2^24 microsecond timestamp `ltu`.
  Optional ToF also adds `rng` and `rsg`.

Wiring and resources:

- one microphone: PA4 / ADC2_IN17
- 23.9977 kHz trigger: TIM6
- OPT4060: shared I2C1 on PA15/PB07, address 0x44 by default
- OPT4060 active-low data ready: PA8 / EXTI8, former SRV1 signal
- optional VL53L4CX: shared I2C1 on PA15/PB07, address 0x29
- ADC1 remains dedicated to continuous voltage and core-temperature monitoring
- PA2/PA3 retain the complete debug console
- PA4 is unavailable to external SPI and TIM3_CH2 while IMAV is active

The role stores one 1024-sample circular DMA buffer. It computes Hann/Goertzel
spectral scores and the complete 2.0--3.0 kHz-band/global-energy ratio in dB
(`sdb`). A coherent pair of adjacent blocks, checked for score and dominant
frequency continuity, can detect either prealarm or full alarm. Broadband
energy rises without prominence over the reference bands are rejected. The
measured 2/3 Hz burst cadence is diagnostic and does not gate audio validity.

The independent optical detector uses a finite one-second DFT window, with
five frequencies spaced by 0.1 Hz around each configured fundamental and
their second harmonics. Competition mode scores red contrast, periodic
coherence, H2/H1 magnitude and harmonic phase against the MotionSCOUT pulse
timings. CREE test mode instead scores mean RGB intensity at 7.8--8.2 Hz,
accepts white or red-filtered light, and checks H2/H1 magnitude without its
phase (H2 nearly vanishes at 50% duty). Detection enters at a score of 0.55
and exits at 0.30; saturated samples and long sample gaps reset the window.
The sensor emits a 1 us interrupt after each complete RGBW group. The optical
thread waits synchronously on PA8 and reads the group over I2C after the edge;
a 25 ms timeout prints a warning on the serial shell and performs a fallback
read. The result CRC covers mantissa, exponent and sample counter;
invalid groups are rejected. Register 0x0C is read only at exponent 6 or at a
maximum mantissa, avoiding a second I2C transaction under nominal light. DFT
time constants are derived from sample timestamps, so auto-ranging, timeouts
and the nominal 7.2 ms group interval do not change the integration time.
When
`role.imav.time_of_flight` is true, OPT4060 acquisition is stopped during each
VL53L4CX one-shot so the 940 nm emitter cannot pollute a light sample, and
ground range is published as `uavcan.equipment.range_sensor.Measurement`.

The role, its 2652-byte DMA audio state, its 10816-byte sensor context and both
thread working areas are allocated only when the runtime role is enabled.
Current thresholds and measurements must still be calibrated with the real
beacon and the drone motors running.

See [docs/software/adding_roles.md](../adding_roles.md) for the full new role checklist.
See [IMAV/sensors.md](../../../IMAV/sensors.md) for the detailed implementation
and [IMAV/sensors_electronic.md](../../../IMAV/sensors_electronic.md) for the
sensor-board discussion.
