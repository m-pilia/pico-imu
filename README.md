# pico-imu

This project allows to test an MPU6050 IMU breakdout board (GY-521) as an external Linux USB HID
Sensor hub, using a RP2350 microcontroller to read the sensor and expose it via USB.

## Wiring

See [`docs/diagrams/wiring.tex`](docs/diagrams/wiring.tex).

![docs/diagrams/wiring.png](docs/diagrams/wiring.png)

## Build

```sh
bazelisk build --config=rp2350 //src:pico_imu_firmware

# Unit tests
bazelisk test //...
```

## Use

The device enumerates as `1209:0001 m-pilia pico-imu`.

The onboard LED blinks at 1 Hz when the sensor is working and at 5 Hz when it
is not responding.

## License

[MIT](LICENSE).
