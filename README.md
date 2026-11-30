# WHEELY

A two-wheeled self-balancing robot with legs, built on the open-source
[2Will](https://github.com/colepuls/2Will) design (ESP32, BNO055 IMU, TB6612 motor driver,
two hobby servos for the legs). This repo holds the WHEELY firmware and its checkpoints.

The balance control is the stock 2Will pitch PID. Everything else here is added around it.

## Modes (type the number in the Serial Monitor, 115200)

| Key | Mode | What it does |
|---|---|---|
| 1 | CHECK | Test the IMU, motors and servos one at a time |
| 2 | BALANCE | Balance in place |
| 3 | DRIVE | Balance and drive (keyboard or Xbox controller) |
| 4 | WIFI | Balance and drive from a web page on the `WHEELY` WiFi (http://192.168.4.1) |

`q` or `ESC` goes back to the menu.

## Live keys while balancing

- `c` / BOOT button: stand or crouch
- `+` / `-`: balance target
- `u` `j` / `i` `k` / `o` `l`: kp / ki / kd
- `]` / `[`: stand taller / shorter
- `v`: show current values
- `w` `s` `a` `d`: drive (DRIVE mode, hold the key)

The WiFi page has the same controls: joystick, stand/crouch, target, kp/ki/kd and stand height.

## Build

PlatformIO. Upload over USB with the `esp32dev` environment (the default).
The `wheely_ota` environment uploads over WiFi (robot in mode 4, laptop on `WHEELY`).

Change the WiFi and OTA passwords in `src/main.cpp` before sharing a robot.

## Checkpoints

`checkpoints/` holds known-good versions of `main.cpp` with a short note on each.

## Status

- Balances; WiFi control and live tuning work.
- Not done yet: reading the wheel encoders (the rev2 board has encoder connectors J8 and J9) and a wheel-speed loop for driving.

## License

MIT, same as 2Will. See `LICENSE` (copyright Cole Puls for the original 2Will design).
