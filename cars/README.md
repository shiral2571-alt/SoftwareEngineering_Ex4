# cars/

One calibration file per car, named after the car's WiFi network (unique per car), e.g.
`WL_FPV_CAR_64899719.toml`. Every car is a little different: camera angle, motor, steering per side.

```toml
[car]
camera_horizon = 0.595   # calibrate_camera.py --write
camera_focal = 0.46
throttle_min = 0x8E      # check_car.py --throttle-test --write
throttle_full = 0xAE
steer_strength_left = 0.5   # by hand: left circle twice as big as the right one
```

- Created and updated by `calibrate_camera.py --write` and `check_car.py --throttle-test --write`;
  `steer_strength_left/right` are added by hand (README, "The real car").
- Loaded automatically by `run_car.py`, `check_car.py` and `run_web.py --car` for the car whose WiFi
  the laptop is connected to (`--car NAME` / `--car-name NAME` to choose another).
- Commit these files: then both teammates have every car that was calibrated once.
