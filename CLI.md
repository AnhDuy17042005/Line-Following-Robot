# LineRobot Commands

## List ports and read UART

```bash
python3 -m serial.tools.list_ports -v
python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
```

## Build and flash the robot

```bash
cmake --preset robot && \
cmake --build --preset robot && \
st-flash --reset write build/robot/LineRobot.bin 0x08000000
```

## Build and flash test-sensor

```bash
cmake --preset test-sensor && \
cmake --build --preset test-sensor && \
st-flash --reset write build/test-sensor/LineRobot.bin 0x08000000
```

## Record a run and plot data

```bash
python3 Tools/record_run.py --port /dev/ttyUSB0 --duration 60
```
