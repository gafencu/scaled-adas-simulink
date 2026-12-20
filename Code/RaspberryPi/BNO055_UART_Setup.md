# BNO055 over the Raspberry Pi GPIO UART (alternative to software I2C)

Not used in the final configuration (see `BNO055_Fix_ClockStretch.md`).


## 1. Enable the PL011 UART (Ubuntu)

`/boot/firmware/config.txt`:

```
enable_uart=1
dtoverlay=disable-bt
```

Remove `console=serial0,115200` / `console=ttyAMA0,...` from `/boot/firmware/cmdline.txt`, then:

```bash
sudo systemctl disable --now serial-getty@ttyAMA0.service
sudo systemctl disable --now serial-getty@ttyS0.service
sudo systemctl disable --now hciuart.service
sudo usermod -a -G dialout $USER
sudo reboot
ls -l /dev/serial0 /dev/ttyAMA0      # serial0 -> ttyAMA0
```

`ttyS0` (mini-UART) drifts with CPU load; use the PL011 (`ttyAMA0`).

## 2. Test without ROS

```bash
python3 bno055_uart_test.py /dev/serial0     # expects CHIP_ID 0xA0
```

## 3. ROS 2 driver (flynneva/bno055)

```yaml
bno055:
  ros__parameters:
    connection_type: "uart"
    uart_port: "/dev/serial0"
    uart_baudrate: 115200
    uart_timeout: 0.1
```

```bash
ros2 topic hz /bno055/imu
```
