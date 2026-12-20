# BNO055 on software I2C (fix for `OSError 121`)

Board: GY-BNO055 

The BNO055 stretches the I2C clock, which the Raspberry Pi hardware I2C controller does not handle reliably (intermittent errno 121, device drops off the bus). The `i2c-gpio` software bus handles clock stretching correctly. This is the configuration used on the vehicle.

## 1. Wiring

| GY-BNO055 | Raspberry Pi        | Note             |
|-----------|---------------------|------------------|
| VIN       | 3.3 V (pin 1 or 17) |                  |
| GND       | GND (pin 6)         | common ground    |
| SDA/Tx    | GPIO23, pin 16      | software-I2C SDA |
| SCL/Rx    | GPIO24, pin 18      | software-I2C SCL |
| ADD       | GND or open         | address 0x28     |

The board has on-board pull-ups.

## 2. Overlay

Append to `/boot/firmware/config.txt` (`/boot/config.txt` on older images):

```
dtoverlay=i2c-gpio,i2c_gpio_sda=23,i2c_gpio_scl=24,i2c_gpio_delay_us=5,bus=3
```

This creates `/dev/i2c-3` (a few tens of kHz; increase the delay to 10 if errors persist). Reboot.

## 3. Check the bus

```bash
sudo apt install -y i2c-tools
i2cdetect -y 3        # device at 0x28, is stable over repeated runs
```

## 4. ROS 2 driver (flynneva/bno055)

```yaml
bno055:
  ros__parameters:
    connection_type: "i2c"
    i2c_bus: 3
    i2c_addr: 0x28
```

Start the driver with a delay after boot since the chip needs time to start.

## 5. Verify

```bash
ros2 launch bno055 bno055.launch.py
ros2 topic hz /bno055/imu
ros2 topic echo /bno055/imu
```

