# Flexiv Robot Device
First connect ethernet via `General` port with workstation.
Download [integration package](https://fcs.flexiv.com/downloadService/downloadIntegrationPackage).
Install Flexiv Elements by `setup.sh`, and run by `run.sh`.
Update firmware via Flexiv Elements, password as `flexiv`. You need to install `sudo apt install pip3` and `pip3 install lxml,pathlib`.
Install RDK license.
Set robot `User 1` port as `192.168.2.100` and `255.255.255.0`, and workstation net as `192.168.2.101` and `255.255.255.0`.
Connect ethernet via `User 1` port with workstation.
Open Flexiv Elements, enable remote mode in `Settings -> Remote Mode -> Ethernet`.
Install RDK by `pip install flexivrdk`. Check [version compatibility](https://www.flexiv.com/software/rdk/manual/robot_software_compatibility.html).

## Usage

Use `Rizon` when this process should own robot control. It enables the robot,
switches mode, switches tool, and can send motion/gripper commands.

```python
from r3kit.devices.robot.flexiv import Rizon

robot = Rizon(id="Rizon4s-063586", gripper=False, tool_name="Flange")
pose = robot.tcp_read()
```

Use `RizonStateReader` when another process or Flexiv Elements already owns
control and this process only needs robot state. It does not enable the robot,
switch mode, switch tool, initialize gripper, or stop the robot on exit.

```python
from r3kit.devices.robot.flexiv import RizonStateReader

reader = RizonStateReader(id="Rizon4s-063586")
pose = reader.tcp_read()
joints = reader.joint_read()
```

Use TDK wrappers for teleoperation sessions. Keep these separate from
`RizonStateReader` because TDK owns teleoperation control while state readers are
read-only observers.

```python
from r3kit.devices.robot.flexiv import CartesianTeleopLAN

teleop = CartesianTeleopLAN([("Rizon4s-leader", "Rizon4s-follower")])
teleop.start()
teleop.activate(True)
states = teleop.robot_states()
teleop.stop()
```

## Coordinate
* base: (x=out, y=right, z=up)
* tcp: (x=right, y=out, z=down)
