# Octopus101

This page was written by a human.

All code in this project was produced with local AI open models, but with expert human guidance.

Cheap ESP32 brains for So101 robotic arms Bluetooth/Wifi controller

Toy for Xmas. Good example of product for cheap home robotics.

If you DIY ~150€ per (arm + box + powersupply + controller)
If you buy it off the shelf ~300€ per (arm + box + powersupply + controller)

Disclaimer : Even though all components are off the shelf and plug and play, this is a DIY project use at your own risks (See safety section). This product has not been tested for commercialization. The soft is local AI slop (so it's bad and we offer no guarantee of any sorts, what works in one version may suddenly stop working in a next version, or open gap security or safety wise).

What is recommended is that you use a state of the art model you trust to customize it for your need. This repository can be used as a starting template.

The robot arms are crap, but it's good crap.

It has backlash and it is fragile but it is quite precise.

You can link two arms with a wifi tunnel so that one arm follow the other. You can record one video sequence. Or a sequence of pose.

It features multiple drive modes :<br>
	-Either drive each of the 6 axis with a corresponding controller axis<br>
	-Inverse kinematic control xyz45 to easily decouple the movement between position and orientation and follow a cartesian grid<br>
	-Inverse kinematic control thetaRz45 to follow a polar grid<br>
There are no cameras. You can drive the robot arm with some PS3 controller (or other bluetooth controller).

If you want to drive the robot Arm with an AI you can add some external camera or wrist camera and expose the wifi interface to a LLM for driving. There are some minimal starting template in robotarmAgent where you can experiment for advanced AI usage with either a harness, or a bridge and have a custom harness be developed automatically by an agent inside a VM or in the cloud using a Recursive Self Improvement process. You probably need some LLM which has received some robotics fine tuning. (Note that the minimal robotBridge.py currently doesn't use any encryption). 

Alternatively you can use an App on the phone and the phone camera. (Not developed yet and it may require either multiple wifi interface or welcoming your arm in your local wifi network)
 
# Pictures :

Each arm must have its own computer box

See Pictures folder in this repo (for more picture of the computer boxes and assembly (additional photos will later be in https://github.com/GistNoesis/Octopus101BigFiles  ) )

![Computer box](Pictures/my_photo-151.png)

![Inside the box](Pictures/my_photo-157.png)


# Video :

See Youtube demonstration. 

[![Octopus101 demo](https://img.youtube.com/vi/H9une_cbplI/hqdefault.jpg)](https://www.youtube.com/watch?v=H9une_cbplI)

If the above thumbnail doesn't show-up properly here is the direct link :
https://www.youtube.com/watch?v=H9une_cbplI


# BOM :

Each arm needs its computer box.

So101 arm = 6x STS3215-C018 servos  ~100€ <br>
PLA+     ~20€ <br>
1x feetech urt-2 ~7€ <br>
1x ESP32 WRoom DevKit v1 ~7€ <br>
2x fuse box. <br>
1x less than 6A fuse (NOT TESTED for how hot things could get when we really draw this current) <br>
1x 0.2A fuse (NOT TESTED for how hot things could get when we really draw this current) <br>
1x emergency stop button <br>
1x 12V dc 10A rated barrel jack 5.5mm x 2.5mm  (the 2.1mm are not able to safely carry 10A) <br>
1x 5V DC-DC buck converter ~3€ <br>
1x power supply 12V 10A ~20€ <br>
6x female-female 15cm dupont wire <br>
2x Wago connectors 3 <br>
1x (optionnal 45cm sleeve (consider heat dissipation and non-flammable) )  ~5€ <br>
4x brass inserts <br>
4x m3 screws <br>
1x 50mm C-Clamp <br>

Having an extra feetech urt-2 is always good if you want to connect the arm directly to the computer for the calibration procedure, otherwise you should calibrate your arm before assembling it, or write custom code.

It's also good to have extra servo on hand because they are made of small parts and even though they have metal gears the gear axles are only supported by nylon and can break if excessive force is applied. The upside is if you break them you may give them a second life by removing the gears and use them as an input-only leader arm.  

You only need a soldering iron to attach to the buck converter. You can probably find some Universal Battery Eliminator Circuit (UBEC) with already attached wires if you want to avoid the soldering iron.


# State of home robotics : 

Home robotics and DIY community is being killed actively by legislators in Europe by the small package tax. The extra 5€ import tax per line of item sums up quickly. There is also the whole packaging tax mess when you sell products.

Similarly tech-giant organized RAM-Pocalypse forced the design : we only use 512Ko ram and 1.2MB flash a few years ago this would have used something like a raspberry pi or a pi-zero but keeping prices low mean using a microcontroller instead of a computer (or a board which has both with one for real time operations and the other for normal os functions)

Little Timmy can't have a computer for Christmas so a 240Mhz robot arm will have to do more than one hundred times what's needed to go to the moon and back

The alternative for this so101 robot is using neural network policies but they need local computers but are able to provide dynamic behavior. Here we are aiming for a more robotic looking control where we stream back and forth actions to the cloud, things like catching ball in the air will probably be hard to do, but things like pick and place or folding clothes can probably be done today with current hardware using frontier lab model.

Hopefully some of the open source model catch up and we will be able to share the strong home computer with the arm which is currently working.

For the cameras we can leverage the existing camera monitoring system to have the home agent drive the robot. But you probably need multiple fixed cameras. A wide angle wireless camera on the wrist can eventually be powered from the 12V rail that are servo use. Or use a standard wide angle usb camera with a mini pc and a usb hub (keep the wires organized)

Of course there are all the advantages of local processing to privacy if you have a local server but  building dataset will probably benefit the cloud provider here.

# About inverse kinematic : 
The point we control is a simplified special point : the projection of the fixed jaw tip on the last rotation axis. This allows to have closed formulas. But this mean that when we rotate the object around this point. 

We have also developed (but don't use (see flags) ) some more general inverse kinematic control where we control the fixed jaw tip. This make the problem much more complex and we have to resort to an iterative method : levemberg marquardt. As this is a local method, one way to globalize it is to start from a starting point close to the solution. So one way to solve it globally is to have a table of starting position and associated solution : Inverting the forward kinematic with a table and finishing it up with Levemberg marquardt. This table use a lot of RAM so we rather use the simplified version. But this more generic version would allow to turn around the center of gravity of an object hold in the gripper or pointing a camera like chicken-head stabilization. You can see more in testSuiteReports/ik and testSuiteReports/ik_nbhd The more recent esp32-S3 board have hardware cpu ops (simd) which can make this sort of numerical work 10x faster if you optimize for it. (But the esp32-S3 bluetooth is less compatible with older remote controller)

# About the test suite :

https://gistnoesis.github.io/Octopus101BigFiles/testSuiteReports/ds_shipped/dataset.html

https://gistnoesis.github.io/Octopus101BigFiles/testSuiteReports/ik/ik_plot.html

https://gistnoesis.github.io/Octopus101BigFiles/testSuiteReports/ik_nbhd/ik_plot.html


The test suite is not released as it is a total mess with lots of dependencies and experiments. But it has produced a few reports that can be shared or used to express intent of what is expected of a test suite to ask AI to build.

Numerical calculations were checked from python reference algorithm to AI hand-rolled which could run on an esp32 to match exactly and precision loss from double to float was quantified automatically.

There is also in testSuiteReports some example of the reports produced by the agents to test the behavior of the controller in a virtual mujoco environment.
The sim to real gap has not yet been closed, but tools for doing so are there.
We are using a mujoco model which doesn't consider backlash. But we could use more advanced model which considers it like they do in the microduck project, by adding some range limited free joint for each axis to model the gear train behavior. 

The trajectory produced can be use to test virtually the advanced control policies.

 There is the serialLogger which allows to collect data over usb from multiple boards to be used for debugging. 

# About the controllers :
The Sony original PS3 controller are really great for this project because they have 6 analog axis (sixaxis) (the action buttons are also analogic). Unfortunately they are no longer produced. Security wise they are also really bad because the pairing protocol is custom and has known weaknesses. The analog values given by the controller varies smoothly over a wide range. They should be paired using sixaxispair to write the Bluetooth address of the box (which is reported on boot on the usb, or by scanning your Bluetooth environment)

The PS3 clone controllers you find in the store are mostly Chinese crap which are generic "Pro Controller" that don't have analog on L1/L2 R1/R2, and the analog joysticks analog values are really poor. They also don't respect the correct Sony protocol. Which means to connect properly you will probably need to pair them with the board which used bluepad32 by pressing a combination like home + R2 to put them in the mode where led 2 and led 3 blink simultaneously. They are probably not as outdated security wise. Pairing doesn't work as good. They are 17€ each and are only good for teaching young kids that never had any controller what a bad controller is.

PS4 controller have been tested and work fine. They only lack analog L1, and analog R1 which have been mapped to the lifting z, and opening the gripper which are the less important axis. These missing analog command can be compensated by pressing and releasing multiple time rapidly for finer control. Pairing works fine.

PS5 controller will probably work fine but they also lack analog L1 and analog R1 but you may implement force feedback but it's not implemented yet (I don't own ps5 controllers There was some 54€ promo on sony website this Xmas, but are usually around 80€) They are almost certainly of good quality.

Alternatively you can use the wifi tunnel and drive the arm with another arm or a leader arm. This is the most intuitive and precise way of doing it.

The controllers also constrain us on the bluetooth technology to use for the esp32. AFAIK We can't use the more recent esp32 s3 which has bluetooth low energy, with controllers (like the PS5 one) which use bluetooth classic.

# About the wifi tunnel

There is only a single radio on the esp32, so you can't really use Bluetooth and wifi at the same time. You can but there is some jitter and latency. If you turn off the remote when there is a wifi tunnel operational, the Bluetooth is deactivated and wifi power saving mode is deactivated and you get high performance with low jitter. Typically 10ms or 20ms. Where as in low performance you can get occasional 300ms gaps. 

The frequency of the message are 100hz.

The tunnel use UDP without retry or acks, and occasional keep alive messages are exchanges to detect the state of the connection. Advanced algorithms have not been used to better handle noisy communication channel.


# About Safety :

DISCLAIMER USE at your own risks

They can pinch and hurt but it shouldn't be too severe (keep pets, babies and fragile objects outside the range of the robot).

You can reduce the factory default torque of the servos during calibration using the "RobotArm" program. But this is only software protection.

FIRE hazard (DISCLAIMER monitor at all time and use at your own risks) :

You should use fuses : less than 6A ((NOT TESTED for how hot things could get when we really draw this current) for the high power side which drive the urt-2 connect rated whose connectors are rated for 6A , and 0.2A or smaller for the DC-DC converter and use wires which can handle 0.5A for the 5V side. 

Using lower Amp rated fuse make the arm safer (aka reduce the risk of fire), but increase the risk of tripping them during peak loads. Depending on the wire diameters and isolation material of your specific servo actuators (whether they use silicon or pvc) or changed materials to reduce cost in a future version are things you should keep track and test. 

If you trip the fuse while carrying a fragile object like a glass, if will result in arm falling down and most likely break the fragile object.

Wires may also accidentally get pinched, or disconnected by the robot itself, which means in the worst cases it may create some hot point. 

Temperatures may also ramp up slowly before reaching thermal equilibrium specially if you prevent heat dissipation by using some sleeves, so appropriate testing should verify that we have indeed reached equilibrium and that temperature is still not creeping up.

All the servos in the So101 are daisy chained, this means that the initial wire must be able to carry all the current without catching fire. But also the servo connector should be able to carry all the current (I think it's only rated 3A, but the servo board have some temperature monitoring going on) See with the makers of the So101 directly if you encounter this daisy chaining power distribution problem.

The power supply is 12V 10A so safety measures inside the power supply won't trip.

The servos can sink a few Amps each so if we were to use all them simultaneously at max power they would draw enough to make the fuse trip. But in normal usage I never tripped them from power draw.

Screwing wires to the terminal can create some short circuit if the wire have multiples threads and they are not screwed properly. You can use ferrules and crimp tools to have clean connection to the screw terminal.


Always know where the emergency button is and how to reach it.

Always monitor the robot

# About security : 

CHANGE THE DEFAULT WIFI PASSWORD in esp32robot/configuration.h (it will fail to compile if you don't pick one :) )

Connect to the wifi interface to configure the allow_list for the Bluetooth interface

It is designed to use a distinct wifi network. The code was written  by AI and not audited deeply so don't invite potential malware on your wifi network. Use the air gap.

This has a wifi interface where you can set an allow list for the Bluetooth devices.

Don't put your wifi network and password. Pick anyone you want but have all the arms that needs to communicate on the same network.

Use an external wifi dongle if you want to be able to communicate to your internet and to the robot arms simultaneously. Otherwise if this is just punctual configuration you can disconnect your current wifi network and connect to the wifi network of the arms.

An attacker which gain control of the esp32 chip can brick the robot quite trivially by writing many times to the limited write cycles location in the servos, or the esp32.

An attacker which gain control can probably have the servos draw current and overheat the servos, but they should not take fire. The wires should not take fire thanks to the fuses. 


I have tried to minimize the dependencies :
ESP32  also have binary blobs and the toolchain to compile it is >5GB. 

I depend on the esp32 stack
I rely on bluepad32 which is an unofficial esp32 stack with a bluetooth stack added (This dependency can be removed if we don't use bluetooth controllers)

I also depend on SCServo (but I have snapshotted the source)

I don't depend on huggingface library (the makers of So101

I depend on Qt6 for the UI tools

I have encountered multiple crash in the Bluetooth stack. It may be problematic because the esp32 can be updated over the air if some buffer overflow allows you to jump to the low level over the air update functions. One solution to protect against these is to use esp32 provided code signing functionality to only allow a signed firmware so that an attacker can't update to a rogue firmware (but they are past the scope of this project)

Robotics at home opens the whole can of worms of physical attacks, which are somewhat mitigated by having the arm anchored in place.

ESP32 internal modem can be used to contact cellular network so they can be a breach in an air gap. They also can exchange ESP-NOW messages with other ESP32.

# About how it was built :

Single RTX 4090
Qwen 3.8 27B 3.8 bit quant with llama.cpp (~100tok/s)
Qwen 4 35BA3B with llama.cpp IQ3 (~150tok/s) and seppia (given that it was originally built by Claude, we can wonder if has it been sabotaged ???, I have not investigated it but it seems to works great and fast)  IQ4_XS quant (~400 tok/s)
Single pi agent inside a virtual machine which can compile but not test.

Human meat proxy to compile and flash arduino to the real boards and test on real hardware and pressing on the cheap Chinese clones remote. 

Collecting the serial messages from the board and passing them back to the agent.

Providing guidance and encouragement, and bullshitting detection. 
Was impressed by the capacity of the agent to patch bluepad32 library in-place to be able to provide the analog L1 and analog R1 button for the original PS3 controller which was being dropped by the library.

I couldn't get the Bluetooth restarting behavior working correctly. I think it has worked at some point but it then lost it and couldn't get it working again. 


### How to build : 

start by compiling SCServo_Linux (snapshot from github main 2026-12-21) : 

cd SCServo_Linux 
mkdir build
cd build
cmake ..
make

ProgramEprom (used to assign ids to servos) build with :
cd ProgramEprom
mkdir build
cd build 
cmake ..
make

Install Qt6 (~300MB ) with  :
sudo apt-get install qt6-base-dev

## RobotArm (used to set the zeros of the servos and configure the joint ranges and torques limits) build with (Require Qt6):
cd RobotArm
mkdir build
cd build
cmake ..
make

## RobotArmTeleop 
(optionnal only used if you have 2 arms and want to see teleop performance with a usb tunnel)
build with (Require Qt6):
cd RobotArmTeleop
mkdir build
cd build
cmake ..
make


## esp32robot (What is flashed to the esp32)
use either arduino-cli + pyserial or arduinoIDE :

The board to select is uPesy ESP32 Wroom DevKit -esp32_bluepad32 

It becomes available after file : Preferences : Additional boards manager URLS:
https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json

Then install esp32_bluepad32 by Ricardo Quesada 4.1.0 (~10 GB for the

Install arduino library SCServo by FT&WS 1.0.2 copy also provided in this folder

Configure the default wifi network name, password and channel in esp32robot/configuration.h

compile and flash :
Make sure Erase All Flash before sketch upload :"Disabled"  (This is to make sure saved remotes are not erased and forgotten when flashing the software

Partition Scheme : "Default 4MB with spiffs 1.2MB / 1.5MB SPIFFS" (this is good to enforce small app size so that if we later want to add over the air firmware update we can have the next version of the firmware stored in the SPIF file system) 


## Calibration

The zero position is given by the mujoco Model reference. In the mujocoModel there is a picture of what the zero position look like. 

Once the zero is set, you can set the joints limits, and torque limits.

The ground floor has been set as a virtual limit. And a half sphere to prevent the robot to overextend. 

The robot knows its end effector position. But because we don't have enough ram we can't run the self collision check to prevent self collision. Similarly there is no collision map defined even though a small voxel occupancy grid could be stored on the esp32.

To prevent the robot from exerting too much force (and hopefully increase the lifetime of the actuators), we enforce the commanded position to be inside a sphere centered around the current position, This makes the robot have lower joint acceleration but this also make the robot less precise in fast inverse kinematic response (aka it has more trouble holding position when you change orientation), you can control this sphere radius in the source code to trade-off precision for "max joint force"

## Packaging 

For one arm everything can be tightly folded in a cardboard box of size 320mm x 250mm x 125mm (height). 
If you need to ship it you probably need to add some extra layer of protection.

