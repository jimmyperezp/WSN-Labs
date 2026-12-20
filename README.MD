# Wireless Sensor Networks — Labs

<img src="https://github.com/HQarroum/awesome-iot/blob/master/iot-logo.png" alt="IoT" width="40" height="40"/> <img src="https://upload.wikimedia.org/wikipedia/commons/1/18/C_Programming_Language.svg" alt="C" width="40" height="40"/> <img src="https://upload.wikimedia.org/wikipedia/commons/9/9a/Visual_Studio_Code_1.35_icon.svg" alt="VS Code" width="40" height="40"/> <img src="https://upload.wikimedia.org/wikipedia/commons/3/35/Tux.svg" alt="Linux" width="40" height="40"/>

> Lab sessions of the **Wireless Sensor Networks** course (Máster en Electrónica Industrial, ETSII – UPM), developed with **Contiki-NG** on **Cookie** nodes.

<br>

### Index:

1. [About this repository](#about-this-repository)
2. [Repository structure](#repository-structure)
3. [Labs overview](#labs-overview)
4. [Lab 1 — Contiki and the Cooja simulator](#lab-1--contiki-and-the-cooja-simulator)
5. [Lab 2 — Command line, sensors and actuators](#lab-2--command-line-sensors-and-actuators)
6. [Lab 3 — UDP client-server over RPL](#lab-3--udp-client-server-over-rpl)
7. [Lab 4 — Border Router and MQTT](#lab-4--border-router-and-mqtt)
8. [Command frame format (Labs 2–4)](#command-frame-format-labs-24)
9. [Hardware and tools](#hardware-and-tools)
10. [How to run a lab](#how-to-run-a-lab)
11. [Final project](#final-project)
12. [Project status](#project-status)

<br><br>

### About this repository

This repository gathers the four lab sessions of the *Wireless Sensor Networks* course. Each lab folder contains the statement of the exercises, the guide of the session, the **report** that was delivered and the **source code** of every exercise.

Taken together, the labs build a complete sensor network step by step:

1. Simulating a network and understanding how RPL builds its routes (**Lab 1**).
2. Controlling the sensors and LEDs of a real Cookie node through commands (**Lab 2**).
3. Sending data and commands between Cookies over a wireless RPL network (**Lab 3**).
4. Taking the data out of the network to a PC and decoupling producers and consumers with MQTT (**Lab 4**).

<br><br>

### Repository structure

```
WSN-Labs/
├── LAB 1/                 # Contiki + Cooja simulator
│   ├── code/              # UDP sender and receiver (exercise 2)
│   ├── images/            # Screenshots and videos of the simulations
│   └── *.pdf              # Statement, guide and report
├── LAB 2/                 # Serial command line on a Cookie
│   ├── code/              # lab2_ex1.c, lab2_ex2.c
│   └── *.pdf
├── LAB 3/                 # UDP client-server over RPL
│   ├── code/              # One folder per exercise (client + server)
│   └── *.pdf
├── LAB 4/                 # RPL Border Router + MQTT
│   ├── code/              # Base examples and one folder per exercise
│   ├── images/            # Screenshots of the results
│   └── *.pdf
└── README.MD
```

<br><br>

### Labs overview

| Lab | Topic | Platform | Report |
|:---:|---|:---:|:---:|
| [Lab 1](/LAB%201) | Contiki processes, LEDs, UDP and RPL routing in simulation | Cooja | [PDF](/LAB%201/WSN%20Lab%201%20report.pdf) |
| [Lab 2](/LAB%202) | Serial command line to control sensors and LEDs, with periodic actions | Cookie | [PDF](/LAB%202/WSN%20-%20Lab%202%20report.pdf) |
| [Lab 3](/LAB%203) | UDP client-server communication over RPL: data and remote commands | 2 Cookies | [PDF](/LAB%203/Lab%203%20Report.pdf) |
| [Lab 4](/LAB%204) | RPL Border Router + MQTT (Mosquitto): publish data and receive commands | 2 Cookies + PC | [PDF](/LAB%204/Lab%204%20Report%20Jaime%20Perez.pdf) |

<br><br>

### Lab 1 — Contiki and the Cooja simulator

First contact with Contiki, using the **Cooja** network simulator.

- **Exercise 1:** two nodes exchange packets, and each node toggles a LED every time it receives one.
- **Exercise 2:** RPL-UDP network with 7 nodes (one receiver, six senders). Every 2 s, each sender sends a simulated temperature value (a random number in a realistic range) to the receiver. Moving the nodes in the simulation shows how RPL rebuilds the routes.

| File | Description |
|---|---|
| [`wsn_lab1_ex2_sender.c`](/LAB%201/code/wsn_lab1_ex2_sender.c) | Sender node: periodic simulated temperature |
| [`wsn_lab1_ex2_receiver.c`](/LAB%201/code/wsn_lab1_ex2_receiver.c) | Receiver node |
| [`images/`](/LAB%201/images) | Screenshots and videos of both exercises |

<br><br>

### Lab 2 — Command line, sensors and actuators

From simulation to a real **Cookie** node. The serial terminal is used as a command line to act on the node.

- **Exercise 1:** commands such as `LR`/`LG` (toggle the red/green LED) and `ST`/`SH` (measure temperature/humidity). A **coordinator** process decodes the frames and forwards them to the **sensors** and **LEDs** processes.
- **Exercise 2:** an optional period is added to the frame (`ST2` = measure every 2 s). Each periodic action has its own `etimer`; sending the command without period stops it.

| File | Description |
|---|---|
| [`lab2_ex1.c`](/LAB%202/code/lab2_ex1.c) | Actions on request |
| [`lab2_ex2.c`](/LAB%202/code/lab2_ex2.c) | Actions on request and periodic actions |

<br><br>

### Lab 3 — UDP client-server over RPL

Two Cookies communicate wirelessly through UDP over an **RPL** network (IPv6 / 6LoWPAN). The server is the RPL root.

- **Exercise 1:** the server answers every packet it receives, and the client shows the answer on its serial terminal.
- **Exercise 2:** the client periodically sends its temperature and humidity measurements to the server.
- **Exercise 3:** the commands of Lab 2 are typed in the server and sent to the client, which executes them (sensors and LEDs) and sends back the results.

| Exercise | Client | Server |
|:---:|---|---|
| 1 | [`client_ex1.c`](/LAB%203/code/exercise%201/client_ex1.c) | [`server_ex1.c`](/LAB%203/code/exercise%201/server_ex1.c) |
| 2 | [`client_ex2.c`](/LAB%203/code/exercise%202/client_ex2.c) | [`server_ex2.c`](/LAB%203/code/exercise%202/server_ex2.c) |
| 3 | [`client_ex3.c`](/LAB%203/code/exercise%203/client_ex3.c) | [`server_ex3.c`](/LAB%203/code/exercise%203/server_ex3.c) |

<br><br>

### Lab 4 — Border Router and MQTT

The data leaves the sensor network and reaches the PC.

```
Sensor Cookie  ──radio (6LoWPAN)──►  Border Router Cookie  ──USB (SLIP)──►  PC: tunslip6 + Mosquitto broker
(MQTT client)                         (RPL root)                              mosquitto_sub / mosquitto_pub
```

- **Border Router:** a Cookie connected to the PC through USB. It is the RPL root and forwards the IPv6 packets between the radio and the PC, where `tunslip6` creates the `tun0` interface (`fd00::1`).
- **MQTT:** the sensor Cookie connects to the **Mosquitto** broker on the PC. It publishes and subscribes to topics without knowing who reads its data.
- **Exercise 1:** the sensor Cookie publishes its temperature and humidity on `cookie/sensor`.
- **Exercise 2:** the Cookie subscribes to `cookie/configs` and executes the commands of Labs 2 and 3 (`ST`, `SH`, `LR`, `LG` + optional period). Measurements are published on `cookie/sensor`, and confirmations and errors on `cookie/status`. It keeps the architecture of Lab 3: coordinator, sensors and LEDs processes, with one `etimer` per task.

| File | Description |
|---|---|
| [`border-router-default.c`](/LAB%204/code/border-router-default.c) | Border Router (example of the course, unchanged) |
| [`mqtt-client-base.c`](/LAB%204/code/mqtt-client-base.c) | Starting point: MQTT client example adapted in the lab session |
| [`client-ex1.c`](/LAB%204/code/exercise%201/client-ex1.c) | Exercise 1: publication of the measurements |
| [`client-ex2.c`](/LAB%204/code/exercise%202/client-ex2.c) | Exercise 2: commands received through MQTT |

The changes with respect to the base example are marked with `LAB4` in the code.

<img src="/LAB%204/images/ex1%20-%20mosquitto_sub.png" alt="Measurements received by mosquitto_sub" width="700"/>

<br><br>

### Command frame format (Labs 2–4)

The same frame format is used from Lab 2 onwards. Only the way the frame reaches the node changes: serial line (Lab 2), UDP (Lab 3) or MQTT (Lab 4).

| Command | Action |
|:---:|---|
| `LR[N]` | Toggle the red LED |
| `LG[N]` | Toggle the green LED |
| `ST[N]` | Measure the temperature |
| `SH[N]` | Measure the humidity |

- `N` (optional) is the period in seconds: the action is repeated every `N` s.
- Without `N`, or with `N = 0`, the action is performed once and its periodic execution is stopped.
- Invalid frames (unknown command, too short, invalid period) are answered with an error message.

<br><br>

### Hardware and tools

<img src="https://github.com/contiki-ng/contiki-ng.github.io/blob/master/images/contiki-ng-logo.png?raw=true" alt="Contiki-NG" width="150" align="right"/>

- **Cookie nodes:** modular wireless sensor platform with stackable layers (processing, radio, sensors and power). The labs use its **EFR32MG12** microcontroller with IEEE 802.15.4 radio, its **SI7021** temperature and humidity sensor (I2C) and its red and green LEDs.
- **[Contiki-NG](https://github.com/contiki-ng/contiki-ng):** operating system for constrained IoT devices: event-driven processes (protothreads), timers, and a low-power IPv6 stack (6LoWPAN, RPL, UDP, TCP, MQTT).
- **Cooja:** network simulator of Contiki, used in Lab 1.
- **Virtual machine of the course:** Linux with Contiki-NG and Eclipse, used to compile and flash the Cookies.
- **Mosquitto:** MQTT broker and command-line clients (`mosquitto_sub`, `mosquitto_pub`), used in Lab 4.
- **VS Code:** used to write and manage the code of this repository.

Useful links: [Contiki-NG documentation](https://docs.contiki-ng.org/) · [Contiki-NG examples](https://github.com/contiki-ng/contiki-ng/tree/develop/examples) · [Mosquitto](https://mosquitto.org/)

<br><br>

### How to run a lab

The code of each exercise replaces the source file of the corresponding example project inside the virtual machine of the course:

1. Open the example project of the lab in Eclipse (for instance, `mqtt-client` in Lab 4).
2. Replace its `.c` file with the code of the exercise, keeping the file name the project expects.
3. Build and flash the Cookie from Eclipse, and open its serial terminal.

Lab 4 also needs these programs on the PC, each one in its own terminal:

```bash
sudo ./tunslip6 -s /dev/ttyACM0 -B115200 fd00::1/64       # from contiki-ng/tools/serial-io
mosquitto -v                                               # MQTT broker
mosquitto_sub -h localhost -t "cookie/#" -v                # see everything the Cookie publishes
mosquitto_pub -h localhost -t cookie/configs -m "ST2"      # send a command (Exercise 2)
```

<br><br>

### Final project

The final project of the course is developed in its own repository: 👉 **[Wireless-Sensor-Networks](https://github.com/jimmyperezp/Wireless-Sensor-Networks)**

Done together with **Adrián Riveiro Varela**, it locates cars in the parking of the school with Cookie nodes: fixed Cookies act as beacons and the distance to each car is estimated from the **RSSI** of the received packets.

<br><br>

### Project status:

✅ **Completed** — the four labs have been delivered.

<br><br>

---------
Author: Jaime Pérez (Lab 3 exercises 2 and 3 together with Adrián Riveiro)  
Course: Wireless Sensor Networks — Máster en Electrónica Industrial (ETSII-UPM)  
Last update: 20/12/2026
<img src="https://github.com/jimmyperezp/Programacion_de_sistemas/blob/main/logo%20escuela.png" align="right" alt="logo industriales" width="300" height="80"/>
