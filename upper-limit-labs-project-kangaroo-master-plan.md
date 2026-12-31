# Upper Limit Labs — Project Kangaroo

**Organization:** Upper Limit Labs\
**Project Name:** Kangaroo\
**License:** Apache 2.0 (software, firmware, simulation & experiments) | CC BY 4.0 (documentation & curriculum)\
**Mission:** Build an open-software, sim-first legged robotics platform that makes real robotics accessible to engineers, researchers and students in India and beyond. We're starting with a 4-DOF walker and scaling to a dynamic, backflipping biped powered by 3D-printed actuators. Ready-to-build hardware kits are available from Upper Limit Labs.

> All timelines and features below are tentative and may change as we test and iterate.

---

## 1. Vision & Philosophy

Legged robots are usually out of reach for students and independent researchers because of proprietary actuators and heavy onboard compute. **Project Kangaroo** lowers that barrier with three principles:

1. **Sim-First Development (Digital Twin):** following the modern sim-to-real workflow (like NVIDIA Isaac Lab, but light enough for any laptop), anyone can design, test and tune walking and jumping gaits in simulation before touching hardware.
2. **Open Software & Curriculum:** firmware, the Python SDK, the MuJoCo digital twin, RL experiments and lab exercises are open source, so you can learn from, extend and build projects on all of it.
3. **Progressive Hardware:** start with micro servos and a single ESP32-S3-CAM to establish the software, vision and community ecosystem, then move to 3D-printed high-torque actuators for dynamic locomotion. Hardware kits for each release are available from Upper Limit Labs.

**Project 1, the 4-DOF Claw** (`claw-4dof/`), is the first sub-project. It's a desk arm that proves the shared firmware, Wi-Fi control and digital-twin stack Kangaroo builds on.

---

## 2. Release 1 (R1): 4-DOF Walking Base & Digital Twin

**Objective:** a walking robot that can walk forward, turn left/right, stream live video, show expressions, and mirror a real-time digital twin.

### Components

| Component | Qty | Role in the System |
| :--- | :---: | :--- |
| **ESP32-S3-CAM (OV2640 / N16R8)** | 1 | Single onboard MCU in the **torso/chest**; streams MJPEG video over Wi-Fi and drives I2C peripherals. |
| **MG90S Metal-Gear Servo** | 4 | 4-DOF waddle gait: 2× hip (yaw/swing) + 2× ankle (roll/tilt). ~2.2 kg·cm torque. |
| **PCA9685 16-Ch PWM Driver** | 1 | Drives all servos over 2 I2C pins; leaves headroom for future joints. |
| **0.96" I2C OLED Display** | 1 | In the lightweight head; animated eyes and status. |
| **LM2596 5V Buck Converter** | 2 | Two isolated 5 V rails (ESP32-S3-CAM and servos) to prevent brownouts. |
| **2S 18650 Battery Pack + 1000 µF Cap** | 1 | ~7.4 V source mounted low on the back, with bulk capacitance for servo start-up spikes. |

* **Mechanical layout (v1.1):** the ESP32-S3-CAM sits in the chest and only the light OLED is in the head, which keeps the centre of gravity low so the servos can waddle smoothly. Target weight: **under 450 g**.

### Wiring & Pinout (Single-MCU Setup)

* **Power:** 2S 18650 (~7.4 V) feeds two LM2596 converters set to **5.0 V**. Rail #1 powers the ESP32-S3-CAM (`5V`/`VIN`). Rail #2 powers the PCA9685 `V+` terminal (with a 1000 µF capacitor across `V+` and `GND`). Tie all `GND` lines together.
* **Shared I2C bus (3.3 V logic):** power PCA9685 `VCC` (logic) and OLED `VCC` from the ESP32-S3-CAM **`3V3`**.
  * `GPIO 1` → `SDA` (PCA9685 `0x40` + OLED `0x3C`)
  * `GPIO 2` → `SCL` (PCA9685 `0x40` + OLED `0x3C`)
* **PCA9685 servo channels:**
  * `CH 0`: Left Hip | `CH 1`: Left Ankle | `CH 2`: Right Hip | `CH 3`: Right Ankle
  * `CH 4–5`: *reserved for R1.1 (neck pan & tilt)*

### Software & Companion Compute

Heavy processing (computer vision, gait generation, inverse kinematics) runs on a **companion device** (laptop or phone) over local Wi-Fi.

```text
   Gait & Vision Controller (Python on Laptop/Mobile)
      Outputs: [hip_L, ankle_L, hip_R, ankle_R]
                 │
        ┌────────┴────────┐
        ▼                 ▼
  SimBackend         RealBackend
 (MuJoCo XML)     (UDP / WebSockets)
                          │
                          ▼
             ESP32-S3-CAM → PCA9685 → 4x MG90S
```

### Digital Twin Stack

* **Robot description:** MJCF (XML) / URDF with the 4 revolute joints, mass distribution (~400 g) and realistic MG90S torque limits (~0.2 Nm), using lightweight visual meshes.
* **Physics engine:** **MuJoCo (Python)**: `pip install mujoco`, runs natively on Windows, macOS and Linux without ROS 2/Gazebo overhead, and scales directly into Release 2 reinforcement learning.

### Release 1.1 (Optional Upgrade): 6-DOF Active Vision

* A modular neck mount on the R1 chassis.
* **2× MG90S** (neck pan & tilt on PCA9685 `CH 4–5`) upgrade the robot to **6-DOF**, enabling face/object tracking and expressive head movement.

---

## 3. Bridge Milestone (R1.5): Single-Leg Hopping Test Rig

Before a full jumping biped, Upper Limit Labs validates custom actuators on a **single-leg hopping rig** on a constrained pivot arm.

* **Why:** needs only **2 custom actuators** (hip + knee) instead of 6+.
* **Goals:** test gearbox durability under impact, tune Field-Oriented Control (FOC) loops, and verify sim-to-real jumping physics in MuJoCo.

---

## 4. Release 2 (R2): Dynamic Jumping & Backflipping Kangaroo

**Objective:** dynamic legged locomotion (hopping, jumping, backflips) with affordable actuators.

### Kinematic & Sensor Upgrades

* **Legs:** at least **6-DOF** (hip, knee, ankle per leg) to generate vertical impulse and absorb landing shock.
* **Onboard IMU:** e.g. MPU6050 or BNO085 for real-time pitch/roll estimation and mid-air orientation control.

### Actuator Engineering (3D-Printed QDD)

Release 2 uses **3D-printed quasi-direct-drive (QDD) actuators**, inspired by open-source MIT Mini Cheetah designs:

1. **Off-the-shelf BLDC motors:** repurposed drone brushless motors (high power-to-weight, widely available).
2. **Planetary gearbox:** a low ratio (around 6:1 to 9:1) multiplies torque for jumping while staying **backdrivable**, so the leg absorbs landing impacts like a spring. Two build routes: **fine-pitch 3D-printed teeth**, or a **hybrid** with rugged, widely available metal gears inside a 3D-printed housing.
3. **Magnetic encoders:** e.g. AS5600 / AS5048A on each motor shaft for closed-loop position sensing.
4. **Open-source FOC control:** low-cost FOC drivers running **SimpleFOC** for precise torque control, virtual compliance (spring-damper behaviour) and smooth dynamic trajectories.

---

## 5. Open Source & Hardware Kits

* **Code, firmware, digital twin & experiments:** **Apache 2.0** (includes an explicit patent grant and protects Upper Limit Labs trademarks).
* **Documentation, guides & curriculum:** **CC BY 4.0**.
* **Hardware:** ready-to-build kits and spare-part packs for the Claw and each Kangaroo release are available from Upper Limit Labs.

---

## 6. Repository Structure

```text
project-kangaroo-by-upperlimitlabs/
├── claw-4dof/           # Project 1: 4-DOF Claw (firmware, Python SDK, MuJoCo twin, docs)
├── sim/                # Kangaroo MuJoCo models & Python physics scripts
├── firmware/           # ESP32-S3-CAM code (MJPEG + UDP + I2C)
├── control/            # Companion compute Python SDK (gait, vision, sim-to-real)
├── actuators/          # R2 SimpleFOC configs & actuator control
├── experiments/        # RL training, lab exercises, curriculum
├── docs/               # component lists, assembly guides, wiring
├── website/            # project website
└── LICENSE             # Apache 2.0
```
