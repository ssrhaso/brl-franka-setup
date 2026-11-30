# Set-up in six stages

Do the stages in order. Each stage needs the stage before it. Items marked "check" are not confirmed for this robot.

Run `scripts/check_setup.sh <robot IP>` at any time. It shows the state of the network, the kernel, libfranka, the GPU and the cameras. It does not move the robot.

## Stage 1: network to the control box

**Physical**

1. Connect the laptop Ethernet port to the network port on the **control box** (the black box under the table).
2. Do not use the network port on the arm base (the "shop floor" port). Desk works through it, but code (FCI) does not.

**Laptop**

The wired profile "Franka Connection" was made by the BRL technician. Check its IP settings:

```
nmcli -f NAME,TYPE,DEVICE con show
nmcli con show "Franka Connection" | grep ipv4
```

If the profile has no fixed address on the robot subnet, set one. The default robot IP is `172.16.0.2`. Use the IP from the label on the arm base if it is different (the laptop takes the same first three numbers and a different last number).

```
nmcli con mod "Franka Connection" ipv4.method manual ipv4.addresses 172.16.0.1/24 ipv4.never-default yes
nmcli con up "Franka Connection"
```

`ipv4.never-default yes` keeps the internet on Wi-Fi while the cable goes to the robot.

**Test**

```
ping -c 3 172.16.0.2
```

Pass: three replies. Then open Desk in **Chrome** (`google-chrome https://<robot IP>`), click Advanced, then Proceed, and log in.

The BRL robot is at **172.16.0.3**, not 172.16.0.2 (found on 30 Nov 2026). Firefox does not open Desk: the robot certificate is revoked (`SEC_ERROR_REVOKED_CERTIFICATE`), and Firefox gives no way past it.

If there is no reply: check that the control box is on, check the port, and send `ip -brief addr`.

## Stage 2: libfranka and a read-only test

**Choose the version**

1. In Desk, find the system version (check: Settings, System).
2. Choose libfranka from this table (Franka compatibility table):

| Robot system version | libfranka |
|---|---|
| Panda 4.2.1 or later | 0.9.x (use 0.9.2) |
| Panda 4.0.0 to 4.2.0 | 0.8.0 |
| FR3 5.x | 0.10 or later (not this robot) |

Do not install `ros-jazzy-libfranka` from apt. It is a newer libfranka for the FR3.

**Build from source** (the example is for 0.9.2)

```
sudo apt install -y build-essential cmake git libpoco-dev libeigen3-dev
mkdir -p ~/franka && cd ~/franka
git clone --recursive --branch 0.9.2 https://github.com/frankaemika/libfranka.git
cd libfranka && mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF ..
cmake --build . -j"$(nproc)"
```

If the build stops with errors such as "uint8_t was not declared" (GCC 13 on Ubuntu 24.04), run the `cmake` line again with `-DCMAKE_CXX_FLAGS="-include cstdint"`, then build again.

**The real-time check**

The default Ubuntu kernel is not real-time. By default libfranka then stops with "Running kernel does not have realtime capabilities". To test without a real-time kernel, change the examples to ignore the check, then build again:

```
cd ~/franka/libfranka
grep -n "franka::Robot robot(" examples/*.cpp
sed -i 's/franka::Robot robot(argv\[1\]);/franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);/' examples/*.cpp
cd build && cmake --build . -j"$(nproc)"
```

Check with the `grep` line that each example now has `kIgnore`.

**Test (no motion)**

1. In Desk: joints unlocked, FCI active (see CHECKLIST.md). Keep the user stop pressed (white lights).
2. Run:

```
~/franka/libfranka/build/examples/echo_robot_state 172.16.0.2
```

Pass: the robot state prints (joint positions `q`, and others) and the program ends. Note the joint values in LOG.md.

## Stage 3: first motion

Ask a BRL technician to be present. The person at the arm keeps a hand on the stop button.

1. `communication_test`. **It moves the arm first**: it goes to a fixed start pose at half speed (from the 30 Nov pose: joint 2 about 50 degrees, joints 1, 3 and 4 about 15 to 25 degrees, joint 7 can turn up to about 190 degrees). Then it sends zero-torque commands for 10 s. Release the user stop first (blue lights).

   The wrist carries a RealSense camera and mount (about 0.5 kg more than the Hand). Without the load fix (`libfranka_extras/examples_load_and_build.patch`), the arm sags in the zero-torque part and stops with `tau_J_range_violation`. Apply the patch first. For a smaller test, use `hold_test` (no start-pose move, see `libfranka_extras/`).

```
~/franka/libfranka/build/examples/communication_test 172.16.0.2
```

Pass: a success rate near 100% and no "communication_constraints_violation". On a laptop, set the CPU to full speed first if possible (check: `powerprofilesctl set performance`).

2. A small move. Use Desk guiding to put the arm near the start pose of `move_to_start` (read the joint goal in `examples/move_to_start.cpp`), so that the move is short. Then:

```
~/franka/libfranka/build/examples/move_to_start 172.16.0.2
```

3. Read the source of each further example before it runs. Some examples move joints by up to 45 degrees (for example `generate_joint_position_motion`).

**Python control (later, check):** panda-py and franky are Python libraries on top of libfranka. Check which one supports a Panda with libfranka 0.9.x before you install one.

## Stage 4: real-time kernel decision

libfranka expects a PREEMPT_RT kernel. NVIDIA does not officially support the NVIDIA driver on a real-time kernel. Decide after stage 3:

| Result of stage 3 | Decision |
|---|---|
| `communication_test` near 100%, smooth small moves | Keep the normal kernel and `kIgnore` for the test |
| "communication_constraints_violation" errors | Options: Ubuntu Pro real-time kernel (`sudo pro enable realtime-kernel`), or a second PC for control. Agree with the BRL technician first |

The DROID set-up uses a split: a real-time control PC next to the arm, and a GPU machine for the cameras and the model.

## Stage 5: ZED cameras

1. Check the NVIDIA driver: `nvidia-smi`. The RTX 5070 Ti needs a recent driver (570 or later; check). Ask the BRL technician before you change the driver.
2. Download the ZED SDK for Ubuntu 24.04 and the CUDA version of the driver from the Stereolabs download page. Install it:

```
chmod +x ZED_SDK_Ubuntu24_*.run
./ZED_SDK_Ubuntu24_*.run
```

3. Connect each ZED to a USB 3 port. Use ports on different sides of the laptop if possible (USB bandwidth).
4. Test: open `/usr/local/zed/tools/ZED_Explorer`. Open each camera. Note the serial numbers in LOG.md.
5. Python API (in the Python environment of stage 6): `python3 /usr/local/zed/get_python_api.py`.

## Stage 6: GPU, PyTorch and V-JEPA 2-AC

**PyTorch** (Blackwell GPU: CUDA 12.8 or later build)

```
python3 -m venv ~/venvs/vjepa
source ~/venvs/vjepa/bin/activate
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128
python -c "import torch; print(torch.__version__, torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```

**Model**

- Code: `git clone https://github.com/facebookresearch/vjepa2.git` (the project used commit 204698b of 23 Mar 2026).
- Weights: the released V-JEPA 2-AC checkpoint (`vjepa2-ac-vitg.pt`, 11.8 GB: ViT-g encoder and action-conditioned predictor). The repository README gives the download link and `torch.hub.load('facebookresearch/vjepa2', 'vjepa2_ac_vit_giant')`.
- Planner: `notebooks/utils/mpc_utils.py` (function `cem`) in the vjepa2 repository.

**Model facts**

| Item | Value |
|---|---|
| Encoder | ViT-g/16, about 1B parameters, frozen. 256 x 256 input gives 256 tokens of width 1408 |
| Predictor | ViT, 24 layers, about 300M parameters, block-causal over time steps |
| Action | 7 values: end-effector change (xyz, relative Euler xyz, gripper), in the robot base frame |
| State | 7 values: end-effector pose, in the robot base frame |
| Time step | 1 step = 1.0 s of DROID video |
| Image | Centre crop at an aspect ratio of at most 1.35 (full height), resize to 256 x 256, ImageNet mean and std |
| Planner (paper) | CEM, 800 samples, 10 iterations, horizon 1, xyz and gripper only (rotation zero), xyz in [-0.05, 0.05] m, L1 distance to the goal frame tokens |
| Planner (project, RoboCasa) | 300 samples, 15 iterations, horizon 3 |

**Memory budget** (laptop: 32 GB RAM, 12 GB GPU)

- Load the 11.8 GB checkpoint to the CPU with `torch.load(..., map_location="cpu", mmap=True)`, then move the weights to the GPU in bf16. 32 GB of RAM is enough for this.
- In bf16 the weights need about 2.6 GB of GPU memory (encoder about 1B, predictor about 300M parameters). This leaves about 9 GB for the CEM rollouts.
- Split the CEM samples into chunks (for example 50–100 samples for each predictor call) if the GPU runs out of memory.

**Test**

1. Load the model in bf16 on the GPU. Note the GPU memory (`nvidia-smi`).
2. Time one plan from one camera frame to one goal frame. The project logs give 2–4.5 min per plan at 300 samples, 15 iterations and horizon 3, on other GPUs. The 12 GB GPU can need smaller CEM batches.
3. Record the time in LOG.md. This time sets the number of episodes in a session (see TEST_DESIGN.md).
