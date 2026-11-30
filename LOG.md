# Session log

Add one entry for each session: date, what was done, results, next step. Newest entry at the end.

## 12 Nov 2026: induction and set-up meeting

- The BRL loaned a laptop: Ubuntu 24.04.3, RTX 5070 Ti laptop GPU (12 GB). The BRL technician made the user account.
- The arm is a Franka Panda with the stock Franka Hand. The cameras are two Stereolabs ZED cameras on tripods.
- FCI is activated in Franka Desk. The laptop has a wired network profile "Franka Connection".
- The code of an earlier student (ROS, DROID-style set-up) is mostly gone. The BRL asked for a copy.

## 22 Nov 2026: e-mail from the BRL technician

- For FCI, the laptop connects to the network port of the control box, not the arm base.
- Desk works on Ubuntu. Motion through FCI was not yet shown.

## 23 Nov 2026: first session alone at the arm

- The arm label is "FARSCOPE FRANKA 2". The base label gives the robot IP and a shop-floor IP.
- The emergency stop was pressed during the set-up. The arm went dark. After the release and a restart of the control box, the arm came back with red lights. Desk then loaded.
- The Ethernet cable was in the port of the arm base, not the control box.
- Not done: motion through FCI, the ZED cameras, the model on the GPU.

## 30 Nov 2026: second session

- Wi-Fi on the BRL laptop did not work at the start. It now works (the fix was not recorded).
- The Ethernet cable now goes to the network port of the control box.
- Not yet confirmed: the ping to the robot through the control box, and Desk through the control box.
- The set-up notes moved to this public repository, so that an agent on the BRL laptop can use them.

**Next step:** stage 1 test (ping and Desk through the control box), then stage 2 (read the system version in Desk, build libfranka 0.9.x, run `echo_robot_state`).
