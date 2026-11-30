# Session checklist

Use this list at the start and the end of each session at the arm. Items marked "check" are not confirmed for this robot.

## Buttons

| Button | What it does |
|---|---|
| Emergency stop (red) | Cuts the power to the arm. The lights go off and the brakes hold the arm. It latches down. Turn it clockwise to release it |
| User stop or external activation device (check: ask the technician which button this is) | Stops the motion but keeps the arm on. Pressed: the lights are white. Released: the lights are blue, and code can move the arm |

Do not use the emergency stop to switch off the robot.

## Start

1. Check that the emergency stop is released (up).
2. Switch on the control box (the rocker switch next to its power cable). Wait 1–2 minutes. The arm lights blink while the system starts.
3. Connect the laptop Ethernet port to the network port of the **control box**. Do not use the port on the arm base.
4. On the laptop, turn on the wired network profile "Franka Connection". Wi-Fi can stay on for the internet.
5. Test the link: `ping -c 3 <robot IP>`.
6. Open Desk in Chrome: `google-chrome https://172.16.0.3`. Click Advanced, then Proceed. Log in. (Firefox refuses the revoked robot certificate.)
7. If Desk shows an error, confirm it.
8. Unlock the joints (padlock icon in Desk).
9. Activate FCI in Desk (system 4.2 and later: in the menu at the top right; check).

## If the emergency stop was pressed

1. Release the button (turn it clockwise).
2. If the lights do not come back, restart the control box.
3. Red lights after the restart mean an error state. Confirm the error in Desk.

## Shut down

1. In Desk, lock the joints.
2. In Desk, open the menu (top right) and select **Shut down**. Wait until Desk says that it is safe, or the lights go off.
3. Switch off the control box.
4. Shut down the laptop: the power menu (top right), or `sudo shutdown now` in a terminal.
