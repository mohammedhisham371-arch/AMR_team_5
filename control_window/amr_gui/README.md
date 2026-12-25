# AMR control window

Runs on the laptop, inside WSL. Nothing to install on the Pi.

    python3 ~/amr_gui/amr_gui.py            real robot
    python3 ~/amr_gui/amr_gui.py --demo     practice without the robot

Needed one time:  sudo apt install -y python3-paramiko

| File | Job |
|---|---|
| amr_gui.py | the main program: SSH to the Pi + the window |
| pi_agent.py | copied to the Pi by itself: starts and stops the task, reads the ROS topics |
| twin.py | calculates where the 3D robot and the boxes are |
| demo.py | the pretend robot for practice |
| web/ | the window (3D view, buttons, terminal, art) |

The Pi keeps the terminal text of the last 20 runs in ~/.amr_gui/logs/
If the ROS workspace on the Pi has another place, write "workspace": "~/other_ws" in config.json.

Three looks: press "Night city", "Rock show" or "Lab" under the title. The window remembers your choice.

web/bundle.js is made from web/app.js + web/scene.js + web/music.js + web/lib. The window uses bundle.js.

Music: only in the Rock show look, while the robot moves. The song "Follow the Tape" was made for this robot (web/music).

## The distance in the window

The robot stops at 10.7 m on its wheel counter. The window shows the track as **10 m**, so every distance along the track is multiplied by 10 / 10.7. Only the picture changes: the robot, its settings and the terminal text keep the real counter number. The ultrasonic distance and the speed are not changed.
