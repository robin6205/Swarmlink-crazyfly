## Crazyflie Scripts
Contains scripts to control one or more Crazyflies using cflib. To get started, create a virtual environment and install:
```
pip install cflib
pip install motioncapture
pip install keyboard
```
To run a script, run:
```
.venv/bin/python basic.py
```
For scripts that use the `keyboard` library, you may need to run the script with `sudo` to allow access to the keyboard events:
```
sudo .venv/bin/python leader_follower.py
```