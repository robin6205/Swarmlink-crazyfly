## Crazyflie Scripts
Contains scripts to control one or more Crazyflies using cflib. To get started, create a virtual environment and install the required packages.
```
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```
To run a script, run:
```
.venv/bin/python basic.py
```
For scripts that use the `keyboard` library, you may need to run the script with `sudo` to allow access to the keyboard events:
```
sudo .venv/bin/python leader_follower.py
```