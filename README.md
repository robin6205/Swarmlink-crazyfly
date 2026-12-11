# Crazyflie Scripts
Contains scripts to control one or more Crazyflies using cflib. 


## Installation
Clone this repository. The `hyunlabutils` package is included in the checkout.

```bash
git clone https://github.com/robin6205/Swarmlink-crazyfly.git
cd Swarmlink-crazyfly
```

Create a virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
```
Then, install the dependencies. If you do not need point cloud data from motion capture (basically everyone except Logan on 9/23/25), simply install the requirements as is. If you need point cloud data from motion capture, visit https://github.com/Hyun-Research-Lab/libmotioncapture/releases/ and replace the `motioncapture` line in `requirements.txt` with the URL of the wheel file that matches your Python version and system architecture. Then run:
```
pip install -r requirements.txt
```

## Using the crazyflie-scripts-cflib library
To run a script, run:
```
python basic.py
```
For scripts that use the `keyboard` library, you may need to run the script with `sudo` to allow access to the keyboard events:
```
sudo .venv/bin/python leader_follower.py
```
