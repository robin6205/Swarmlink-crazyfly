## Crazyflie Scripts
Contains scripts to control one or more Crazyflies using cflib. 


## Installation
To get started, create a virtual environment and install the required packages.
```
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### Install Hyun-Research-Lab/motioncapture lib
Also, you will need to build and install our fork of the motioncapture lib. If you already have installed the old version of `motioncapture` you will need to first run `pip uninstall motioncapture`. Then, resume this build process. From the parent folder of `crazyflie_scriopts_cflib`, run the following commands:
```
git clone git@github.com:Hyun-Research-Lab/libmotioncapture.git
cd libmotioncapture
sudo apt install libboost-system-dev libboost-thread-dev libeigen3-dev ninja-build
git submodule init
git submodule update
python3 setup.py develop --user
```

#### Build Verification
To test that this build was successful, do the following:
In Vicon, ensure that at least one rigid body and a few unlabeled markers are on the screen. (You will need to also verify that in Vicon, `View->Processing->DataStream Output->Include Unlabeled Reconstructions` box is checked.) Then, run
```
python3 examples/python.py vicon 192.168.1.115
```
You should get output like this:
```
Redcopter [0.09435946 0.00983363 0.16579558] -0.01741766184568405
Unlabeled Point 0: 0.09048517793416977, 0.1884201467037201, 0.25425806641578674
Unlabeled Point 1: 0.07941074669361115, -0.16779080033302307, 0.2547643184661865
Unlabeled Point 2: 0.0906815305352211, -0.1400468945503235, 0.2415960282087326
Unlabeled Point 3: 0.09937233477830887, 0.15845870971679688, 0.24031022191047668
```

#### Installation via pip
Finally, run the pip installer:
```
python3 -m pip install -e .
```

## Using the crazyflie_scripts_cflib library
To run a script, run:
```
.venv/bin/python basic.py
```
For scripts that use the `keyboard` library, you may need to run the script with `sudo` to allow access to the keyboard events:
```
sudo .venv/bin/python leader_follower.py
```