# RobotZen
A touch of zen about robotics. Very easy to use. Support robot simulation, IK/FK, trajectory, etc.

<img src="./Docs/RobotZenKukaKR10R1420HP.gif" width="800" height="400" alignment="center">


## Run
- Clone RobotZen repo

  `git clone https://gitee.com/zen_shawn/RobotZen.git`

- create a new virtual environment with uv

    `uv venv --python 3.12`
    `uv pip install -r requirements.txt`

- cd to the repo directory and run `uv run main.py`，you can open some sample robot models in [Models Folder](./Models/)

## Module Support
- [x] Simulator, based on [vtk](https://gitee.com/mirrors/VTK.git)
- [x] Loading urdf, mesh, point clouds
- [x] Offline trajectory, based on [toppra](https://gitee.com/zen_shawn/toppra)
- [x] IK/FK, developping with [ModerRobotics](https://gitee.com/zen_shawn/ModernRobotics), [ikpy](https://github.com/Phylliade/ikpy)

## Note
This **toy project** was developed many years ago, and the code is not clean. 
Don't expect too much from it.
