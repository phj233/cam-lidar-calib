"""大华相机 × Livox 激光雷达 标定工具包。

按功能分子包：

    common/     通用基础设施：配置(.env)、PCD 读写、几何工具、标定产物读写
    camera/     相机侧：设备访问、标定板生成/测量、内参标定、畸变矫正
    capture/    数据采集：相机抓图、外部数据导入
    extrinsic/  外参标定：合成数据、求解、板面提取、打包与应用(overlay/lookup)
    tests/      自测：求解器、内参流水线、端到端

命令行统一入口（在仓库根目录执行）：

    python -m calib --help
    python -m calib grab snap --count 1 --out data/intrinsics
    python -m calib intrinsics --images data/intrinsics

也可以直接按模块路径运行：

    python -m calib.tests.test_solver
"""

__version__ = "0.2.0"
