# 第三方源码与 RM3 修改记录

普通克隆即可取得下表源码。构建仍需要 ROS 2 Humble 和系统依赖，站点地图需另行准备。源码保留原目录，构建时无需初始化子模块或应用补丁。

## 版本

标签 `vendor-baseline` 对应各依赖在本地定制前使用的版本。表中路径相对于 `src/`，链接指向原始提交。最后一列记录随附的许可信息。

| 路径 | 上游基线 | 本地原提交 → 主仓库提交 | 许可信息 |
|---|---|---|---|
| `base_driver/async_port` | [2e233ec1bf95](https://github.com/westonrobot/async_port/commit/2e233ec1bf95f27417cb0dc558b48fb44ee9a042) | 无定制 | Apache-2.0 |
| `base_driver/ranger_ros2` | [4357bdfb9fda](https://github.com/westonrobot/ranger_ros2/commit/4357bdfb9fda828e4b84880e9c34a874cf060b80) | `0e9e7eb7a190` → `a16a39c` | BSD-3-Clause |
| `base_driver/ugv_sdk` | [58436e9c1732](https://github.com/westonrobot/ugv_sdk/commit/58436e9c1732474566e249ce7f726e12e26304d6) | 无定制 | Apache-2.0 |
| `bynav_ros2_driver` | [619ca98a769a](https://github.com/xdk677/bynav_ros2_driver/commit/619ca98a769a2615896ed2c4cb81f8bea33c83f9) | `501593af2786` → `08d347a` | 两个 package.xml 均标注 MIT，见下文 |
| `lidar_driver/rslidar_msg` | [fe8a95cb242b](https://github.com/RoboSense-LiDAR/rslidar_msg/commit/fe8a95cb242bd294cc3d5e3422f2093fb49a56ee) | 无定制 | BSD-3-Clause |
| `lidar_driver/rslidar_sdk` | [8b4b4b7ff910](https://github.com/RoboSense-LiDAR/rslidar_sdk/commit/8b4b4b7ff910799260347821084c59e1c73d50d5) | `1e40c47885d5` → `0bd8d4a` | BSD-3-Clause |
| `lidar_driver/rslidar_sdk/src/rs_driver` | [897b14d3bdb6](https://github.com/RoboSense-LiDAR/rs_driver/commit/897b14d3bdb6186a75df27ba51b65b5bd5557723) | 无定制 | BSD-3-Clause |
| `navigation/ndt_omp_ros2` | [ef8a34985876](https://github.com/rsasaki0109/ndt_omp_ros2/commit/ef8a34985876359ecac7b7ad0004b6f409f6fbbc) | `1b894ec61854` → `bcca0d7` | BSD-2-Clause |
| `slam/FAST_LIO_ROS2` | [2fffc570a25d](https://github.com/Ericsii/FAST_LIO_ROS2/commit/2fffc570a25d0df172720bac034fbdb6a13d2162) | `b1b2a4b869ef` → `31e5d23` | LICENSE 为 GPL v2 文本，package.xml 标注 BSD |
| `slam/FAST_LIO_ROS2/include/ikd-Tree` | [e2e3f4e9d3b9](https://github.com/hku-mars/ikd-Tree/commit/e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4) | 无定制 | 此快照未附独立许可证 |

## 审查修改

每个迁移提交的 `Source` 和 `Original-commit` 字段记录原仓库和完整提交号。以下命令分别列出修改、查看底盘适配和追踪单个目录的历史。

```bash
git diff --stat vendor-baseline HEAD -- src/
git diff vendor-baseline HEAD -- src/base_driver/ranger_ros2/
git log -p vendor-baseline..HEAD -- src/navigation/ndt_omp_ros2/
```

## 导入范围与发布前检查

- 已展开 rs_driver 和 ikd-Tree。ugv_sdk 默认关闭测试和 Python 绑定，原工作区未初始化 test/googletest（3e9dfa286694）和 python/pybind11（b796f7d44681），这两个可选依赖未导入。
- 保留 Ranger Mini 用户手册、预编译库和安装包。省略 FAST_LIO 演示与论文、其他车型手册、Asio API 文档、底盘图片及雷达文档。相关 README 链接指向固定版本的上游资源，在线查看需要网络。排除 Git 元数据、子模块配置和本地生成的日志、缓存及 CMake 输出。
- 保留各目录原有的许可证和版权声明。对外分发前需核对 FAST_LIO_ROS2 许可标注差异、ikd-Tree 对应版本的授权、Bynav 的 MIT 声明及其附带的 NovAtel 静态库、安装包等第三方组件的再分发条件。
