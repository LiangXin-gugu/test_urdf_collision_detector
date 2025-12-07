# URDF 自碰撞和环境碰撞检测 Demo

这个 demo 展示了如何整合 URDF 解析、RBDL 正向运动学和 FCL 碰撞检测，实现机器人自碰撞检测和环境碰撞检测功能。

## 可执行文件

项目包含三个可执行文件：

| 可执行文件 | 源代码文件 | 功能 | 点云支持 | 工具附加 |
|-----------|-----------|------|---------|---------|
| `self_collision_check` | `examples/self_collision_check.cpp` | 仅自碰撞检测 | ❌ 不支持 | ❌ 不支持 |
| `self_collision_and_env_collision_check` | `examples/self_collision_and_env_collision_check.cpp` | 自碰撞 + 环境碰撞检测 | ✅ 支持 | ❌ 不支持 |
| `self_collision_and_env_collision_check_with_attach_tool` | `examples/self_collision_and_env_collision_check_with_attach_tool.cpp` | 自碰撞 + 环境碰撞检测 + 工具附加 | ✅ 支持 | ✅ 支持 |

### 快速选择指南

- **只需要检测机器人自碰撞** → 使用 `self_collision_check`
- **需要检测机器人与点云环境的碰撞** → 使用 `self_collision_and_env_collision_check`
- **需要动态附加末端工具并检测碰撞** → 使用 `self_collision_and_env_collision_check_with_attach_tool`

## 功能

### 共同功能

- **URDF 解析**: 使用 `urdf_parser` 解析机器人 URDF 文件
- **正向运动学**: 使用 `RBDL` 计算给定关节角度下各连杆的位姿
- **自碰撞检测**: 使用 `FCL` 检测机器人各连杆之间的碰撞（相邻关节不做碰撞检测）
- **可视化**: 支持 OpenGL/GLUT 可视化（如果启用）

### `self_collision_and_env_collision_check` 额外功能

- **环境碰撞检测**: 支持加载点云数据，检测机器人与环境的碰撞
  - 支持 PLY 和 XYZ 格式的点云文件
  - 优先使用八叉树（Octree）表示点云（如果FCL支持octomap）
  - 如果不支持octomap，则使用BVH模型作为备选方案

### `self_collision_and_env_collision_check_with_attach_tool` 额外功能

- **动态工具附加**: 支持在运行时动态附加末端工具到指定link
  - 支持 STL 格式的mesh文件
  - 可以指定工具相对于link的位置和旋转（RPY）
  - 支持工具替换：如果工具名称已存在，会自动删除旧工具
  - 工具会参与后续的自碰撞和环境碰撞检测
  - 工具被视为link的一部分，与link的相邻link之间不会进行碰撞检测

## 依赖

- URDF_Parser
- RBDL
- FCL
- Eigen3
- OpenGL/GLUT（可选，用于可视化功能）
  - 安装命令: `sudo apt-get install libgl1-mesa-dev freeglut3-dev`
- Octomap（可选，用于点云八叉树支持）
  - 安装命令: `sudo apt-get install liboctomap-dev`
  - 如果安装了octomap，FCL编译时会自动启用八叉树支持，点云碰撞检测性能会更好

## 构建

```bash
cd test_urdf_collision_detector
mkdir -p build
cd build
cmake ..
make
```

## 使用方法

### 1. `self_collision_check` - 仅自碰撞检测

```bash
./self_collision_check <URDF文件路径> [关节角度1] [关节角度2] ... [选项]
```

#### 命令行选项

- `--save-image <输出文件>` 或 `-o <输出文件>`: 保存机器人位姿的可视化图片（需要OpenGL支持）
  - **注意**: 使用此选项会保存图片，但可视化窗口可能会自动关闭
- `--show` 或 `--interactive` 或 `-s`: 显示交互式可视化窗口（可用鼠标控制视角）
  - 窗口会保持打开，直到用户按 Q 或 ESC 键退出
  - 不保存图片

#### 使用示例

```bash
# 使用零位配置（所有关节角度为0），不显示可视化
./self_collision_check ../assets/RML63_6FI.urdf

# 指定关节角度（弧度），不显示可视化
./self_collision_check ../assets/RML63_6FI.urdf 0.5 0.3 -0.2

# 指定关节角度（度转弧度），不显示可视化
./self_collision_check ../assets/RML63_6FI.urdf 0.785 0.524  # 45度, 30度

# 保存机器人位姿的可视化图片（窗口可能会自动关闭）
./self_collision_check ../assets/RML63_6FI.urdf 0.5 0.3 --save-image robot_pose.ppm

# 显示交互式可视化窗口（可用鼠标控制，不保存图片）
./self_collision_check ../assets/RML63_6FI.urdf 0 0 3.14 0 0 0 --show
```

### 2. `self_collision_and_env_collision_check` - 自碰撞和环境碰撞检测

```bash
./self_collision_and_env_collision_check <URDF文件路径> [关节角度1] [关节角度2] ... [选项]
```

#### 命令行选项

- `--point-cloud <点云文件>` 或 `-p <点云文件>`: 加载点云文件用于环境碰撞检测
  - 支持格式: PLY（ASCII和二进制）、XYZ（文本格式）
  - 点云会显示在可视化中（灰色点）
  - **注意**: 此选项仅在 `self_collision_and_env_collision_check` 中可用
- `--save-image <输出文件>` 或 `-o <输出文件>`: 保存机器人位姿的可视化图片（需要OpenGL支持）
  - **注意**: 使用此选项会保存图片，但可视化窗口可能会自动关闭
- `--show` 或 `--interactive` 或 `-s`: 显示交互式可视化窗口（可用鼠标控制视角）
  - 窗口会保持打开，直到用户按 Q 或 ESC 键退出
  - 不保存图片

#### 使用示例

```bash
# 仅自碰撞检测（与 self_collision_check 相同）
./self_collision_and_env_collision_check ../assets/RML63_6FI.urdf 0.5 0.3

# 加载点云并检测环境碰撞（不显示可视化）
./self_collision_and_env_collision_check ../assets/RML63_6FI.urdf 0.5 0.3 --point-cloud ../assets/env.ply

# 加载点云并显示可视化
./self_collision_and_env_collision_check ../assets/RML63_6FI.urdf 0.5 0.3 --point-cloud ../assets/env.ply --show

# 加载点云、保存图片并显示可视化
./self_collision_and_env_collision_check ../assets/RML63_6FI.urdf 0.5 0.3 --point-cloud ../assets/env.ply --save-image robot_with_env.ppm --show
```

### 3. `self_collision_and_env_collision_check_with_attach_tool` - 自碰撞、环境碰撞检测和工具附加

```bash
./self_collision_and_env_collision_check_with_attach_tool <URDF文件路径> [关节角度1] [关节角度2] ... [选项]
```

#### 命令行选项

- `--attach-tool <mesh_file> <link_name> <tool_name> [x y z roll pitch yaw]` 或 `-t <mesh_file> <link_name> <tool_name> [x y z roll pitch yaw]`: 附加工具mesh到指定link
  - `<mesh_file>`: 工具mesh文件路径（支持STL格式）
  - `<link_name>`: 要附加工具的link名称
  - `<tool_name>`: 工具名称（用于标识，如果已存在会自动替换）
  - `[x y z roll pitch yaw]`: 可选参数，工具相对于link的位置（米）和旋转（弧度，RPY顺序）
  - 如果工具名称已存在，会先删除旧工具再附加新工具
- `--point-cloud <点云文件>` 或 `-p <点云文件>`: 加载点云文件用于环境碰撞检测
  - 支持格式: PLY（ASCII和二进制）、XYZ（文本格式）
- `--save-image <输出文件>` 或 `-o <输出文件>`: 保存机器人位姿的可视化图片（需要OpenGL支持）
- `--show` 或 `--interactive` 或 `-s`: 显示交互式可视化窗口（可用鼠标控制视角）

#### 使用示例

```bash
# 附加工具到Link6，使用默认位置和旋转（0,0,0,0,0,0）
./self_collision_and_env_collision_check_with_attach_tool ../assets/RML63_6FI.urdf 0.5 0.3 --attach-tool ../assets/meshes/tool.stl Link6 tool1

# 附加工具并指定相对变换（位置x=0, y=0, z=0.1米，旋转均为0）
./self_collision_and_env_collision_check_with_attach_tool ../assets/RML63_6FI.urdf 0.5 0.3 --attach-tool ../assets/meshes/tool.stl Link6 tool1 0 0 0.1 0 0 0

# 附加工具并指定完整变换（位置和旋转）
./self_collision_and_env_collision_check_with_attach_tool ../assets/RML63_6FI.urdf 0.5 0.3 --attach-tool ../assets/meshes/tool.stl Link6 tool1 0 0 0.1 0 0 1.57

# 替换已存在的工具（同名工具会被自动删除）
./self_collision_and_env_collision_check_with_attach_tool ../assets/RML63_6FI.urdf 0.5 0.3 --attach-tool ../assets/meshes/new_tool.stl Link6 tool1
FCL_PKG_FOUND
# 附加工具并加载点云进行环境碰撞检测
./self_collision_and_env_collision_check_with_attach_tool ../assets/RML63_6FI.urdf 0.5 0.3 --attach-tool ../assets/meshes/tool.stl Link6 tool1 --point-cloud ../assets/env.ply

# 附加工具、加载点云并显示可视化
./self_collision_and_env_collision_check_with_attach_tool ../assets/RML63_6FI.urdf 2.13 1.57 --attach-tool ../assets/meshes/tool.stl Link6 tool1 0 0 0.1 0 0 0 --point-cloud ../assets/env.ply --show

./self_collision_and_env_collision_check_with_attach_tool ../assets/RML63_6FI.urdf 2.13 1.57  --point-cloud ../assets/env.ply --show

```

## 输出

两个程序都会输出：
1. URDF 解析结果
2. RBDL 模型构建信息
3. 关节角度设置
4. 正向运动学计算结果
5. 自碰撞检测结果
6. 可视化图片（如果指定了 `--save-image` 选项）

`self_collision_and_env_collision_check` 还会额外输出：
7. 点云加载信息（如果提供了 `--point-cloud` 选项）
8. 环境碰撞检测结果（如果提供了 `--point-cloud` 选项）

`self_collision_and_env_collision_check_with_attach_tool` 还会额外输出：
7. 工具附加信息（如果提供了 `--attach-tool` 选项）
   - 工具mesh加载信息
   - 工具附加到的link名称
   - 工具全局位置
   - 如果工具名称已存在，会显示删除旧工具的信息
8. 点云加载信息（如果提供了 `--point-cloud` 选项）
9. 环境碰撞检测结果（如果提供了 `--point-cloud` 选项）

### 碰撞检测结果

- **自碰撞**: 如果检测到自碰撞，程序会：
  - 输出碰撞的连杆对
  - 输出接触点信息
  - 返回非零退出码

- **环境碰撞**（仅 `self_collision_and_env_collision_check`）: 如果检测到环境碰撞，程序会：
  - 输出碰撞的连杆和点云环境
  - 输出接触点信息
  - 返回非零退出码

- **无碰撞**: 如果未检测到任何碰撞，程序返回 0。

## 可视化功能

程序支持两种可视化模式：

### 1. 保存静态图片 (`--save-image`)

使用 `--save-image` 或 `-o` 选项可以保存机器人位姿的3D可视化图片：

```bash
# 使用 self_collision_check
./self_collision_check <URDF文件路径> [关节角度] ... --save-image output.png

# 使用 self_collision_and_env_collision_check（可包含点云）
./self_collision_and_env_collision_check <URDF文件路径> [关节角度] ... --point-cloud env.ply --save-image output.png
```

**特点**:
- 自动计算合适的相机位置和角度，确保能看到整个机器人
- 不同的连杆使用不同的颜色显示
- 支持所有几何体类型（Mesh、Box、Sphere、Cylinder、Capsule等）
- 默认输出分辨率为 1920x1080
- 保存为 PPM 格式（可以使用 ImageMagick 等工具转换为 PNG）
- **注意**: 保存图片后，可视化窗口可能会自动关闭

### 2. 交互式可视化窗口 (`--show`)

使用 `--show` 或 `--interactive` 或 `-s` 选项可以打开交互式可视化窗口：

```bash
# 使用 self_collision_check
./self_collision_check <URDF文件路径> [关节角度] ... --show

# 使用 self_collision_and_env_collision_check（可包含点云）
./self_collision_and_env_collision_check <URDF文件路径> [关节角度] ... --point-cloud env.ply --show
```

**特点**:
- 窗口保持打开，直到用户手动关闭
- **鼠标控制**:
  - 左键拖动: 旋转视角
  - 滚轮: 缩放
- **键盘控制**:
  - `+/-` 键: 缩放
  - `R` 键: 重置视角
  - `Q` 或 `ESC` 键: 退出窗口
- 不保存图片

### 可视化特点

- **自动相机视角**: 自动计算合适的相机位置和角度，确保能看到整个机器人和点云（如果提供）
- **多颜色显示**: 不同的连杆使用不同的颜色显示
- **点云显示**（仅 `self_collision_and_env_collision_check`）: 点云以灰色点显示在场景中
- **支持所有几何体**: 支持 Mesh、Box、Sphere、Cylinder、Capsule 等所有几何体类型
- **高质量输出**: 默认输出分辨率为 1920x1080（可调整）

### 图片格式转换

保存的 PPM 图片可以使用以下工具转换为 PNG：

```bash
# 使用 ImageMagick
convert robot_pose.ppm robot_pose.png

# 使用 GIMP、eog 等图形工具打开后另存为 PNG
```

## 点云表示方式：八叉树 vs BVH

### 为什么八叉树更适合点云？

对于点云数据，**八叉树（Octree）比BVH更合适**，原因如下：

1. **稀疏性**: 点云通常是稀疏的，八叉树可以高效地表示空间占用
2. **多分辨率**: 支持不同分辨率的表示，可以根据需要调整精度
3. **内存效率**: 对于大量点云，八叉树的内存效率更高
4. **动态更新**: 更适合动态更新和空间查询
5. **占用信息**: 可以编码不确定性信息（占用概率）

### BVH vs 八叉树对比

| 特性 | BVH | 八叉树 |
|------|-----|--------|
| 适用场景 | 对象数量少但形状复杂 | 稀疏点云、大量点云 |
| 内存效率 | 对于大量点云内存占用较大 | 内存效率高 |
| 动态更新 | 不适合频繁更新 | 适合动态更新 |
| 空间查询 | 一般 | 优秀 |
| 碰撞检测 | 优秀 | 优秀 |

### 实现方式

程序会自动选择最佳表示方式：

1. **优先使用八叉树**（如果FCL编译时启用了octomap支持）
   - 使用 `octomap::OcTree` 构建八叉树
   - 通过 `fcl::OcTree` 进行碰撞检测
   - 性能更好，内存占用更少

2. **回退到BVH**（如果FCL不支持octomap）
   - 每个点转换为小立方体
   - 使用 `fcl::BVHModel` 进行碰撞检测
   - 功能完整，但内存占用较大

### 启用八叉树支持

要启用八叉树支持，需要：

1. 安装 octomap 库：
   ```bash
   sudo apt-get install liboctomap-dev
   ```

2. 重新编译 FCL（如果FCL是从源码编译的）：
   ```bash
   # FCL会自动检测octomap并启用支持
   cmake .. -DFCL_BUILD_OCTOMAP=ON
   make
   ```

3. 检查是否支持：
   - 运行程序时，如果看到"成功创建点云碰撞对象（使用八叉树）"，说明已启用
   - 如果看到"FCL未启用octomap支持"，说明需要安装octomap并重新编译FCL

## 注意事项

1. **相邻关节排除**: 程序会自动排除相邻关节之间的碰撞检测（通过关节连接的相邻连杆不会进行碰撞检测）

2. **几何体支持**: 
   - 支持的基本几何体：Sphere, Box, Cylinder, Capsule
   - **Mesh 几何体**: 支持加载 STL 格式的 mesh 文件
     - 自动解析 URDF 中的 `package://` 路径
     - 支持二进制 STL 格式
     - 支持 mesh scale 缩放
     - 自动去重顶点并创建 BVH 模型用于高效碰撞检测

3. **点云支持**（仅 `self_collision_and_env_collision_check`）:
   - 支持 PLY 格式（ASCII和二进制）
   - 支持 XYZ 格式（文本格式，每行三个数字）
   - 点云会显示在可视化中（灰色点）
   - 如果点云很大，建议启用octomap支持以获得更好的性能
   - **注意**: `self_collision_check` 不支持点云功能

4. **关节角度**: 关节角度以弧度为单位

5. **Mesh 文件路径**: 
   - URDF 中的 `package://meshes/file.STL` 会被解析为相对于 URDF 文件所在目录的路径
   - 例如：如果 URDF 文件在 `/path/to/robot/robot.urdf`，`package://meshes/base_link.STL` 会被解析为 `/path/to/robot/meshes/base_link.STL`

6. **工具附加**（仅 `self_collision_and_env_collision_check_with_attach_tool`）:
   - 支持 STL 格式的mesh文件
   - 工具会被添加到指定link的碰撞对象列表中
   - 工具被视为link的一部分，与link的相邻link之间不会进行碰撞检测
   - 如果工具名称已存在，会自动删除旧工具再附加新工具
   - 工具会参与后续的自碰撞和环境碰撞检测
   - 工具mesh文件路径可以是相对路径或绝对路径

7. **环境变量**: 如果库未安装在系统路径，可以通过环境变量指定：
   - `URDF_PARSER_ROOT`: URDF_Parser 安装路径
   - `RBDL_ROOT`: RBDL 安装路径
   - `FCL_ROOT`: FCL 安装路径

## 参考

- URDF 解析参考: `test_urdf_parser` demo
- 正向运动学参考: `test_RBDL` demo
- 碰撞检测参考: `test_fcl` demo

