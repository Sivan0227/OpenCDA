# 切换 CARLA 版本指南

本机存在两套 CARLA：
| 名称                   | 路径                                                                 | 说明                                |
| ---------------------- | -------------------------------------------------------------------- | ----------------------------------- |
| **打包版（Packaged）** | `C:\Users\pc\CARLA_0.9.12\WindowsNoEditor\`                          | 官方预编译二进制，直接双击启动      |
| **编译版（Compiled）** | `C:\CarlaDReyeVR\carla\Build\UE4Carla\0.9.13-dirty\WindowsNoEditor\` | 源码编译版（DReyeVR），用于开发调试 |

切换版本需要两步：① 重新安装对应版本的 PythonAPI；② 启动对应的服务端。

---

## 切换到 打包版 0.9.12

### 第 1 步 — 切换 PythonAPI

cache 目录已有解压好的 0.9.12，直接安装即可。
若 cache 目录不存在或需要重建，参考以下步骤：

**（仅首次或重建时）解压 egg 到 cache**

egg 文件位于：
`C:\Users\pc\CARLA_0.9.12\WindowsNoEditor\PythonAPI\carla\dist\carla-0.9.12-py3.7-win-amd64.egg`

```bat
mkdir C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.12-py3.7-win-amd64
tar -xf "C:\Users\pc\CARLA_0.9.12\WindowsNoEditor\PythonAPI\carla\dist\carla-0.9.12-py3.7-win-amd64.egg" -C "C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.12-py3.7-win-amd64"
copy C:\Users\pc\code_project\OpenCDA\scripts\setup.py C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.12-py3.7-win-amd64\setup.py
```

**安装（每次切换都执行）**

```bat
conda activate opencda
pip install -e C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.12-py3.7-win-amd64
```

### 第 2 步 — 启动服务端

```bat
"C:\Users\pc\CARLA_0.9.12\WindowsNoEditor\CarlaUE4.exe"
```

无渲染模式（数据采集推荐，节省显存）：

```bat
"C:\Users\pc\CARLA_0.9.12\WindowsNoEditor\CarlaUE4.exe" -RenderOffScreen
```
conda activate opencda
pip install -e C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.12-py3.7-win-amd64
### 第 3 步 — 运行 OpenCDA

```bat
cd C:\Users\pc\code_project\OpenCDA
python opencda.py -t data_gen_platoon_split_3lane_long_cosim -v 0.9.12
```

批量采集（`data_collect.py` 内已硬编码 `-v 0.9.12`，无需改动）：

```bat
python data_collect.py
```

---

## 切换到 编译版 0.9.13

### 第 1 步 — 从编译版复制并解压 PythonAPI egg

每次编译版重新编译后，需将新的 egg 解压到 cache 目录。步骤如下：

**1-1. 删除旧的解压目录（如果存在）**

```bat
rmdir /s /q C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.13-py3.7-win-amd64
```

**1-2. 解压 egg 到 cache**

egg 文件本质是 zip，用以下命令解压：

```bat
tar -xf "C:\CarlaDReyeVR\carla\Build\UE4Carla\0.9.13-dirty\WindowsNoEditor\PythonAPI\carla\dist\carla-0.9.13-py3.7-win-amd64.egg" -C "C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.13-py3.7-win-amd64"
```

> 也可以直接用 7-Zip 或资源管理器将 egg 文件解压到
> `C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.13-py3.7-win-amd64\`

**1-3. 复制 setup.py**

```bat
copy C:\Users\pc\code_project\OpenCDA\scripts\setup.py C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.13-py3.7-win-amd64\setup.py
```

**1-4. 安装**

```bat
conda activate opencda
pip install -e C:\Users\pc\code_project\OpenCDA\cache\carla-0.9.13-py3.7-win-amd64
```

> **注意**：若编译版未重新编译，cache 目录已存在且内容未变，可跳过 1-1 至 1-3，直接执行 1-4。

### 第 2 步 — 启动服务端

```bat
"C:\CarlaDReyeVR\carla\Build\UE4Carla\0.9.13-dirty\WindowsNoEditor\CarlaUE4.exe"
```

无渲染模式：

```bat
"C:\CarlaDReyeVR\carla\Build\UE4Carla\0.9.13-dirty\WindowsNoEditor\CarlaUE4.exe" -RenderOffScreen
```

### 第 3 步 — 运行 OpenCDA

```bat
cd C:\Users\pc\code_project\OpenCDA
python opencda.py -t <场景名> -v 0.9.13
```

---

## 验证当前版本

```bat
conda activate opencda
python -c "import carla; print(carla.__file__)"
```

| 输出路径包含                   | 当前版本      |
| ------------------------------ | ------------- |
| `carla-0.9.12-py3.7-win-amd64` | 打包版 0.9.12 |
| `carla-0.9.13-py3.7-win-amd64` | 编译版 0.9.13 |

---

## 注意事项

- **PythonAPI 与服务端版本必须一致**，混用会在连接时报 `version mismatch`。
- **SUMO**：Co-simulation 场景还需确认 `SUMO_HOME` 环境变量已设置，切换 CARLA 版本不影响此项。
- `pip install -e` 为 editable 模式，安装本身很快（只写两个配置文件），无需下载任何包。
