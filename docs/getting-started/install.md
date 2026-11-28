# Installation

bteng-nav2 requires **Python ≥ 3.12** and a sourced **ROS 2 Jazzy, Kilted, or Rolling** workspace.

> [!IMPORTANT]
> Python ≥ 3.12, so **Humble and Iron are not supported** — both ship Python 3.10.
> Jazzy onward (Ubuntu 24.04, Python 3.12) is the supported range.
> Humble users pin `bteng-nav2==0.2.4`, which runs on `bteng` 0.3.1.

## Requirements

- Python ≥ 3.12
- ROS 2 Jazzy / Kilted / Rolling
- `bteng>=0.4.0,<0.5`
- `bteng-ros2>=0.4.0,<0.5`
- `pyyaml>=5.4`
- Nav2 (`nav2_msgs`, `nav_msgs`, `sensor_msgs`, `geometry_msgs`)

`bteng`, `bteng-ros2` and `pyyaml` are pulled in by `pip`; ROS 2 and the Nav2 message packages come
from your ROS installation.

---

## Prerequisites

Install and source ROS 2 before installing bteng-nav2. The package imports `rclpy`, `nav2_msgs`, and other ROS 2 Python packages at runtime, so those must be on your `PYTHONPATH`.

```bash
source /opt/ros/jazzy/setup.bash   # or kilted / rolling
```

Verify the ROS environment is active:

```bash
python3 -c "import rclpy; print('rclpy ok')"
```

---

## Standard install

With ROS 2 sourced:

```bash
pip install bteng-nav2
```

This pulls in `bteng>=0.4.0,<0.5` and `bteng-ros2>=0.4.0,<0.5`. Both bounds are real: bteng 0.4
refuses the old XML format and 0.3 cannot read the new one (BTEng XML format 1.0), and `<0.5` guards
the next breaking change. See the [changelog](../changelog.md) for how the floors moved.

Verify the install:

```bash
python3 -c "import bteng_nav2; print(bteng_nav2.__version__)"
bteng-nav2 nodes | head            # the CLI is installed as an entry point
```

---

## Virtual environment (recommended)

Use a virtual environment to avoid polluting the system Python. When creating the environment, pass `--system-site-packages` so that `rclpy` and the ROS 2 message packages remain accessible:

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate

pip install bteng-nav2
```

---

## Development install (from source)

If you are contributing to bteng-nav2 or want to run the test suite:

```bash
git clone https://github.com/mdirzpr/BTEng_nav2.git
cd BTEng_nav2
python3 -m venv --system-site-packages .venv
source .venv/bin/activate

pip install -e ".[dev]"
pytest -q
```

The `-e` flag installs in editable mode — changes to the source are reflected immediately without reinstalling.

### Running tests

The test suite runs without a live ROS 2 instance. The bundled `conftest.py` stubs all ROS 2 message and service types.

```bash
# Full test suite
pytest tests/ -v

# Individual files
pytest tests/test_actions.py
pytest tests/test_services.py
pytest tests/test_conditions.py
```

All tests should pass with or without ROS 2 installed.

---

## Troubleshooting

| Problem | Fix |
|---------|-----|
| `ModuleNotFoundError: No module named 'rclpy'` | Source your ROS 2 workspace: `source /opt/ros/jazzy/setup.bash` |
| `ModuleNotFoundError: No module named 'bteng_nav2'` | Activate the virtual environment: `source .venv/bin/activate` |
| `ModuleNotFoundError: No module named 'nav2_msgs'` | Install the Nav2 packages for your distro: `sudo apt install ros-jazzy-nav2-msgs` |
| Old version after `pip install` | Run `pip install --upgrade bteng-nav2` |

Next: [Quick Start](quickstart.md).
