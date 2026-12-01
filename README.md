# auboi10_rl

Hệ thống điều khiển tay máy AUBO i10 gắp và đặt hộp trong Gazebo bằng ROS 2. Tác vụ gồm sáu pha từ tiếp cận đến rút tay. Đầu hút giữ hộp bằng liên kết có điều kiện trong mô phỏng. Bộ lập quỹ đạo dùng động học nghịch và nội suy bậc năm cho sáu khớp.

Chính sách học bằng PPO (Proximal Policy Optimization) nhận 34 giá trị quan sát ở đầu mỗi pha. Hai thành phần hành động hiệu chỉnh vị trí mục tiêu theo X và Y ở các pha tiếp cận, chuyển và đặt. Thành phần thứ ba điều chỉnh thời lượng chuyển động. Chính sách PPO DR được huấn luyện với ngẫu nhiên hóa miền (domain randomization, DR) và được triển khai trong một node ROS 2 độc lập. [Thiết kế MDP và hàm thưởng](docs/technical_report.md)

## Chạy lần đầu từ GitHub

Demo dùng checkpoint PPO DR đã huấn luyện. Mở terminal Bash trong Ubuntu 24.04 (WSL 2 có giao diện đồ họa hoặc Ubuntu Desktop). Máy cần truy cập Internet để cài thư viện và tải hình học AUBO lần đầu. Nếu chưa có ROS 2 Jazzy, cài theo [hướng dẫn Ubuntu của ROS](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) trước khi tiếp tục.

Tải mã nguồn và xem mã phiên bản bằng Git.

```bash
git clone [https://github.com/anh-nguyenngoctuan/auboi10_rl.git](https://github.com/anh-nguyenngoctuan/auboi10_rl.git) &&
cd auboi10_rl &&
git log -1 --oneline
```

Thực hiện ba mục **Môi trường**, **Chuẩn bị và build**, **Demo trực tiếp** trong cùng một terminal Bash. Lượt demo dùng seed 5000. Khi robot hoàn thành sáu pha và kết quả đạt tiêu chí kiểm tra, chương trình in `DEMO_CHECK_OK`. Nếu máy đã cài môi trường và build sẵn trước đó, chuyển thẳng sang mục **Mở lại trong VS Code và terminal mới**.

## Môi trường

Ubuntu 24.04 trên WSL 2, ROS 2 Jazzy, Gazebo Harmonic và Python 3.12. Tên package ROS là `aubo_student`. Mã Python nằm trong `aubo_course`. Các lệnh bên dưới chạy trong Bash tại thư mục gốc của bản clone. [Phiên bản thư viện dùng trong thí nghiệm](evidence/environment.json).

**1. Cài các gói hệ thống.** Trên Ubuntu đã cấu hình nguồn gói ROS 2 Jazzy, chạy khối sau một lần để cài Gazebo, các controller và công cụ build.

```bash
sudo apt update && sudo apt install python3-venv python3-colcon-common-extensions python3-scipy python3-numpy python3-yaml python3-setuptools python3-catkin-pkg ros-jazzy-ros-gz ros-jazzy-gz-tools-vendor ros-jazzy-gz-sim-vendor ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-controller-manager ros-jazzy-ros2controlcli ros-jazzy-robot-state-publisher
```

**2. Nạp môi trường ROS 2 và kiểm tra Gazebo.** Trong cùng terminal, chạy khối sau. Tiếp tục khi terminal in đường dẫn đến `ros2`, `gz` và phần trợ giúp của Gazebo Sim.

```bash
source /opt/ros/jazzy/setup.bash &&
command -v ros2 &&
command -v gz &&
gz sim --help
```

**3. Tạo môi trường Python.** Tại thư mục gốc của repo, chạy các lệnh bên dưới. Khi thấy `IMPORT_OK`, giữ terminal này để chuẩn bị và build dự án.

```bash
/usr/bin/python3 -m venv --system-site-packages "$HOME/auboi10_rl_venv"
source "$HOME/auboi10_rl_venv/bin/activate"
torch_cpu=$(grep -E '^torch==[^ ]+\+cpu$' requirements.txt || true)
if [ -n "$torch_cpu" ]; then
  python -m pip install --index-url [https://download.pytorch.org/whl/cpu](https://download.pytorch.org/whl/cpu) "$torch_cpu"
fi
python -m pip install -r requirements.txt
python -c "import rclpy, gymnasium, stable_baselines3, torch; print('IMPORT_OK')"
```

## Chuẩn bị và build

Mở Bash tại gốc repo. Trong ví dụ dưới đây, venv nằm tại `~/auboi10_rl_venv`.

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/auboi10_rl_venv/bin/activate"
export AUBO_PROJECT_DIR="$PWD"
python -B scripts/check_delivery.py
python scripts/fetch_description.py
python scripts/prepare_demo.py
python -B scripts/check_delivery.py --runtime
```

`STATIC_CHECK_OK` xác nhận các tệp, checksum model và cấu hình scene. Bước tiếp theo tải URDF và mesh theo phiên bản cố định, rồi tạo tài nguyên của bản clone trong `.runtime/`. Chạy lại `prepare_demo.py` khi di chuyển repo. Khi thấy `RUNTIME_CHECK_OK`, hai checkpoint đã nạp được và hành động PPO DR đã được kiểm với quan sát lưu sẵn.

Trong cùng terminal, build package vào một workspace riêng cho bản clone. Lệnh build tạo file `install/setup.bash` dùng ở bước kế tiếp.

```bash
export AUBO_REPRO_WS="${AUBO_PROJECT_DIR}_ros_ws"
mkdir -p "$AUBO_REPRO_WS"
(cd "$AUBO_REPRO_WS" && python "$(command -v colcon)" build --base-paths "$AUBO_PROJECT_DIR" --symlink-install --packages-select aubo_student) &&
source "$AUBO_REPRO_WS/install/setup.bash"
ros2 pkg prefix aubo_student
ros2 pkg executables aubo_student
```

Đường dẫn package phải thuộc workspace vừa build. Danh sách executable phải có `run_policy` và `gazebo_adapter`.

## Mở lại trong VS Code và terminal mới

Sau khi đóng rồi mở lại VS Code hoặc tạo một terminal mới, các biến môi trường, venv và overlay ROS 2 trước đó không còn hiệu lực. Trong VS Code, đảm bảo cửa sổ đang kết nối **WSL: Ubuntu-24.04**, mở đúng thư mục gốc `auboi10_rl` và dùng terminal **Bash** (không dùng PowerShell).

Chạy khối lệnh sau ở đầu mỗi terminal mới để nạp lại toàn bộ môi trường trước khi chạy demo, đánh giá hoặc huấn luyện:

```bash
if [ ! -f scripts/check_delivery.py ]; then
  echo "Sai thư mục: hãy cd vào thư mục gốc auboi10_rl"
else
  source /opt/ros/jazzy/setup.bash &&
  source "$HOME/auboi10_rl_venv/bin/activate" &&
  export AUBO_PROJECT_DIR="$PWD" &&
  export AUBO_REPRO_WS="${AUBO_PROJECT_DIR}_ros_ws" &&
  source "$AUBO_REPRO_WS/install/setup.bash" &&
  export ROS_DOMAIN_ID=75 &&
  ros2 pkg prefix aubo_student
fi
```

Terminal phải in đường dẫn `aubo_student` nằm trong `${PWD}_ros_ws`. Chỉ cần chạy lại mục **Chuẩn bị và build** nếu workspace chưa được build lần đầu hoặc vừa di chuyển thư mục repo. Trước buổi demo, có thể kiểm tra nhanh tính toàn vẹn bằng:

```bash
python -B scripts/check_delivery.py && python -B scripts/check_delivery.py --runtime
```

Nếu lần chạy trước bị tắt ngang khiến Gazebo còn chạy ngầm, dọn tiến trình cũ bằng `pkill -f "gz sim" || true` trước khi launch lại.

## Demo trực tiếp

Chạy trong terminal đã build hoặc đã nạp lại môi trường ở mục **Mở lại trong VS Code và terminal mới**. Seed 5000 chọn một kịch bản đã đóng gói. Đường dẫn log có dấu thời gian để có thể chạy nhiều lần.

```bash
export ROS_DOMAIN_ID=75
mkdir -p evidence/demo
log="evidence/demo/seed5000_$(date +%Y%m%d_%H%M%S).log"
set -o pipefail
ros2 launch aubo_student demo.launch.py seed:=5000 gui:=true 2>&1 | tee "$log" &&
python -B scripts/check_demo_run.py "$log" --seed 5000
```

Quan sát hộp rời bàn, được chuyển tới đích, được nhả và nằm yên khi tay rút lên. Trình kiểm đọc log cùng `manifest.json` và `result.json` của lượt mới. Khi seed, checkpoint, sáu pha và kết quả cuối khớp, terminal in `DEMO_CHECK_OK` và số đo cuối. Có thể đổi seed ở cả lệnh launch và lệnh kiểm thành 5001 để demo kịch bản thứ hai.

Node suy luận dùng các thông điệp ROS 2 như `JointState` trên `/joint_states`, `PoseStamped` cho pose hộp và `JointTrajectory` trên `/arm_controller/joint_trajectory`. Adapter chuyển dữ liệu và lệnh gắp giữa ROS 2 và Gazebo. Các topic ứng dụng như `/perception/object_pose` và `/gripper/command` dùng tên do dự án quy ước và kiểu thông điệp ROS chuẩn. Để kiểm tra trong lúc demo, mở một **terminal Bash thứ hai** tại gốc `auboi10_rl` và chạy khối sau:

```bash
source /opt/ros/jazzy/setup.bash &&
source "${PWD}_ros_ws/install/setup.bash" &&
export ROS_DOMAIN_ID=75 &&
ros2 node list &&
ros2 topic list &&
ros2 control list_controllers
```

Hai controller cần ở trạng thái `active` là `joint_state_broadcaster` và `arm_controller`.

Để xuất đồ thị phản hồi khớp từ đúng lượt PPO DR vừa kiểm, chạy lệnh dưới trong cùng terminal. Hai hình về chuyển động và khoảng cách tới giới hạn khớp được lưu trong thư mục kết quả của lượt demo. Gia tốc được ước lượng từ vận tốc theo timestamp trong từng chặng.

```bash
python -B scripts/check_demo_run.py "$log" --seed 5000 --plot-motion
```

**Giao diện với cảm biến thực.** Node `run_policy` dùng đồng hồ hệ thống khi đặt `use_sim_time:=false`. Chế độ này tắt nhiễu và độ trễ nhân tạo, đồng thời vẫn kiểm tuổi mẫu, đồng bộ pose/khớp và trạng thái đầu gắp. Trong demo Gazebo, `use_sim_time:=true` giữ cấu hình cảm biến của kịch bản. Có thể đặt tham số node `simulate_sensor_effects:=false` để dùng quan sát trực tiếp trong mô phỏng. Phần cứng cần cung cấp các topic có timestamp cùng đồng hồ, metadata robot và TCP đã hiệu chuẩn. Bản bàn giao được kiểm trên Gazebo.

## Tái lập đánh giá và huấn luyện

Tại gốc repo, dùng terminal đã nạp venv, ROS, overlay và tạo `.runtime/source` (nếu mở terminal mới trong VS Code, chạy trước khối lệnh ở mục **Mở lại trong VS Code và terminal mới**). Lệnh sau đánh giá ba phương pháp trên một kịch bản và lưu kết quả của từng phương pháp.

```bash
python -m scripts.evaluate --mode randomized --seed 10000 --episodes 1 --source "$PWD/.runtime/source" --out runs/test/repro_one
```

Mỗi seed xác định một kịch bản chung cho ba phương pháp. Phương pháp đối chứng (baseline) dùng hành động cố định `[0, 0, -1]`. PPO danh định (PPO nominal) và PPO DR dùng trọng số đã huấn luyện và suy luận ở chế độ xác định. Kết quả của phép thử nhanh nằm trong `runs/test/repro_one`. Để đo một lượt mới, dùng thư mục đầu ra mới. Nếu pose đầu pha đã cũ, lượt thử dừng và lưu nguyên nhân. Khi thiếu phép đo khoảng cách đầu pha, JSON ghi `null` và điểm tiến độ là 0. Nếu tiến trình bị gián đoạn, chạy lại đúng lệnh với cùng seed đầu và thư mục đầu ra. Nếu chạy lại cùng cấu hình vào thư mục cũ, trình đánh giá đọc lại các JSON đã lưu.

Tập kiểm thử độc lập gồm 30 seed từ 10000 đến 10029. Hai lệnh sau lần lượt chạy đánh giá và tổng hợp kết quả. Lệnh thứ hai tổng hợp các lượt đã lưu trong `runs/test/held_out`.

```bash
python -m scripts.evaluate --mode randomized --seed 10000 --episodes 30 --source "$PWD/.runtime/source" --out runs/test/held_out
python -m scripts.plot_results
```

Bảng theo lượt ở `results/episodes.csv`, bảng tổng hợp ở `results/summary.csv`. Các hình nằm trong `docs/figures/evaluation/`. Hai hình về chuyển động được dựng từ bản ghi trạng thái khớp. Khi đọc lại dữ liệu từ máy khác, đường dẫn `run_dir` và `source_urdf` phải trỏ tới dữ liệu tương ứng. Đường cong tổng phần thưởng theo lượt dùng hai tệp `episodes.monitor.csv` của các phiên huấn luyện.

Để tái lập một phiên huấn luyện PPO với ngẫu nhiên hóa miền, dùng thư mục đầu ra mới.

```bash
python -m scripts.train --mode train --steps 256 --seed 13000 --source "$PWD/.runtime/source" --out runs/repro_dr
```

## Kết quả và tài liệu

- [Báo cáo kỹ thuật (PDF, 5 trang)](docs/technical_report.pdf)
- [Kết quả kiểm thử độc lập trên 30 seed](results/held_out_summary.csv)
- [Kết quả của 90 lượt đã lưu](results/held_out_episodes.csv)
- [Các JSON đầu vào của bảng test](evidence/ket_qua_30_seed.zip)
- [Báo cáo kỹ thuật](docs/technical_report.md) trình bày MDP, điều khiển, xử lý sai khác giữa mô phỏng và thực tế, cùng phân tích kết quả.
- [Validation](evidence/validation.json) dùng seed 5000–5019. Kết quả là baseline 20/20, PPO nominal 19/20, PPO DR 19/20.
- [Kiểm lỗi node ROS 2](evidence/ros_checks.json) ghi pha dừng và nguyên nhân khi chủ động gây lỗi.
- [Tiêu chí kiểm tra](docs/verification.md) mô tả các phép kiểm hệ thống.
- [Thông tin huấn luyện](evidence/training/), [môi trường](evidence/environment.json), [nguồn mô hình](docs/sources.md) và [checksum bàn giao](artifacts/delivery.sha256) dùng để đối chiếu bản chạy.
- [Thời gian suy luận đo trên node ROS](evidence/timing_summary.txt)
