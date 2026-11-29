# auboi10_rl

AUBO i10 gắp một hộp, chuyển sang vị trí đích và nhả hộp trong Gazebo. Sáu pha của tác vụ là tiếp cận, gắp, nâng, chuyển, đặt và rút tay. Robot dùng động học nghịch và nội suy bậc năm để tạo quỹ đạo cho sáu khớp. Đầu hút lý tưởng tạo liên kết với hộp khi thỏa điều kiện gắp. Bộ điều khiển theo dõi phản hồi khớp và xác nhận gắn, nhả trong lúc thực hiện.

Trong Gymnasium, mỗi bước tương ứng một pha. PPO nhận 34 giá trị quan sát và trả về ba số để hiệu chỉnh X, Y và thời lượng chuyển động. Khi chạy demo, node ROS 2 nạp checkpoint PPO DR đã lưu. Node dùng phản hồi khớp và pose, rồi gửi quỹ đạo qua các topic ROS 2. Môi trường ngẫu nhiên hóa nhiễu cảm biến, độ trễ, khối lượng hộp và ma sát. Hàm thưởng phạt jerk của quỹ đạo lệnh và mức tiến gần giới hạn khớp. Thiết kế MDP, công thức thưởng/phạt và giới hạn của mô phỏng được trình bày trong [báo cáo kỹ thuật](docs/technical_report.md).

## Chạy lần đầu từ GitHub

Demo dùng checkpoint PPO DR đã huấn luyện. Mở terminal Bash trong Ubuntu 24.04 (WSL 2 có giao diện đồ họa hoặc Ubuntu Desktop). Máy cần truy cập Internet để cài thư viện và tải hình học AUBO lần đầu. Nếu chưa có ROS 2 Jazzy, cài theo [hướng dẫn Ubuntu của ROS](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) trước khi tiếp tục.

Trong một thư mục trống, chạy:

```bash
git clone https://github.com/anh-nguyenngoctuan/auboi10_rl.git &&
cd auboi10_rl &&
git log -1 --oneline
```

Giữ cùng một terminal và chạy các khối theo thứ tự **Môi trường → Chuẩn bị và build → Demo trực tiếp**. Khi một lệnh báo lỗi, xử lý lỗi đó trước khi chạy khối kế tiếp. Các mốc lần lượt là `IMPORT_OK`, `STATIC_CHECK_OK`, `RUNTIME_CHECK_OK`, hai executable của package và cuối cùng là `DEMO_CHECK_OK`. Một lượt seed 5000 đủ để xem demo.

## Môi trường

Ubuntu 24.04 trên WSL 2, ROS 2 Jazzy, Gazebo Harmonic và Python 3.12. Tên package ROS là `aubo_student`. Mã Python nằm trong `aubo_course`. Các lệnh bên dưới chạy trong Bash tại thư mục gốc của bản clone. [Phiên bản thư viện dùng trong thí nghiệm](evidence/environment.json).

Trên máy đã cài ROS 2 Jazzy và đã cấu hình nguồn gói ROS, cài các phụ thuộc và tạo môi trường Python. Nếu dùng lại venv đã chạy thí nghiệm, kích hoạt venv đó ở bước chuẩn bị demo. Với bản PyTorch CPU hoặc CUDA có hậu tố phiên bản riêng, chọn nguồn cài tương ứng với bản ghi môi trường.

```bash
sudo apt update && sudo apt install python3-venv python3-colcon-common-extensions python3-scipy python3-numpy python3-yaml python3-setuptools python3-catkin-pkg ros-jazzy-ros-gz ros-jazzy-gz-tools-vendor ros-jazzy-gz-sim-vendor ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-controller-manager ros-jazzy-ros2controlcli ros-jazzy-robot-state-publisher
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -m venv --system-site-packages "$HOME/auboi10_rl_venv"
source "$HOME/auboi10_rl_venv/bin/activate"
torch_cpu=$(grep -E '^torch==[^ ]+\+cpu$' requirements.txt || true)
if [ -n "$torch_cpu" ]; then
  python -m pip install --index-url https://download.pytorch.org/whl/cpu "$torch_cpu"
fi
python -m pip install -r requirements.txt
python -c "import rclpy, gymnasium, stable_baselines3, torch; print('IMPORT_OK')"
gz sim --help
```

`IMPORT_OK` xác nhận Python đã nạp được các thư viện. Khi `gz sim --help` hiển thị hướng dẫn của Gazebo Sim, tiếp tục sang bước chuẩn bị và build. Nếu gặp `gz: command not found`, xem [Xử lý lỗi thường gặp](#xử-lý-lỗi-thường-gặp).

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

## Demo trực tiếp

Chạy trong terminal đã build. Seed 5000 chọn một kịch bản đã đóng gói. Đường dẫn log có dấu thời gian để có thể chạy nhiều lần.

```bash
export ROS_DOMAIN_ID=75
mkdir -p evidence/demo
log="evidence/demo/seed5000_$(date +%Y%m%d_%H%M%S).log"
set -o pipefail
ros2 launch aubo_student demo.launch.py seed:=5000 gui:=true 2>&1 | tee "$log" &&
python -B scripts/check_demo_run.py "$log" --seed 5000
```

Quan sát hộp rời bàn, được chuyển tới đích, được nhả và nằm yên khi tay rút lên. Trình kiểm đọc log cùng `manifest.json` và `result.json` của lượt mới. Khi seed, checkpoint, sáu pha và kết quả cuối khớp, terminal in `DEMO_CHECK_OK` và số đo cuối. Có thể đổi seed ở cả lệnh launch và lệnh kiểm thành 5001 để demo kịch bản thứ hai.

Node suy luận dùng các thông điệp ROS 2 như `JointState` trên `/joint_states`, `PoseStamped` cho pose hộp và `JointTrajectory` trên `/arm_controller/joint_trajectory`. Adapter chuyển dữ liệu và lệnh gắp giữa ROS 2 và Gazebo. Các topic ứng dụng như `/perception/object_pose` và `/gripper/command` dùng tên do dự án quy ước và kiểu thông điệp ROS chuẩn. Để kiểm tra trong lúc demo, mở terminal thứ hai, nạp ROS và cùng overlay, đặt `ROS_DOMAIN_ID=75`, rồi chạy `ros2 node list`, `ros2 topic list` và `ros2 control list_controllers`. Hai controller cần ở trạng thái `active` là `joint_state_broadcaster` và `arm_controller`.

Để xuất đồ thị phản hồi khớp từ đúng lượt PPO DR vừa kiểm, chạy lệnh dưới trong cùng terminal. Hai hình về chuyển động và khoảng cách tới giới hạn khớp được lưu trong thư mục kết quả của lượt demo. Gia tốc được ước lượng từ vận tốc theo timestamp trong từng chặng.

```bash
python -B scripts/check_demo_run.py "$log" --seed 5000 --plot-motion
```

**Giao diện với cảm biến thực.** Node `run_policy` dùng đồng hồ hệ thống khi đặt `use_sim_time:=false`. Chế độ này tắt nhiễu và độ trễ nhân tạo, đồng thời vẫn kiểm tuổi mẫu, đồng bộ pose/khớp và trạng thái đầu gắp. Trong demo Gazebo, `use_sim_time:=true` giữ cấu hình cảm biến của kịch bản. Có thể đặt tham số node `simulate_sensor_effects:=false` để dùng quan sát trực tiếp trong mô phỏng. Phần cứng cần cung cấp các topic có timestamp cùng đồng hồ, metadata robot và TCP đã hiệu chuẩn. Bản bàn giao được kiểm trên Gazebo.

## Tái lập đánh giá và huấn luyện

Tại gốc repo, dùng terminal đã nạp venv, ROS, overlay và tạo `.runtime/source`. Chạy một seed để kiểm đường đi từ mô phỏng đến tệp kết quả.

```bash
python -m scripts.evaluate --mode randomized --seed 10000 --episodes 1 --source "$PWD/.runtime/source" --out runs/test/repro_one
```

Mỗi seed chạy cả ba phương pháp. Baseline dùng hành động cố định `[0, 0, -1]`. PPO nominal và PPO DR dùng checkpoint tương ứng và suy luận xác định. Kết quả của phép thử nhanh nằm trong `runs/test/repro_one`. Để đo một lượt mới, dùng thư mục đầu ra mới. Nếu pose đầu pha đã cũ, lượt thử dừng và lưu nguyên nhân. Khi thiếu phép đo khoảng cách đầu pha, JSON ghi `null` và điểm tiến độ là 0. Nếu tiến trình bị gián đoạn, chạy lại đúng lệnh với cùng seed đầu và thư mục đầu ra. Nếu chạy lại cùng cấu hình vào thư mục cũ, trình đánh giá đọc lại các JSON đã lưu.

Thí nghiệm test độc lập dùng 30 seed từ 10000 đến 10029. Để tái lập đầy đủ trên một máy có đủ thời gian, chạy hai lệnh sau. Lệnh thứ hai tổng hợp các lượt đã lưu trong `runs/test/held_out`.

```bash
python -m scripts.evaluate --mode randomized --seed 10000 --episodes 30 --source "$PWD/.runtime/source" --out runs/test/held_out
python -m scripts.plot_results
```

Bảng theo lượt ở `results/episodes.csv`, bảng tổng hợp ở `results/summary.csv`. Các hình nằm trong `docs/figures/evaluation/`. Hai hình về chuyển động cần có trace khớp. Khi đọc lại dữ liệu từ máy khác, đường dẫn `run_dir` và `source_urdf` phải trỏ tới dữ liệu tương ứng. Đường cong reward dùng hai tệp `episodes.monitor.csv` của các phiên huấn luyện.

Để tái lập một phiên huấn luyện PPO với ngẫu nhiên hóa miền, dùng thư mục đầu ra mới.

```bash
python -m scripts.train --mode train --steps 256 --seed 13000 --source "$PWD/.runtime/source" --out runs/repro_dr
```

## Kết quả và tài liệu

- [Báo cáo kỹ thuật (PDF, 5 trang)](docs/technical_report.pdf)
- [Bảng test độc lập 30 seed](results/held_out_summary.csv)
- [Kết quả của 90 lượt đã lưu](results/held_out_episodes.csv)
- [Các JSON đầu vào của bảng test](evidence/ket_qua_30_seed.zip)
- [Báo cáo kỹ thuật](docs/technical_report.md) trình bày MDP, điều khiển, xử lý sai khác giữa mô phỏng và thực tế, cùng phân tích kết quả.
- [Validation](evidence/validation.json) dùng seed 5000–5019. Kết quả là baseline 20/20, PPO nominal 19/20, PPO DR 19/20.
- [Kiểm lỗi node ROS 2](evidence/ros_checks.json) ghi pha dừng và nguyên nhân khi chủ động gây lỗi.
- [Tiêu chí kiểm tra](docs/verification.md) mô tả các phép kiểm hệ thống.
- [Thông tin huấn luyện](evidence/training/), [môi trường](evidence/environment.json), [nguồn mô hình](docs/sources.md) và [checksum bàn giao](artifacts/delivery.sha256) dùng để đối chiếu bản chạy.
- [Thời gian suy luận đo trên node ROS](evidence/timing_summary.txt)

## Xử lý lỗi thường gặp

**Đã thấy `IMPORT_OK` nhưng `gz: command not found`.** Trong cùng terminal WSL, nạp lại môi trường ROS rồi kiểm tra Gazebo.

```bash
source /opt/ros/jazzy/setup.bash
command -v gz && gz sim --help
```

Nếu lệnh trên không in đường dẫn đến `gz`, hoặc `gz` chưa nhận lệnh `sim`, cài hai gói Gazebo của ROS 2 Jazzy rồi kiểm tra lại.

```bash
sudo apt update &&
sudo apt install ros-jazzy-gz-tools-vendor ros-jazzy-gz-sim-vendor &&
source /opt/ros/jazzy/setup.bash &&
command -v gz && gz sim --help
```

Khi terminal hiển thị hướng dẫn của `gz sim`, quay lại mục [Chuẩn bị và build](#chuẩn-bị-và-build) trong cùng terminal. Có thể dùng tiếp venv vừa báo `IMPORT_OK`.

- **`ros2: command not found`.** Chạy `source /opt/ros/jazzy/setup.bash && command -v ros2`. Nếu thiếu chính file này, kiểm lại bản Ubuntu và bước cài ROS 2 Jazzy.
- **Thiếu `install/setup.bash`.** Kiểm tra `echo "$AUBO_REPRO_WS"`, rồi chạy khối build của bản clone hiện tại. Chờ colcon báo build thành công mới nạp workspace. Sau khi mở terminal mới, nạp lại ROS, venv và workspace đã build.

- **Thiếu `case.json`.** Kiểm tra kịch bản của seed trong `artifacts/scenes/` rồi chạy lại `python scripts/prepare_demo.py` từ gốc repo.
- **Thiếu checkpoint.** Kiểm tra `runs/pilot_256_a/policy.zip` và `runs/ppo_dr_256_a/policy.zip`, sau đó chạy `python -B scripts/check_delivery.py` để kiểm SHA-256.
- **ROS mở nhầm package.** Kiểm tra `echo "$AUBO_PROJECT_DIR"` và `ros2 pkg prefix aubo_student`. Mở terminal mới rồi nạp overlay của bản vừa build.
- **Robot dừng giữa demo.** Đọc dòng `HALT` đầu tiên trong log và trường `error` trong `result.json` của cùng lượt.
