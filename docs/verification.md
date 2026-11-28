# Kết quả nghiệm thu AUBO i10

## Gắp và đặt hộp từ bản clone GitHub

Trong lượt kiểm tra trên WSL 2 với seed 5000, node ROS 2 dùng checkpoint PPO DR để điều khiển robot qua sáu pha tiếp cận, gắp, nâng, chuyển, đặt và rút tay. Hộp đã được nhả tại đích. Sai số cuối theo mặt phẳng XY là **0,310 mm**, và phép kiểm ghi nhận hộp ổn định trong **0,500 s**. Công cụ kiểm thử tổng hợp trên WSL trả về `KIEM_THU_DEMO_OK`. Khi chạy trực tiếp theo README, script trong repo in `DEMO_CHECK_OK` kèm seed và số đo cuối.

Bản chạy được kiểm tại commit [8e2b236](https://github.com/anh-nguyenngoctuan/auboi10_rl/commit/8e2b23676fd681e8e4c11f50e880fc1d197c7883), trên ROS 2 Jazzy, Gazebo Harmonic, Python 3.12.3 và Stable-Baselines3 2.6.0. SHA-256 của checkpoint PPO DR là `7cee637d568388ca926806c227a2a6c5df85cd8ab6c8718349f2a2f727f510c2`. [Cách chạy lại demo](../README.md) · [Phiên bản phần mềm](../evidence/environment.json)

## Kết quả theo tập seed

Mỗi phương pháp chạy trên cùng tập seed. Mỗi ô ghi số lượt hoàn thành trên số lượt có kết quả.

| Tập đánh giá | Baseline | PPO nominal | PPO DR |
|---|---:|---:|---:|
| Validation, 5000–5019 | 20/20 | 19/20 | 19/20 |
| Test độc lập, 10000–10029 | 29/30 | 28/30 | 30/30 |

Tập test có đủ 90 bản ghi cuối. Ở seed 10006, baseline và PPO nominal dừng khi gắp. Ở seed 10014, PPO nominal dừng ở pha tiếp cận do pose của `base_link` đã cũ. Trường `run_dir` trong ZIP lưu đường dẫn trên máy thu dữ liệu. [Validation](../evidence/validation.json) · [Từng lượt test](../results/held_out_episodes.csv) · [JSON gốc](../evidence/ket_qua_30_seed.zip)

## Quỹ đạo và thời gian suy luận

Ở chặng tiếp cận đầu tiên của lượt baseline seed 0, vận tốc phản hồi của khớp cẳng tay đạt 0,02387 rad/s tại 1,077 s rồi giảm còn 0,00134 rad/s tại 1,997 s. Gia tốc ước lượng từ vận tốc đổi dấu giữa đoạn tăng tốc và đoạn hãm. Trên 28 seed mà cả ba phương pháp cùng hoàn thành, PPO DR giảm 90,8% chi phí jerk của quỹ đạo lệnh so với baseline. Báo cáo trình bày riêng chuyển động đo được và chi phí tính từ lệnh. [Dữ liệu khớp](../evidence/motion/baseline_forearm.csv) · [Chi phí theo pha](../results/paired_phase_cost.csv) · [Báo cáo PDF](technical_report.pdf)

Qua 30 lần gọi policy trong các lượt demo thành công, thời gian suy luận có trung vị 0,58 ms, phân vị 95 là 1,67 ms và giá trị lớn nhất là 4,90 ms. Trên 25 pha có phát quỹ đạo, thời gian từ lúc node bắt đầu xử lý quan sát đến khi phát lệnh quỹ đạo đầu tiên có trung vị 51,32 ms, p95 121,55 ms và lớn nhất 154,68 ms. Khoảng này kết thúc ở phía phát lệnh, trước khi controller thực thi. [Bảng thời gian suy luận](../evidence/timing_summary.txt)

## Tám phép thử lỗi trên node ROS 2

Cả tám phép thử dùng seed 5000. Bảng ghi pha dừng và phản hồi của hệ thống. [Bản ghi kiểm lỗi](../evidence/ros_checks.json)

| Chế độ | Pha dừng đã ghi | Kết quả |
|---|---|---|
| remote_grasp | START | Từ chối gắn khi gap 210,00 mm, lateral 5,78 mm |
| stale_pose | START | Pose cũ của task_box |
| missing_pose | START | Hết thời gian khởi động, chỉ nhận tcp_link và goal |
| nan_pose | START | Pose/quaternion của task_box không hợp lệ |
| outside_goal | START | Đích ngoài vùng đặt hộp trên bàn |
| joint_limit | START | Góc nằm ngoài vùng giới hạn có dự phòng |
| timeout | GRASP | Hết thời gian chờ xác nhận attached |
| drop_joint | APPROACH | Watchdog dừng ở tuổi ROS 0,251 s và tuổi đồng hồ máy 0,499 s |

Các kết quả trên được đo trong Gazebo. Việc đánh giá trên phần cứng còn cần đo độ trễ toàn vòng điều khiển, kiểm tra khả năng giữ vật của giác hút và đo rung trên robot thật.
